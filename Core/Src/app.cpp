#include "app.hpp"
#include "entry.h"

extern "C" {
#include "config.h"
#include "pinout.h"
#include "adc.h"
#include "can_tx.h"
#include "rtd.h"
#include "regen.h"
#include "bms_limits.h"
#include "control.h"
#include "version.h"
}

#include <algorithm>

static volatile isr_state_t isr_state{};
static app_state_t app{};

static inline uint32_t crit_enter() {
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    return pm;
}

static inline void crit_exit(uint32_t s) {
    __set_PRIMASK(s);
}

static inline isr_state_t take_isr_snapshot() {
    uint32_t pm = crit_enter();
    isr_state_t snap{};

    snap.motor_speed = isr_state.motor_speed;
    snap.motor_speed_tick = isr_state.motor_speed_tick;

    snap.inverter_enabled = isr_state.inverter_enabled;
    snap.inverter_lockout = isr_state.inverter_lockout;

    snap.control_ticks = isr_state.control_ticks;
    snap.print_ticks = isr_state.print_ticks;

    snap.ready_pin_seen = isr_state.ready_pin_seen;
    snap.last_ready_pin_ms = isr_state.last_ready_pin_ms;
    crit_exit(pm);

    return snap;
}

// TODO: move decoding to can_rx.c
void HAL_CAN_RxFifo0MsgPendingCallback_Impl(CAN_HandleTypeDef *hcan) {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    rx_header.StdId = 0;

	if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
		return;
	}

	if (rx_header.IDE != CAN_ID_STD) {
		//ext_frame_count += 1; // TODO: not used anywhere?
		return;
	}

	if (rx_header.StdId == CAN_ID_RX_INVERTER_STATE) {
		isr_state.inverter_enabled = rx_data[6] & 0x01;
		isr_state.inverter_lockout = (rx_data[6] >> 7) & 0x01;
		uint8_t ready_pin_state = (rx_data[3] >> 1) & 0x01;
		//inv_message = rx_data[6]; // TODO: not used anywhere?
		if (ready_pin_state) {
			isr_state.last_ready_pin_ms = HAL_GetTick();
            isr_state.ready_pin_seen = true;
		}
	} else if (rx_header.StdId == CAN_ID_RX_MOTOR_SPEED) {
		int16_t motor_speed_raw = (int16_t) (uint16_t) (rx_data[3] << 8
				| rx_data[2]);
		isr_state.motor_speed = (motor_speed_raw > 0) ? (uint32_t) motor_speed_raw : 0u;
		isr_state.motor_speed_tick = HAL_GetTick();
	} else if (rx_header.StdId == CAN_ID_RX_BMS_LIMITS) {
		bms_limits_feed(&app.bms, rx_data, static_cast<uint8_t>(rx_header.DLC), HAL_GetTick());
	}
}

void HAL_TIM_PeriodElapsedCallback_Impl(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM2) {
		isr_state.control_ticks = isr_state.control_ticks + 1;
	} else if (htim->Instance == TIM3) {
		isr_state.print_ticks += 1;
	}
}

static void add_can_filter(CAN_HandleTypeDef* hcan, uint32_t bank, uint32_t id) {
    CAN_FilterTypeDef f{};
    f.FilterActivation     = CAN_FILTER_ENABLE;
    f.FilterBank           = bank;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterIdHigh         = id << 5u;
    f.FilterMaskIdHigh     = CAN_STID_MASK_HIGH;
    f.FilterMaskIdLow      = CAN_STID_MASK_LOW;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    HAL_CAN_ConfigFilter(hcan, &f);
}

static void configure_can(CAN_HandleTypeDef* hcan) {
    /* Bank 1 held 0x0B1 (dynamic torque limit); nothing decodes it. */

    // NOTE: should probably just use an incrementing counter here?
    add_can_filter(hcan, 2, CAN_ID_RX_INVERTER_STATE);
    add_can_filter(hcan, 3, CAN_ID_RX_MOTOR_SPEED);
    add_can_filter(hcan, 4, CAN_ID_RX_BMS_LIMITS);

	HAL_CAN_Start(hcan);

	if (
        HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK
    ) {
		Error_Handler();
	}
}

void app_init(CAN_HandleTypeDef* hcan) {
	configure_can(hcan);
	adc_init();
	rtd_init(&app.rtd);
	can_tx_init(&app.can);

    if constexpr (REGEN_ENABLE) {
        regen_init(&app.regen);
    }

    bms_limits_init(&app.bms);
    control_init(&app.control);
}

void app_start() {
    app.inverter.heartbeat_counter = 0;
    app.loop.last_loop_tick = HAL_GetTick();

    app.version.version_periodic.set_start(app.loop.last_loop_tick - VERSION_TX_MS);
    app.brakes.bps_periodic.set_start(app.loop.last_loop_tick);
    
    rtd_buzzer_timer_set_start(&app.rtd, app.loop.last_loop_tick - RTD_BUZZER_MS);
}

static loop_timing_t timing_update(uint32_t now_ms, loop_state_t& loop) {
    const uint32_t loop_tick = now_ms;
    const uint32_t loop_dt_ms = loop_tick - loop.last_loop_tick;
    loop.last_loop_tick = loop_tick;

    if (loop_dt_ms > loop.loop_dt_max_ms) {
        loop.loop_dt_max_ms = loop_dt_ms;
    }

    return loop_timing_t {
        .tick_ms = loop_tick,
        .dt_ms = loop_dt_ms
    };
}

static rtd_outputs_t rtd_update(
    rtd_state_t& rtd,
    const control_inputs_t& controls, 
    const loop_timing_t& timing,
    bool ready_pin_fresh,
    bool rtd_raw
) {
    rtd_outputs_t rtd_outputs;

    rtd_status_t rtd_status = rtd_compute(
        &rtd,
        &controls,
        ready_pin_fresh,
        rtd_raw,
        timing.dt_ms
    );

    rtd_set_ready(&rtd, rtd_status.ready_to_drive);

    if (rtd_status.rtd_rising) {
        rtd_buzzer_timer_set_start(&rtd, timing.tick_ms);
    }

    rtd_outputs.light_on = rtd_status.ready_to_drive;
    rtd_outputs.buzzer_on = rtd_buzz(&rtd, timing.tick_ms);
    
    return rtd_outputs;
}

static int32_t apply_safety_gate(int32_t torque, const vehicle_status_t& status) {
    if (status.should_disable_inverter) {
        return 0;
    }

    return std::clamp(
        torque, 
        static_cast<int32_t>(-REGEN_PEAK_NM_X10), 
        static_cast<int32_t>(TORQUE_LIMIT_NM_X10)
    );
}

static int32_t compute_torque(
    regen_state_t& regen,
    const bms_limits_t& lim,
    const control_inputs_t& inputs, 
    const vehicle_status_t& status,
    const isr_state_t& snap,
    const loop_timing_t& timing,
    bool launch_control_enable
) {
    int32_t torque_request = 0;

    torque_request = control_torque_limit(control_torque_map(inputs.throttle.tps),
            snap.motor_speed, lim.dpl_w);

    if constexpr (REGEN_ENABLE) {
        const bool speed_stale = timing.tick_ms - snap.motor_speed_tick > MOTOR_SPEED_TIMEOUT_MS;
        
        const bool regen_cut = 
            inputs.brakes.brake_pressed || 
            status.any_faults || 
            status.should_disable_inverter || 
            speed_stale || 
            launch_control_enable;

        torque_request = regen_update(
            &regen,
            torque_request, 
            snap.motor_speed, 
            inputs.throttle.tps,
            &lim, 
            regen_cut, 
            timing.dt_ms
        );
    }

    /* TODO: launch control needs rework, removed here at the moment */

    return apply_safety_gate(torque_request, status);
}

static void update_inverter(
    can_queue_t& can,
    inverter_state_t& inverter_state,
    int32_t torque_request, 
    bool inverter_lockout, 
    bool should_disable_inverter
) {
    uint8_t tx_data[8];

    control_pack_inverter(
        tx_data, 
        torque_request, 
        inverter_lockout,
        should_disable_inverter,
        inverter_state.heartbeat_counter
    );

    can_tx_send(&can, CAN_ID_TX_INVERTER_CMD, tx_data, 8);
    inverter_state.heartbeat_counter += 1;
    inverter_state.heartbeat_counter = inverter_state.heartbeat_counter & CAN_HEARTBEAT_MASK;
}

static void update_brakes(
    can_queue_t& can,
    brakes_state_t& brakes_state, 
    const control_inputs_t& controls, 
    uint32_t loop_tick
) {
    uint8_t tx_data[CAN_BPS_DLC];
    if (!brakes_state.bps_periodic.periodic_due(loop_tick)) return;

    control_pack_bps(
        tx_data, 
        control_bps_psi(controls.brakes.bps), 
        static_cast<uint16_t>(controls.adcs.bps_adc),
        controls.brakes.brake_pressed, controls.brakes.bps_oor
    );

    can_tx_send(&can, CAN_ID_TX_BPS, tx_data, CAN_BPS_DLC);
}

static void update_version(
    can_queue_t& can,
    version_state_t& version, 
    uint32_t loop_tick
) {
    uint8_t tx_data[VERSION_DLC];
    if (version.version_periodic.periodic_due(loop_tick)) {
        version_pack(tx_data);
        can_tx_send(&can, VERSION_CAN_ID, tx_data, VERSION_DLC);
    }
}

static void send_debug_controls(
    can_queue_t& can,
    const control_inputs_t& controls,
    const vehicle_status_t& status,
    const isr_state_t& snap
) {
    uint8_t tx_data[8];

    control_pack_debug(
        tx_data, 
        &controls, 
        !status.ready_pin_fresh, 
        snap.inverter_lockout, 
        snap.inverter_enabled, 
        status.bse_error, 
        status.ready_to_drive, 
        status.should_disable_inverter
    );

    can_tx_send(&can, CAN_ID_TX_DEBUG, tx_data, 8);
}

static void send_debug_rtd(
    can_queue_t& can,
    bool ready_to_drive, 
    uint8_t reset_cause
) {
    uint8_t tx_data[2];
    tx_data[0] = (ready_to_drive) & 0x01;
    tx_data[1] = reset_cause;

    can_tx_send(&can, CAN_ID_TX_RTD, tx_data, 2);
}

static void send_debug_loop(
    can_queue_t& can,
    uint32_t loop_dt_max_ms
) {
    uint8_t tx_data[8];

    for (uint32_t i = 0; i < 7; i++) {
        tx_data[i] = 0;
    }

    tx_data[7] = static_cast<uint8_t>(std::min(loop_dt_max_ms, static_cast<uint32_t>(255)));    
    can_tx_send(&can, CAN_ID_TX_LOOP, tx_data, 8);
}

static void send_debug_limits(
    can_queue_t& can,
    const bms_limits_t& lim, 
    const regen_state_t& regen, 
    uint32_t motor_speed
) {
    uint8_t tx_data[8];

    int32_t regen_max_nm = 0;
    if constexpr (REGEN_ENABLE) {
        regen_max_nm = static_cast<int32_t>(10.0f * regen_get_max_nm(&regen));
    }

    control_pack_limits(
        tx_data,
        control_torque_limit(1.0f, motor_speed, lim.dpl_w),
        regen_max_nm, 
        &lim
    );

    can_tx_send(&can, CAN_ID_TX_LIMITS, tx_data, 8);
}

static void send_debug_regen(can_queue_t& can, const regen_state_t& regen) {
    uint8_t tx_data[REGEN_DEBUG_DLC];
    regen_pack_debug(&regen, tx_data);
    can_tx_send(&can, REGEN_DEBUG_CAN_ID, tx_data, REGEN_DEBUG_DLC);
}

// TODO: move telemetry to telemetry.c
static void send_telemetry(
    can_queue_t& can,
    const control_inputs_t& inputs,
    const vehicle_status_t& status,
    const loop_state_t& loop,
    const rtd_state_t& rtd,
    const regen_state_t& regen,
    const bms_limits_t& lim,
    const isr_state_t& snap,
    uint8_t reset_cause
) {
    send_debug_controls(can, inputs, status, snap);
    send_debug_rtd(can, rtd.ready_to_drive, reset_cause);
    send_debug_loop(can, loop.loop_dt_max_ms);
    send_debug_limits(can, lim, regen, snap.motor_speed);

    if constexpr (REGEN_ENABLE) {
        send_debug_regen(can, regen);
    }
}

static vehicle_status_t evaluate_status(
    rtd_state_t& rtd,
    control_state_t& control,
    const control_inputs_t& inputs,
    const loop_timing_t& timing,
    bool ready_pin_fresh
) {    
    const bool bse_error = control_bse(
        &control, 
        inputs.brakes.brake_pressed, 
        inputs.throttle.tps
    );
    
    const bool any_faults = control_any_faults(
        &inputs, 
        bse_error
    );

    const bool should_disable_inverter = (
        control_fault_debounce(
            &control, any_faults, 
            timing.dt_ms
        ) || 
        !rtd.ready_to_drive
    );

    return vehicle_status_t {
        .ready_pin_fresh = ready_pin_fresh,
        .ready_to_drive = rtd.ready_to_drive,
        .bse_error = bse_error,
        .any_faults = any_faults,
        .should_disable_inverter = should_disable_inverter
    };
}

step_outputs_t app_step_core(app_state_t& app, const isr_state_t& snap, const step_inputs_t& in) {
    const bool ready_pin_fresh = (
        snap.ready_pin_seen && 
        (in.timing.tick_ms - snap.last_ready_pin_ms) < RTD_TIMEOUT_MS
    );
    
    rtd_outputs_t rtd_outputs = rtd_update(
        app.rtd, 
        in.control_inputs, 
        in.timing,
        ready_pin_fresh,
        in.rtd_button
    );

    const vehicle_status_t status = evaluate_status(app.rtd, app.control, in.control_inputs, in.timing, ready_pin_fresh);
    const bms_limits_t lim = in.lim;

    const int32_t torque_request = compute_torque(
        app.regen,
        lim,
        in.control_inputs,
        status,
        snap,
        in.timing,
        false
    );

    update_inverter(
        app.can,
        app.inverter, 
        torque_request, 
        snap.inverter_lockout, 
        status.should_disable_inverter
    );

    update_brakes(
        app.can,
        app.brakes, 
        in.control_inputs, 
        in.timing.tick_ms
    );

    update_version(
        app.can,
        app.version,
        in.timing.tick_ms
    );

    if (snap.print_ticks != app.seen_print) {
        send_telemetry(
            app.can, 
            in.control_inputs, status, 
            app.loop, 
            app.rtd, 
            app.regen, 
            lim, 
            snap, 
            in.reset_cause
        );

        app.seen_print = snap.print_ticks;
    }

    return step_outputs_t {
        .torque_request = torque_request,
        .rtd_outputs = rtd_outputs,
        .can_queue = app.can
    };
}

void app_step(CAN_HandleTypeDef* hcan, IWDG_HandleTypeDef* hiwdg, uint8_t reset_cause) {
    can_tx_pump(hcan, &app.can);

    if (isr_state.control_ticks == app.seen_control) return;

    const isr_state_t snap = take_isr_snapshot();
    app.seen_control = snap.control_ticks;

    const loop_timing_t timing = timing_update(HAL_GetTick(), app.loop);
    const control_inputs_t inputs = control_read_inputs(&app.control);
    const bms_limits_t lim = bms_limits_get(&app.bms, timing.tick_ms);

    bool rtd_raw = (
        HAL_GPIO_ReadPin(PIN_RTD_BUTTON_PORT, PIN_RTD_BUTTON) == PIN_RTD_BUTTON_ACTIVE
    );

    step_outputs_t out = app_step_core(app, snap, step_inputs_t{
        .timing = timing,
        .control_inputs = inputs,
        .snap = snap,
        .lim = lim,
        .rtd_button = rtd_raw,
        .launch_control_enable = false,
        .reset_cause = reset_cause
    });

    HAL_GPIO_WritePin(
        PIN_RTD_LIGHT_PORT,  
        PIN_RTD_LIGHT,  
        out.rtd_outputs.light_on ? GPIO_PIN_SET : GPIO_PIN_RESET
    );

    HAL_GPIO_WritePin(
        PIN_RTD_BUZZER_PORT, 
        PIN_RTD_BUZZER, 
        out.rtd_outputs.buzzer_on    ? GPIO_PIN_SET : GPIO_PIN_RESET
    );

    /* Only a finished control step feeds the dog */
    HAL_IWDG_Refresh(hiwdg);
}
