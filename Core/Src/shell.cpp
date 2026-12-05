#include "shell.h"
#include "core.hpp"

extern "C" {
#include "config.h"
#include "pinout.h"
#include "adc.h"
}

static volatile isr_state_t isr_state{};
static app_state_t app{};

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
		isr_state.print_ticks = isr_state.print_ticks + 1;
	}
}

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

void shell_init(CAN_HandleTypeDef* hcan) {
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

void shell_start() {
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

void shell_step(CAN_HandleTypeDef* hcan, IWDG_HandleTypeDef* hiwdg, uint8_t reset_cause) {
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

    step_outputs_t out = core_step(app, step_inputs_t{
        .timing = timing,
        .inputs = inputs,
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