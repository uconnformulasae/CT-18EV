#pragma once
#include <cstdint>

extern "C" {
#include "config.h"
#include "can_tx.h"
#include "rtd.h"
#include "regen.h"
#include "bms_limits.h"
#include "control.h"
#include "version.h"
}

struct timed_event_t {
    uint32_t period_ms;
    uint32_t last_ms;
    
    timed_event_t(uint32_t period_ms) : period_ms(period_ms), last_ms(0) {

    }

    void set_start(uint32_t now_ms) {
        last_ms = now_ms;
    }

    bool periodic_due(uint32_t now_ms) { 
        if (now_ms - last_ms < period_ms) return false;
        last_ms = now_ms;
        return true;
    }

    bool timer_expired(uint32_t now_ms) const { 
        return now_ms - last_ms >= period_ms; 
    }
};

struct inverter_state_t {
    uint8_t heartbeat_counter = 0;
};

struct brakes_state_t {
    timed_event_t bps_periodic{BPS_TX_MS};
};

struct loop_state_t {
    /* Worst control loop period (ms) */
    uint32_t loop_dt_max_ms = 0;
    uint32_t last_loop_tick = 0;
};

struct version_state_t {
    timed_event_t version_periodic{VERSION_TX_MS};
};

struct loop_timing_t { 
    uint32_t tick_ms; 
    uint32_t dt_ms; 
};

struct vehicle_status_t {
    bool ready_pin_fresh;
    bool ready_to_drive;
    bool bse_error;
    bool any_faults;
    bool should_disable_inverter;
};

// written in ISRs, read in app_step
struct isr_state_t {  
    uint32_t motor_speed = 0;
    uint32_t motor_speed_tick = 0;

    bool inverter_enabled = 0;
    bool inverter_lockout = 1;

    uint32_t control_ticks = 0;
    uint32_t print_ticks = 0;

    bool ready_pin_seen = 0;
    uint32_t last_ready_pin_ms = 0;
};

// bookkeeping for loop only, doesn't need volatile
struct app_state_t {
    uint32_t seen_control = 0;
    uint32_t seen_print = 0;

    rtd_state_t rtd{};

    can_queue_t can{};
    bms_state_t bms{};
    inverter_state_t inverter{};

    control_state_t control{};
    brakes_state_t brakes{};
    regen_state_t regen{};

    loop_state_t loop{};
    version_state_t version{};
};

struct step_inputs_t {
    loop_timing_t timing;
    control_inputs_t control_inputs;
    isr_state_t snap;
    bms_limits_t lim;

    bool rtd_button;
    bool launch_control_enable;
    uint8_t  reset_cause;
};

struct step_outputs_t {
    int32_t torque_request;
    rtd_outputs_t rtd_outputs;
    can_queue_t& can_queue;
};

// HAL-free core logic, runnable on host
step_outputs_t app_step_core(app_state_t& app, const isr_state_t& snap, const step_inputs_t& in);