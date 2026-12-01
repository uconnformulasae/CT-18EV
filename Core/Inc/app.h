#pragma once
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

#include "config.h"
#include "pinout.h"
#include "can_tx.h"
#include "rtd.h"
#include "regen.h"
#include "bms_limits.h"
#include "control.h"
#include "version.h"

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
    regen_state_t regen{};
    bms_state_t bms{};

    inverter_state_t inverter{};
    control_state_t control{};
    brakes_state_t brakes{};
    loop_state_t loop{};
    version_state_t version{};
};


void app_init(CAN_HandleTypeDef* hcan);
void app_start();
void app_step(IWDG_HandleTypeDef* hiwdg, uint8_t reset_cause);

//
void HAL_CAN_RxFifo0MsgPendingCallback_Impl(CAN_HandleTypeDef *hcan);
void HAL_TIM_PeriodElapsedCallback_Impl(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif