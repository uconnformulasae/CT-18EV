#include "rtd.h"
#include "config.h"

#define HOLD_MAX_SCALED  ((int32_t)RTD_DEBOUNCE_MAX_MS * RTD_DEBOUNCE_FALL_DEN)
#define HOLD_TRIP_SCALED ((int32_t)RTD_DEBOUNCE_TRIP_MS * RTD_DEBOUNCE_FALL_DEN)

void rtd_init(rtd_state_t* self)
{
    self->hold_scaled = 0;
    self->ready_to_drive = 0;
    soft_timer_init(&self->buzz_timer, RTD_BUZZER_MS);
}

uint8_t rtd_debounce_update(rtd_state_t* self, uint8_t held, uint32_t dt_ms)
{
    if (dt_ms > RTD_DEBOUNCE_DT_MAX_MS) {
        dt_ms = RTD_DEBOUNCE_DT_MAX_MS;
    }

    if (held) {
        self->hold_scaled += (int32_t)dt_ms * RTD_DEBOUNCE_FALL_DEN;
    } else {
        self->hold_scaled -= (int32_t)dt_ms * RTD_DEBOUNCE_FALL_NUM;
    }

    if (self->hold_scaled < 0) {
        self->hold_scaled = 0;
    }
    if (self->hold_scaled > HOLD_MAX_SCALED) {
        self->hold_scaled = HOLD_MAX_SCALED;
    }

    return (self->hold_scaled > HOLD_TRIP_SCALED) ? 1u : 0u;
}

uint32_t rtd_hold_ms(rtd_state_t* self)
{
    return (uint32_t)(self->hold_scaled / RTD_DEBOUNCE_FALL_DEN);
}

rtd_status_t rtd_compute(
    rtd_state_t* rtd,
    const control_inputs_t* inputs,
    bool ready_pin_fresh,
    bool rtd_raw,
    uint32_t dt_ms
) {
    rtd_raw = rtd_raw & inputs->brakes.brake_pressed & inputs->throttle.tps < TMAP_DEADBAND_LOW;
    
    bool ready_to_drive = rtd->ready_to_drive;

    if (rtd_debounce_update(rtd, rtd_raw, dt_ms)) {
        ready_to_drive = true;
    }

    ready_to_drive &= ready_pin_fresh;
    bool rtd_rising = ready_to_drive && !rtd->ready_to_drive;
    
    return (rtd_status_t) {
        .ready_to_drive = ready_to_drive,
        .rtd_rising = rtd_rising
    };
}

void rtd_set_ready(rtd_state_t* self, bool ready_to_drive) {
    self->ready_to_drive = ready_to_drive;
}

void rtd_buzzer_timer_set_start(rtd_state_t* self, uint32_t start_ms) {
    soft_timer_set_start(&self->buzz_timer, start_ms);
}

bool rtd_buzz(const rtd_state_t* self, uint32_t tick_ms) {
    return self->ready_to_drive && !soft_timer_check_oneshot(&self->buzz_timer, tick_ms);
}