#ifndef RTD_H
#define RTD_H

#include <stdint.h>
#include <stdbool.h>
#include "control.h"
#include "soft_timer.h"

#define RTD_DEBOUNCE_TRIP_MS   170u /* Hold time required to latch */
#define RTD_DEBOUNCE_MAX_MS    333u /* Accumulator ceiling */
#define RTD_DEBOUNCE_FALL_NUM  4
#define RTD_DEBOUNCE_FALL_DEN  3
#define RTD_DEBOUNCE_DT_MAX_MS 50u  /* Per-step dt limit */

/* private state for RTD */
typedef struct {
    int32_t hold_scaled; /* Scaled by RTD_DEBOUNCE_FALL_DEN */
    bool ready_to_drive;
    soft_timer_t buzz_timer;
} rtd_state_t;

typedef struct {
    bool ready_to_drive;
    bool rtd_rising;
} rtd_status_t;

typedef struct {
    bool buzzer_on;
    bool light_on;
} rtd_outputs_t;

void rtd_init(rtd_state_t* self);

/* Update RTD debounce. Returns 1 once latched. */
uint8_t rtd_debounce_update(rtd_state_t* self, uint8_t held, uint32_t dt_ms);

uint32_t rtd_hold_ms(rtd_state_t* self);

rtd_status_t rtd_compute(
    rtd_state_t* rtd,
    const control_inputs_t* inputs,
    bool ready_pin_fresh,
    bool rtd_raw,
    uint32_t dt_ms
);

void rtd_set_ready(rtd_state_t* self, bool ready_to_drive);
void rtd_buzzer_timer_set_start(rtd_state_t* self, uint32_t start_ms);
bool rtd_buzz(const rtd_state_t* self, uint32_t tick_ms);

#endif /* RTD_H */
