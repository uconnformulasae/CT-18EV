#include "soft_timer.h"

void soft_timer_init(soft_timer_t* self, uint32_t period_ms) {
    self->start_ms = 0;
    self->period_ms = period_ms;
}

void soft_timer_set_start(soft_timer_t* self, uint32_t start_ms) {
    self->start_ms = start_ms;
}

bool soft_timer_check_periodic(soft_timer_t* self, uint32_t now_ms) {
    if (now_ms - self->start_ms < self->period_ms) return false;
    self->start_ms = now_ms;
    return true;
}

bool soft_timer_check_oneshot(const soft_timer_t* self, uint32_t now_ms) {
    return now_ms - self->start_ms >= self->period_ms; 
}