#include "timer.h"

void timer_init(timer_t* self, uint32_t period_ms) {
    self->start_ms = 0;
    self->period_ms = period_ms;
}

void timer_set_start(timer_t* self, uint32_t start_ms) {
    self->start_ms = start_ms;
}

bool timer_check_periodic(timer_t* self, uint32_t now_ms) {
    if (now_ms - self->start_ms < self->period_ms) return false;
    self->start_ms = now_ms;
    return true;
}

bool timer_check_oneshot(const timer_t* self, uint32_t now_ms) {
    return now_ms - self->start_ms >= self->period_ms; 
}