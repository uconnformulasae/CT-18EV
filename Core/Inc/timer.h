#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t start_ms;
    uint32_t period_ms;
} timer_t;

void timer_init(timer_t* self, uint32_t period_ms);
void timer_set_start(timer_t* self, uint32_t start_ms);
bool timer_check_periodic(timer_t* self, uint32_t now_ms);
bool timer_check_oneshot(const timer_t* self, uint32_t now_ms);