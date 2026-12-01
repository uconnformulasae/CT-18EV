#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t start_ms;
    uint32_t period_ms;
} soft_timer_t;

void soft_timer_init(soft_timer_t* self, uint32_t period_ms);
void soft_timer_set_start(soft_timer_t* self, uint32_t start_ms);
bool soft_timer_check_periodic(soft_timer_t* self, uint32_t now_ms);
bool soft_timer_check_oneshot(const soft_timer_t* self, uint32_t now_ms);