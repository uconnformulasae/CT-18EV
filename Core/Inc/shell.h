#pragma once
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

void shell_init(CAN_HandleTypeDef* hcan);
void shell_start(void);
void shell_step(CAN_HandleTypeDef* hcan, IWDG_HandleTypeDef* hiwdg, uint8_t reset_cause);

//
void HAL_CAN_RxFifo0MsgPendingCallback_Impl(CAN_HandleTypeDef *hcan);
void HAL_TIM_PeriodElapsedCallback_Impl(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif