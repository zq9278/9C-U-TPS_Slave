// Simple user timing utilities using HAL tick
#ifndef USER_TIM_H
#define USER_TIM_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32f0xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

void USER_TIM_Init(void);
uint32_t USER_TIM_Millis(void);
void USER_TIM_Delay(uint32_t ms);
bool USER_TIM_Elapsed(uint32_t start_ms, uint32_t interval_ms);

#ifdef __cplusplus
}
#endif

#endif // USER_TIM_H
