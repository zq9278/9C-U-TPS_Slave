// Simple user timing utilities using HAL tick
#include "USER_TIM.h"

void USER_TIM_Init(void)
{
    // SysTick is already configured by HAL_Init/clock setup.
}

uint32_t USER_TIM_Millis(void)
{
    return HAL_GetTick();
}

void USER_TIM_Delay(uint32_t ms)
{
    HAL_Delay(ms);
}

bool USER_TIM_Elapsed(uint32_t start_ms, uint32_t interval_ms)
{
    return (HAL_GetTick() - start_ms) >= interval_ms;
}
