#ifndef PWR_MANAGER_H
#define PWR_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32f0xx_hal.h"
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

// trigger_mode uses HAL GPIO IT modes:
//   GPIO_MODE_IT_FALLING / GPIO_MODE_IT_RISING / GPIO_MODE_IT_RISING_FALLING

void PwrManager_Init(uint32_t debounce_ms, uint32_t trigger_mode);
void PwrManager_SetDebounce(uint32_t debounce_ms);
void PwrManager_SetTrigger(uint32_t trigger_mode);

void PwrManager_SetPower(bool on);
bool PwrManager_GetPower(void);

#ifdef __cplusplus
}
#endif

#endif // PWR_MANAGER_H

