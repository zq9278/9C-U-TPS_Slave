//
// Created by zq on 25-7-31.
//

#ifndef SYS_H
#define SYS_H
#include "stm32f0xx.h"
#include "main.h"
uint16_t calc_delay_us(float power);
// 使 PTC 关闭
#define PTC_OFF()    HAL_GPIO_WritePin(TRIAC_EN_GPIO_Port, TRIAC_EN_Pin, GPIO_PIN_RESET)
// 使 PTC 打开
#define PTC_ON()     HAL_GPIO_WritePin(TRIAC_EN_GPIO_Port, TRIAC_EN_Pin, GPIO_PIN_SET)
#endif //SYS_H