//
// Created by zq on 25-7-31.
//

#include "SYS.h"
#include "AppMain.h"
#include <math.h>

// #define PI 3.1415926
//
// // power: 0~1
// uint16_t calc_delay_us(float power)
// {
//     // 反推导通角α，采用数值法
//     float alpha = 0;
//     float step = PI / 2;
//     float target = power;
//     for(int i=0; i<10; i++) {
//         float p_now = 1 - alpha/PI + sin(2*alpha)/(2*PI);
//         if(p_now > target)
//             alpha += step;
//         else
//             alpha -= step;
//         step /= 2;
//     }
//     float delay = 10000 * alpha / PI; // delay = α / π * 10ms
//     return (uint16_t)delay;
// }
#include <math.h>
#ifndef PI
#define PI 3.14159265f
#endif