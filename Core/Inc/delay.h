#ifndef __DELAY_H
#define __DELAY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 使用前调用一次：使能 DWT 周期计数器作为微秒时基 */
void Delay_Init(void);

/* 微秒级延时（阻塞，基于 DWT，不依赖中断，可在中断里调用） */
void delay_us(uint32_t us);

/* 毫秒级延时（阻塞，内部由 delay_us 累加，不依赖 SysTick/uwTick） */
void delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* __DELAY_H */
