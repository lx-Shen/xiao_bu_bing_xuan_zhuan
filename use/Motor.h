#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"
#include "tim.h"
#include "gpio.h"
#include "stm32f4xx_hal.h"


#define AIN1_GPIO_Port GPIOE
#define AIN1_Pin GPIO_PIN_12
#define AIN2_GPIO_Port GPIOE
#define AIN2_Pin GPIO_PIN_13

#define AIN3_GPIO_Port GPIOE
#define AIN3_Pin GPIO_PIN_3
#define AIN4_GPIO_Port GPIOE
#define AIN4_Pin GPIO_PIN_2

#define BIN1_GPIO_Port GPIOE
#define BIN1_Pin GPIO_PIN_15
#define BIN2_GPIO_Port GPIOE
#define BIN2_Pin GPIO_PIN_14

#define BIN3_GPIO_Port GPIOE
#define BIN3_Pin GPIO_PIN_4
#define BIN4_GPIO_Port GPIOE
#define BIN4_Pin GPIO_PIN_5

void MOTOR_M1_Init(void);
void MOTOR_M2_Init(void);
void MOTOR_M3_Init(void);
void MOTOR_M4_Init(void);

void MOTOR_M1_SetSpeed(int16_t speed);
void MOTOR_M2_SetSpeed(int16_t speed);
void MOTOR_M3_SetSpeed(int16_t speed);
void MOTOR_M4_SetSpeed(int16_t speed);
void MOTOR_StopAll(void);
void MOTOR_BrakeAll(void);

#endif // __MOTOR_H