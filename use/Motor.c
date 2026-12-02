#include "Motor.h"

/* ==========================================================================
 * PWM 硬件映射（依据原理图 xiao_bu_bing_xuan_zhuan）
 *
 *   U39 TB6612 #1 :  PWMA = TIM8_CH4 (PC9)  -> 电机1 (AIN1/AIN2)
 *                    PWMB = TIM8_CH3 (PC8)  -> 电机2 (BIN1/BIN2)
 *   U40 TB6612 #2 :  PWMA = TIM8_CH1 (PC6)  -> 电机3 (AIN3/AIN4)
 *                    PWMB = TIM8_CH2 (PC7)  -> 电机4 (BIN3/BIN4)
 *
 *   方向脚 AIN1..AIN4 / BIN1..BIN4 见 Motor.h（全部在 GPIOE）
 *   STBY 在板上直接接 3V3，VM = 12V，无需软件干预
 *
 *   TIM8 的初始化（时钟使能、PC6~PC9 复用、PSC/ARR、4 个通道）由 CubeMX 生成的
 *   MX_TIM8_Init() 负责，本文件只取用 htim8 并写 CCR。CubeMX 里需配置：
 *     TIM8  : PSC = 79, ARR = 999, PWM Generation CH1~CH4, 极性 High
 *     CH1   -> PC6   CH2 -> PC7   CH3 -> PC8   CH4 -> PC9
 * ========================================================================== */

#define MOTOR_PWM_TIM       (&htim8)
#define MOTOR_M1_CHANNEL    TIM_CHANNEL_4
#define MOTOR_M2_CHANNEL    TIM_CHANNEL_3
#define MOTOR_M3_CHANNEL    TIM_CHANNEL_1
#define MOTOR_M4_CHANNEL    TIM_CHANNEL_2

#define MOTOR_SPEED_MAX     1000

static int16_t motor_speed_M1 = 0;
static int16_t motor_speed_M2 = 0;
static int16_t motor_speed_M3 = 0;
static int16_t motor_speed_M4 = 0;

static uint16_t MOTOR_SpeedToCompare(int16_t speed);

/* 速度 0~1000 线性映射到 CCR 0~ARR(999) */
static uint16_t MOTOR_SpeedToCompare(int16_t speed)
{
    uint32_t arr;
    uint32_t mag;

    if (speed > MOTOR_SPEED_MAX)
        speed = MOTOR_SPEED_MAX;
    if (speed < -MOTOR_SPEED_MAX)
        speed = -MOTOR_SPEED_MAX;

    arr = __HAL_TIM_GET_AUTORELOAD(MOTOR_PWM_TIM);
    mag = (uint32_t)((speed < 0) ? -speed : speed);

    return (uint16_t)((mag * arr) / MOTOR_SPEED_MAX);
}

/* --------------------------------------------------------------------------
 * 电机初始化
 * -------------------------------------------------------------------------- */
void MOTOR_M1_Init(void)
{
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M1_CHANNEL, 0);
    HAL_TIM_PWM_Start(MOTOR_PWM_TIM, MOTOR_M1_CHANNEL);

    motor_speed_M1 = 0;
}

void MOTOR_M2_Init(void)
{
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M2_CHANNEL, 0);
    HAL_TIM_PWM_Start(MOTOR_PWM_TIM, MOTOR_M2_CHANNEL);

    motor_speed_M2 = 0;
}

void MOTOR_M3_Init(void)
{
    HAL_GPIO_WritePin(AIN3_GPIO_Port, AIN3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN4_GPIO_Port, AIN4_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M3_CHANNEL, 0);
    HAL_TIM_PWM_Start(MOTOR_PWM_TIM, MOTOR_M3_CHANNEL);

    motor_speed_M3 = 0;
}

void MOTOR_M4_Init(void)
{
    HAL_GPIO_WritePin(BIN3_GPIO_Port, BIN3_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN4_GPIO_Port, BIN4_Pin, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M4_CHANNEL, 0);
    HAL_TIM_PWM_Start(MOTOR_PWM_TIM, MOTOR_M4_CHANNEL);

    motor_speed_M4 = 0;
}

/* --------------------------------------------------------------------------
 * 调速：正数正转，负数反转，0 停止（滑行）
 * -------------------------------------------------------------------------- */
void MOTOR_M1_SetSpeed(int16_t speed)
{
    static int16_t last_speed_M1 = 0;

    if (speed > MOTOR_SPEED_MAX)
        speed = MOTOR_SPEED_MAX;
    if (speed < -MOTOR_SPEED_MAX)
        speed = -MOTOR_SPEED_MAX;

    /* 换向前先撤掉占空比并断开桥臂，避免直通 */
    if ((last_speed_M1 >= 0 && speed < 0) || (last_speed_M1 < 0 && speed >= 0))
    {
        __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M1_CHANNEL, 0);
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    }

    if (speed > 0)
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M1_CHANNEL, MOTOR_SpeedToCompare(speed));

    motor_speed_M1 = speed;
    last_speed_M1 = speed;
}

void MOTOR_M2_SetSpeed(int16_t speed)
{
    static int16_t last_speed_M2 = 0;

    if (speed > MOTOR_SPEED_MAX)
        speed = MOTOR_SPEED_MAX;
    if (speed < -MOTOR_SPEED_MAX)
        speed = -MOTOR_SPEED_MAX;

    if ((last_speed_M2 >= 0 && speed < 0) || (last_speed_M2 < 0 && speed >= 0))
    {
        __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M2_CHANNEL, 0);
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    }

    if (speed > 0)
    {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M2_CHANNEL, MOTOR_SpeedToCompare(speed));

    motor_speed_M2 = speed;
    last_speed_M2 = speed;
}

void MOTOR_M3_SetSpeed(int16_t speed)
{
    static int16_t last_speed_M3 = 0;

    if (speed > MOTOR_SPEED_MAX)
        speed = MOTOR_SPEED_MAX;
    if (speed < -MOTOR_SPEED_MAX)
        speed = -MOTOR_SPEED_MAX;

    if ((last_speed_M3 >= 0 && speed < 0) || (last_speed_M3 < 0 && speed >= 0))
    {
        __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M3_CHANNEL, 0);
        HAL_GPIO_WritePin(AIN3_GPIO_Port, AIN3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN4_GPIO_Port, AIN4_Pin, GPIO_PIN_RESET);
    }

    if (speed > 0)
    {
        HAL_GPIO_WritePin(AIN3_GPIO_Port, AIN3_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN4_GPIO_Port, AIN4_Pin, GPIO_PIN_RESET);
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(AIN3_GPIO_Port, AIN3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN4_GPIO_Port, AIN4_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(AIN3_GPIO_Port, AIN3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN4_GPIO_Port, AIN4_Pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M3_CHANNEL, MOTOR_SpeedToCompare(speed));

    motor_speed_M3 = speed;
    last_speed_M3 = speed;
}

void MOTOR_M4_SetSpeed(int16_t speed)
{
    static int16_t last_speed_M4 = 0;

    if (speed > MOTOR_SPEED_MAX)
        speed = MOTOR_SPEED_MAX;
    if (speed < -MOTOR_SPEED_MAX)
        speed = -MOTOR_SPEED_MAX;

    if ((last_speed_M4 >= 0 && speed < 0) || (last_speed_M4 < 0 && speed >= 0))
    {
        __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M4_CHANNEL, 0);
        HAL_GPIO_WritePin(BIN3_GPIO_Port, BIN3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN4_GPIO_Port, BIN4_Pin, GPIO_PIN_RESET);
    }

    if (speed > 0)
    {
        HAL_GPIO_WritePin(BIN3_GPIO_Port, BIN3_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN4_GPIO_Port, BIN4_Pin, GPIO_PIN_RESET);
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(BIN3_GPIO_Port, BIN3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN4_GPIO_Port, BIN4_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(BIN3_GPIO_Port, BIN3_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN4_GPIO_Port, BIN4_Pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M4_CHANNEL, MOTOR_SpeedToCompare(speed));

    motor_speed_M4 = speed;
    last_speed_M4 = speed;
}

/* 停止（滑行）：方向脚全低，PWM 归零 */
void MOTOR_StopAll(void)
{
    MOTOR_M1_SetSpeed(0);
    MOTOR_M2_SetSpeed(0);
    MOTOR_M3_SetSpeed(0);
    MOTOR_M4_SetSpeed(0);
}

/* 刹车：PWM 归零 + 两个方向脚同时拉高（短接绕组） */
void MOTOR_BrakeAll(void)
{
    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M1_CHANNEL, 0);
    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M2_CHANNEL, 0);
    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M3_CHANNEL, 0);
    __HAL_TIM_SET_COMPARE(MOTOR_PWM_TIM, MOTOR_M4_CHANNEL, 0);

    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN3_GPIO_Port, AIN3_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN4_GPIO_Port, AIN4_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN3_GPIO_Port, BIN3_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN4_GPIO_Port, BIN4_Pin, GPIO_PIN_SET);

    motor_speed_M1 = 0;
    motor_speed_M2 = 0;
    motor_speed_M3 = 0;
    motor_speed_M4 = 0;
}
