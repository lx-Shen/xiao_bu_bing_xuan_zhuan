#include "stm32f4xx_hal.h"
#include "tim.h"
#include "gpio.h"
#include "head.h"

void Encoder_Init(Encoder_t *encoder, TIM_HandleTypeDef *htim)
{
    encoder->htim = htim;

    // 启动编码器计数器
    HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(htim, 0); // 将计数器清零
    
    encoder->encoder_count = 0;
    encoder->last_encoder_count = 0;
    encoder->motor_rpm = 0.0f;
    encoder->last_capture_time = HAL_GetTick();
    encoder->last_hw_cnt = __HAL_TIM_GET_COUNTER(htim);
    encoder->dir = 1;
}

/* 设置计数方向：当「电机给正速度」和「编码器计数递增」方向不一致时，
 * 用 Encoder_SetDir(&encMx, -1) 把这个轮的计数取反，否则闭环会变成正反馈 */
void Encoder_SetDir(Encoder_t *encoder, int8_t dir)
{
    encoder->dir = (dir < 0) ? -1 : 1;
}

int32_t Read_Encoder_Extended(Encoder_t *encoder)
{
    uint16_t curr_hw_cnt = __HAL_TIM_GET_COUNTER(encoder->htim);

    /* 16 位计数器差值：转成 int16_t 后回绕自动被解释成正确方向
     *   65535 -> 0    得 +1（正转溢出）
     *   0     -> 65535 得 -1（反转下溢）
     * 前提：两次调用之间的计数变化不超过 ±32767，即调用间隔不能太长，
     * 300rpm 时约 5 秒就会越界，正常 20~50ms 的控制周期完全安全 */
    int16_t delta = (int16_t)(curr_hw_cnt - encoder->last_hw_cnt);

    encoder->encoder_count += (int32_t)delta * (int32_t)encoder->dir;
    encoder->last_hw_cnt = curr_hw_cnt;
    return encoder->encoder_count;
}

float Calculate_RPM(Encoder_t *encoder)
{
    Read_Encoder_Extended(encoder); // 更新编码器计数
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - encoder->last_capture_time;
    if(dt < 1) dt = 1; // 防止除以零

    int32_t pulses = encoder->encoder_count - encoder->last_encoder_count;

    float line = 44.0f; // 每转脉冲数
    float ratio = 30.0f; // 减速比
    float dt_s = dt / 1000.0f; // 转换为秒

    encoder->motor_rpm = (pulses / line) * (60.0f / dt_s) / ratio;

    encoder->last_encoder_count = encoder->encoder_count;
    encoder->last_capture_time = now;
    return encoder->motor_rpm;
}
