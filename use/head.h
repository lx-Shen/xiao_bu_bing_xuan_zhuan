#ifndef __HEAD_H
#define __HEAD_H
#include "main.h"

typedef struct
{
    TIM_HandleTypeDef *htim; // 定时器句柄
    int32_t encoder_count;// 当前编码器计数
    int32_t last_encoder_count;// 上一次编码器计数
    float motor_rpm;// 当前电机转速（单位：RPM）
    uint32_t last_capture_time;// 上一次捕获时间（单位：毫秒）
    uint16_t last_hw_cnt;// 上一次硬件计数值
    int8_t dir;// 计数方向：+1 正转计数递增；-1 取反（闭环符号校验用）
} Encoder_t;

extern Encoder_t encM1;
extern Encoder_t encM2;
extern Encoder_t encM3;
extern Encoder_t encM4;

void Encoder_Init(Encoder_t *encoder, TIM_HandleTypeDef *htim);
void Encoder_SetDir(Encoder_t *encoder, int8_t dir);
int32_t Read_Encoder_Extended(Encoder_t *encoder);
float Calculate_RPM(Encoder_t *encoder);

#endif /* __HEAD_H */
