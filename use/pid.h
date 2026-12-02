#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {

#endif

#include "stm32f4xx_hal.h"
#include "head.h"

#define PID_SPD_WIN   5


typedef struct
{
    volatile float kp;
    volatile float ki;
    volatile float kd;


    volatile float target;// 目标速度
    volatile float actual;// 实际速度
    volatile float out;// PID 输出

    float err0;// 当前误差  
    float err1;// 上一次误差
    float integ;// 积分项
    float last_target;// 上一拍的目标速度，用于自动检测降速/换向（Watch 直接改 target 也生效）
    uint8_t enable;// PID 使能标志
    uint8_t stalled;// 是否失速
    uint8_t stall_cnt;// 失速计数

    int16_t win[PID_SPD_WIN];// 速度窗口，用于计算平均速度
    uint8_t win_idx;// 速度窗口索引
    int32_t last_total;// 上一次编码器总计数
    int32_t win_sum;// 速度窗口总和，用于计算平均速度

    uint32_t last_tick;// 上一次计算 PID 的时间戳（毫秒）
    Encoder_t *encoder_inst;   // <==== 新增：绑定这个PID对应的编码器

    // 新：接收编码器结构体指针
    int32_t (*read_enc)(Encoder_t *enc);//  读取编码器计数的函数指针
    void (*set_speed)(int16_t);//  设置电机速度的函数指针
} PID_CH;



float ReadSpeed(PID_CH *c);
void PID_Init(PID_CH *c);
void PID_SetTarget(PID_CH *c, float rpm);
void PID_Enable(PID_CH *c, uint8_t en);
void PID_Update(PID_CH *c);
void PID_SetParam(PID_CH *c, float kp, float ki, float kd);

extern PID_CH chM1;
extern PID_CH chM2;
extern PID_CH chM3;
extern PID_CH chM4;

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */
