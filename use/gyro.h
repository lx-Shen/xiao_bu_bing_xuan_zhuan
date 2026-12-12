#ifndef __GYRO_H
#define __GYRO_H

#include "main.h"

void Gyro_Init(void);
void Gyro_Poll(void);//只要缓冲里还有字节，就循环拿出来，交给状态机 `f_st`。
float Gyro_YawTotal(void);///* 连续累计航向角，单位 deg，跨 ±180 不跳变 */
float Gyro_Yaw(void);// 航向角
float Gyro_Rate(void);// yaw 角速度（deg/s）
uint8_t Gyro_Ok(void);// 判断陀螺仪是否正常活着：最近 100ms 收到合法帧 → 1；超时失联 → 0


#endif