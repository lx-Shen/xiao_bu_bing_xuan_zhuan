#ifndef __GYRO_H
#define __GYRO_H

#include "main.h"

/* ===================== 陀螺仪串口选择 =====================
 * 0 = USART2，PA2/PA3（原设计，不占用命令口）
 * 1 = USART1，PA9/PA10（临时验证用，命令口自动让位）
 *
 * 切换只改下面这一个数字：gyro.c 的引脚/外设/中断、uart.c 的
 * 命令口、main.c 的初始化都会跟着变，不用手动改别处。
 *
 * 注意：F407 上 PA9/PA10 的 AF7 在芯片内部固定连到 USART1，
 *       USART2 的复用脚只有 PA2/PA3（或 PD5/PD6），两者不能混用。
 */
#define GYRO_USE_USART1  1

void Gyro_Init(void);
void Gyro_Poll(void);//只要缓冲里还有字节，就循环拿出来，交给状态机 `f_st`。
float Gyro_YawTotal(void);///* 连续累计航向角，单位 deg，跨 ±180 不跳变 */
float Gyro_Yaw(void);// 航向角
float Gyro_Rate(void);// yaw 角速度（deg/s）
uint8_t Gyro_Ok(void);// 判断陀螺仪是否正常活着：最近 100ms 收到合法帧 → 1；超时失联 → 0


#endif