#ifndef __CHASSIS_H
#define __CHASSIS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 减速比：电机轴转 30 圈 = 轮子转 1 圈（与 head.c 里 Calculate_RPM 的 30 一致） */
#define CHASSIS_GEAR_RATIO   30.0f

/* 单轮目标转速上限（电机轴 rpm），防止指令打错把车甩出去 */
#define CHASSIS_RPM_MAX      130.0f

/* 原地旋转时四个轮子的转向分配：实测不对就改这里的 +1 / -1，
 * 原则是「左侧两轮同向、右侧两轮反向」 */
#define CHASSIS_SPIN_M1      (+1)
#define CHASSIS_SPIN_M2      (+1)
#define CHASSIS_SPIN_M3      (-1)
#define CHASSIS_SPIN_M4      (-1)

/* 横移方向：实测车往反方向平移就改成 -1.0f */
#define CHASSIS_VY_SIGN   (+1.0f)


/* 一次性初始化：编码器 -> PID -> 电机驱动，顺序不能调换 */
void Chassis_Init(void);

/* 放在主循环里跑，内部按 20ms 节拍更新四路 PID */
void Chassis_Update(void);

/* 定距行驶：走 meters 米（负数后退）后自动停，rpm 为行驶速度 */
void Chassis_MoveDistance(float meters, float rpm);
uint8_t Chassis_MoveDone(void);        /* 1 = 已到位 */
float Chassis_GetDistance(void);     /* 已走距离，单位米，带符号 */



/* 直接给电机轴目标转速（内部单位），超出 CHASSIS_RPM_MAX 自动限幅 */
void Chassis_SetMotorRpm(float rpmM1, float rpmM2, float rpmM3, float rpmM4);

/* 给轮子目标转速，内部乘减速比换成电机轴转速 */
void Chassis_SetWheelRpm(float rpmM1, float rpmM2, float rpmM3, float rpmM4);

/* 四个轮子同速前进（负数后退） */
void Chassis_Forward(float wheel_rpm);

/* 原地旋转：wheel_rpm 为正转一个方向，为负转另一个方向 */
void Chassis_Spin(float wheel_rpm);

void Chassis_SpinDrive(float v_rpm, float spin_rpm);
void Chassis_SpinDriveStop(void);
void Chassis_SpinDriveDistance(float meters, float v_rpm, float spin_rpm);
void Chassis_SpinDriveRoundTrip(float meters, float v_rpm, float spin_rpm);
void Chassis_SpinDriveDistanceWait(float meters, float v_rpm,
                                   float spin_rpm, uint8_t keep_spin);
uint8_t Chassis_SpinDriveWaitReady(void);
void Chassis_SpinDriveReturn(void);
uint8_t Chassis_SpinDriveDone(void);
float Chassis_GetSpinTravel(void);
extern volatile float g_spin_deg;
extern volatile float g_spin_w;
extern volatile float g_spin_travel;


/* 停车（目标给 0，PID 会把速度拉回 0 并保持） */
void Chassis_Stop(void);

/* 取消所有任务（定距、边走边转、等待/往返）并把电机目标清零 */
void Chassis_AbortAll(void);

void Chassis_SetSpeed(float vx, float vy, float w);


#ifdef __cplusplus
}
#endif

#endif /* __CHASSIS_H */
