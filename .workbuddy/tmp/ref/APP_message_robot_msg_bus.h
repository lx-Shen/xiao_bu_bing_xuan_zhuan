#ifndef ROBOT_MSG_BUS_H
#define ROBOT_MSG_BUS_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* 【唯一写者】：bmi088_task */
typedef struct {
  float roll_deg;
  float pitch_deg;
  float yaw_deg;       /* [-180, 180] */
  float yaw_total_deg; /* 连续多圈角度 */
  float yaw_rate_dps;
  bool zero_ready; /* 零点标定完成 */
} Bus_IMU_State;

/* 【唯一写者】：gamepad_control   【读者】：c620_task */
typedef struct {
  float vx_mm_s;  /* +车头 */
  float vy_mm_s;  /* +车左 */
  float wz_rad_s; /* +逆时针 */
} Bus_Chassis_Cmd;

/* 【唯一写者】：gamepad_task */
typedef struct {
  float lx;
  float ly;
  float rx;
  float ry;
  float lt;
  float rt;
  uint16_t buttons;
  bool online;
} Bus_Gamepad_Data;

/* 【唯一写者】：c620_task */
typedef struct {
  float vx_real_mm_s;  /* 实测车体前进速度 (mm/s) */
  float vy_real_mm_s;  /* 实测车体左移速度 (mm/s) */
  float wz_real_rad_s; /* 实测车体自转角速度 (rad/s) */
  bool all_online;
} Bus_Motor_State;

/* 【唯一写者】：power_meter */
typedef struct {  
  float voltage;  /* 电压 (V) */
  float current;  /* 电流 (A) */
  float power;    /* 功率 (W) */
  float energy;   /* 电能 (Wh) */
  uint16_t status; /* 状态位 */
  bool data_valid; /* 0.0~1.0，表示总线数据的有效性，1.0 表示全部数据都有效 */
    bool online;        /* 总线在线标志，false 表示总线掉线 */

} Bus_Power_Meter_State;

typedef struct {
  Bus_IMU_State imu_state;
  Bus_Chassis_Cmd chassis_cmd;
  Bus_Gamepad_Data gamepad_data;
  Bus_Motor_State motor_state;
  Bus_Power_Meter_State power_meter_state;
} Bus_Robot_Bus;

extern Bus_Robot_Bus g_robot_bus;

#define BUS_Publish(topic, src_ptr)                                            \
  do {                                                                         \
    uint32_t primask = __get_PRIMASK();                                        \
    __disable_irq();                                                           \
    (topic) = *(src_ptr);                                                      \
    __set_PRIMASK(primask);                                                    \
  } while (0)

#define BUS_SUBSCRIBE(topic, dst_ptr)                                          \
  do {                                                                         \
    uint32_t primask = __get_PRIMASK();                                        \
    __disable_irq();                                                           \
    *(dst_ptr) = (topic);                                                      \
    __set_PRIMASK(primask);                                                    \
  } while (0)

#endif
