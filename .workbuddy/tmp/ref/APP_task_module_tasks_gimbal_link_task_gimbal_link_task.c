#include "gimbal_link_task.h"

#include <math.h>
#include <stdbool.h>

#include "app_init.h"
#include "gimbal_link.h"
#include "robot_msg_bus.h"

#define DEG2RAD (3.14159265f / 180.0f)

TaskHandle_t g_gimbal_link_task_handle = NULL;

volatile float g_follow_kp           = 0.08f; /* 底盘跟随 P 增益：(rad/s)/deg */
volatile float g_follow_deadband_deg = 1.5f;  /* 偏角小于 1.5° 不转，防微抖 */
volatile float g_link_spin_wz        = 4.0f;  /* 小陀螺角速度 (rad/s) */

void Gimbal_Link_Task(void *argument) {
  (void)argument;
  Gimbal_Link_Instance *link = App_Get_Gimbal_Link();
  TickType_t wake = xTaskGetTickCount();
  bool was_online = false;

  for (;;) {
    /* 1. 每 10 ms 把底盘实测角速度和在线状态发给云台 (0x402) */
    Bus_Motor_State motor = {0};
    Bus_Power_Meter_State pm = {0};
    BUS_SUBSCRIBE(g_robot_bus.motor_state, &motor);
    BUS_SUBSCRIBE(g_robot_bus.power_meter_state, &pm);

    uint8_t status = 0x01;
    if (motor.all_online) status |= 0x02;
    if (pm.online)        status |= 0x04;
    Gimbal_Link_Send_Status(link, motor.wz_real_rad_s, status);

    /* 2. 检查云台是否在线 (0x401) */
    if (Gimbal_Link_IsOnline(link)) {
      was_online = true;
      Gimbal_Link_Cmd gcmd = link->cmd;
      Bus_Chassis_Cmd cmd = {0};

      if (gcmd.mode != 0) {
        /* 把“枪口视角速度”旋到“底盘车体坐标系” */
        float theta = gcmd.yaw_deg * DEG2RAD;
        float c = cosf(theta);
        float s = sinf(theta);
        cmd.vx_mm_s = gcmd.vx_mm * c + gcmd.vy_mm * s;
        cmd.vy_mm_s = -gcmd.vx_mm * s + gcmd.vy_mm * c;

        if (gcmd.mode == 1) {
          /* 模式 1：底盘跟随云台 */
          if (fabsf(gcmd.yaw_deg) > g_follow_deadband_deg) {
            cmd.wz_rad_s = g_follow_kp * gcmd.yaw_deg;
          }
        } else if (gcmd.mode == 2) {
          /* 模式 2：真·云台视角小陀螺 */
          cmd.wz_rad_s = g_link_spin_wz;
        }
      }

      BUS_Publish(g_robot_bus.chassis_cmd, &cmd);
    } else if (was_online) {
      /* 刚从在线变离线：发一次全 0 急停，之后把控制权还给本地手柄 */
      Bus_Chassis_Cmd stop = {0};
      BUS_Publish(g_robot_bus.chassis_cmd, &stop);
      was_online = false;
    }

    vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
  }
}
