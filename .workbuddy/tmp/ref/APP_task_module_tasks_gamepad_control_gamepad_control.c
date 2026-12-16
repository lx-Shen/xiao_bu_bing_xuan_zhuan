#include "gamepad_control.h"
#include "Gamepad.h"
#include "pid.h"
#include "robot_msg_bus.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GAMEPAD_CONTROL_PERIOD_MS 10
#define GAMEPAD_CONTROL_DT_S 0.01f

#define GAMEPAD_BTN_X 0x4000u /* 16384，XInput X 键 */

#define DEG2RAD 0.0174532925f
#define GAMEPAD_RX_DEADZONE 1500.0f
#define YAW_ERR_DEADBAND_DEG 0.5f

typedef enum {
  Chassis_Mode_Normal = 0,
  Chassis_Mode_Spin,
} Chassis_Mode;

TaskHandle_t g_gamepad_control_task_handle = NULL;

volatile uint8_t g_gamepad_control_enable = 1;

float g_gamepad_control_max_vx_mm_s = 1500.0f;
float g_gamepad_control_max_vy_mm_s = 1000.0f;
float g_gamepad_control_max_wz_rad_s = 4.0f;
float g_gamepad_control_expo = 0.30f;

float Yaw_Kp = 0.18f;
float Yaw_Kd = 0.0f;
float Yaw_wz_rad = 3.0f;

static Pid_Instance yaw_pid;
static Chassis_Mode yaw_mode = Chassis_Mode_Normal;
static uint16_t last_buttons = 0;
static float target_yaw_deg = 0.0f;
static float init_yaw_deg = 0.0f;
static bool yaw_inited = false;

/* 摇杆原始值 → [-1, 1] 指数曲线：out = (1-k)·x + k·x³ */
static float Gamepad_Control_Curve(float raw) {
  float x = raw / 32767.0f;

  if (x > 1.0f) {
    x = 1.0f;
  } else if (x < -1.0f) {
    x = -1.0f;
  }

  return ((1.0f - g_gamepad_control_expo) * x) +
         (g_gamepad_control_expo * x * x * x);
}

static void Gamepad_Control_Stop(void) {
  const Bus_Chassis_Cmd cmd = {0};
  BUS_Publish(g_robot_bus.chassis_cmd, &cmd);
}

void Gamepad_Control_Task(void *argument) {
  (void)argument;

  Pid_Init(&yaw_pid, Yaw_Kp, 0.0f, Yaw_Kd, 0.0f, g_gamepad_control_max_wz_rad_s,
           0.0f);
  /* 角度环必须废掉 rpm 那套堵转判定，否则偏角 >20° 且当前角 <10° 时
   * 0.4s 后会被判"堵转"永久输出 0（只能靠 Pid_Reset 解开） */
  yaw_pid.block_target_min = 1.0e9f;
  yaw_pid.deadband = 0.0f;

  TickType_t last = xTaskGetTickCount();
  uint8_t last_enable = 0;

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(GAMEPAD_CONTROL_PERIOD_MS));

    Bus_Gamepad_Data pad = {0};
    Bus_IMU_State imu = {0};
    BUS_SUBSCRIBE(g_robot_bus.gamepad_data, &pad);
    BUS_SUBSCRIBE(g_robot_bus.imu_state, &imu);

    /* ---- 门禁 1：总开关，只在 1→0 那一帧发一次 Stop ---- */
    if (g_gamepad_control_enable == 0) {
      if (last_enable != 0) {
        Gamepad_Control_Stop();
        yaw_inited = false;
        Pid_Reset(&yaw_pid);
      }
      last_enable = 0;
      continue;
    }
    last_enable = 1;

    /* ---- 门禁 2：IMU 未标定完 / 手柄掉线 ---- */
    if ((!imu.zero_ready) || (!pad.online)) {
      Gamepad_Control_Stop();
      yaw_inited = false;
      yaw_mode = Chassis_Mode_Normal;
      Pid_Reset(&yaw_pid);
      continue;
    }

    /* ---- 门禁 3：首次就绪同步到当前车头角，防止第一帧冲 0° ---- */
    if (!yaw_inited) {
      target_yaw_deg = imu.yaw_total_deg;
      init_yaw_deg = imu.yaw_total_deg;
      last_buttons = pad.buttons;
      yaw_inited = true;
    }

    /* ---- X 按键上升沿切换模式 ---- */
    const uint16_t pressed =
        (uint16_t)(pad.buttons & (uint16_t)(~last_buttons));
    last_buttons = pad.buttons;

    if ((pressed & GAMEPAD_BTN_X) != 0) {
      if (yaw_mode == Chassis_Mode_Normal) {
        yaw_mode = Chassis_Mode_Spin;
        init_yaw_deg = imu.yaw_total_deg; /* 此刻车头 = 操作手正前方 */
      } else {
        yaw_mode = Chassis_Mode_Normal;
        target_yaw_deg = imu.yaw_total_deg; /* 必须同步，否则退出时倒转 */
        Pid_Reset(&yaw_pid);
      }
    }

    /* ---- 摇杆期望速度（操作手视角：+x 车头，+y 车左，+wz 逆时针） ---- */
    const float vx_cmd =
        Gamepad_Control_Curve(pad.ly) * g_gamepad_control_max_vx_mm_s;
    const float vy_cmd =
        -Gamepad_Control_Curve(pad.lx) * g_gamepad_control_max_vy_mm_s;
    const float wz_cmd =
        -Gamepad_Control_Curve(pad.rx) * g_gamepad_control_max_wz_rad_s;

    Bus_Chassis_Cmd cmd = {0};

    if (yaw_mode == Chassis_Mode_Normal) {
      cmd.vx_mm_s = vx_cmd;
      cmd.vy_mm_s = vy_cmd;

      if (fabsf(pad.rx) > GAMEPAD_RX_DEADZONE) {
        /* 操作手在主动转向：直接给角速度，目标角实时跟随 */
        cmd.wz_rad_s = wz_cmd;
        target_yaw_deg = imu.yaw_total_deg;
        Pid_Reset(&yaw_pid);
      } else {
        /* 右摇杆回中：角度闭环锁定航向 */
        yaw_pid.kp = Yaw_Kp;
        yaw_pid.kd = Yaw_Kd;
        yaw_pid.out_max = g_gamepad_control_max_wz_rad_s;

        if (fabsf(target_yaw_deg - imu.yaw_total_deg) < YAW_ERR_DEADBAND_DEG) {
          cmd.wz_rad_s = 0.0f;
        } else {
          cmd.wz_rad_s = Pid_Control(&yaw_pid, target_yaw_deg,
                                     imu.yaw_total_deg, GAMEPAD_CONTROL_DT_S);
        }
      }
    } else {
      /* 小陀螺：把操作手视角速度旋到车体系 */
      const float theta = (imu.yaw_total_deg - init_yaw_deg) * DEG2RAD;
      const float c = cosf(theta);
      const float s = sinf(theta);

      cmd.vx_mm_s = (vx_cmd * c) + (vy_cmd * s);
      cmd.vy_mm_s = (-vx_cmd * s) + (vy_cmd * c);
      cmd.wz_rad_s = Yaw_wz_rad;
    }

    BUS_Publish(g_robot_bus.chassis_cmd, &cmd);
  }
}
