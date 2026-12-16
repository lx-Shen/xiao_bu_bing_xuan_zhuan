#include "c620_task.h"

#include "app_debug.h"
#include "app_init.h"
#include "c620.h"
#include "chassis.h"
#include "main.h"
#include "pid.h"
#include "robot_msg_bus.h"
#include "slope.h"
#include "power_limit.h"

#define C620_TASK_PERIOD_MS 1
#define C620_CTRL_DT 0.001f
#define C620_RAW_PER_AMP ((float)C620_CURRENT_MAX / C620_CURRENT_MAX_A)

/* 可在调试器中实时修改的调参变量 */
float g_c620_speed_limit_a = 8.0f;
float g_c620_speed_kp = 80.0f;
float g_c620_speed_ki = 30.0f;
float g_c620_speed_kd = 0.0f;
float g_c620_speed_kf = 4.5f;
/* 动态功率模型参数（已用彩屏功率计实测稳态拟合，底盘 120 W 留 5 W 安全裕量） */
float g_power_k0 = 0.28f;
float g_power_k1 = 0.030f;
float g_power_k2 = 0.25f;
float g_power_static_w = 5.6f; /* 功率计实测静置待机功耗 */
float g_power_limit_w = 115.0f; /* 目标总功率上限 (W) */

/* 调试观测：预测总功率 & 缩放系数 */
float g_power_pred_w = 0.0f;
float g_power_scale = 1.0f;
/* 逐轮库伦静摩擦前馈：辊子换料后四轮起转电流差异大，必须分开标。
 * 下标与 CAN ID 一致：[0]=ID1/左前  [1]=ID2/右前  [2]=ID3/左后  [3]=ID4/右后 */
float g_c620_speed_kc[APP_C620_MOTOR_NUM] = {420.0f, 540.0f, 500.0f, 320.0f};
float g_c620_speed_integral_ratio = 0.6f;

float g_c620_ramp_inc = 1.5f;
float g_c620_ramp_dec = 3.0f;

float g_c620_target_rpm[APP_C620_MOTOR_NUM] = {0};

static Pid_Instance speed_pid[APP_C620_MOTOR_NUM];
static Slope_Instance s_slope[APP_C620_MOTOR_NUM];

TaskHandle_t g_c620_task_handle = NULL;

#define C620_BLOCK_RETRY_MS 2000
static uint16_t s_block_retry_ms[APP_C620_MOTOR_NUM];

static void C620_UpdateTarget(void) {
  Bus_Chassis_Cmd bus_cmd = {0};
  BUS_SUBSCRIBE(g_robot_bus.chassis_cmd, &bus_cmd);

  const Chassis_Velocity_t cmd = {bus_cmd.vx_mm_s, bus_cmd.vy_mm_s,
                                  bus_cmd.wz_rad_s};
  Chassis_Wheel_Rpm_t wheel;
  Chassis_Solve(&cmd, &wheel);

  for (uint8_t i = 0; i < APP_C620_MOTOR_NUM; i++) {
    g_c620_target_rpm[i] = wheel.rpm[i];
  }
}

static void C620_SpeedLoop(void) {
  const float out_max = g_c620_speed_limit_a * C620_RAW_PER_AMP;
  const float integral_max = out_max * g_c620_speed_integral_ratio;

  float raw_out[APP_C620_MOTOR_NUM] = {0};
  float wheel_rpm[APP_C620_MOTOR_NUM] = {0};

  for (uint8_t i = 0; i < APP_C620_MOTOR_NUM; i++) {
    C620_Instance *motor = App_Get_C620(i);
    if (motor == NULL) {
      continue;
    }

    speed_pid[i].kp = g_c620_speed_kp;
    speed_pid[i].ki = g_c620_speed_ki;
    speed_pid[i].kd = g_c620_speed_kd;
    speed_pid[i].kf = g_c620_speed_kf;
    speed_pid[i].kc = g_c620_speed_kc[i];
    speed_pid[i].out_max = out_max;
    speed_pid[i].integral_max = integral_max;

    s_slope[i].inc = g_c620_ramp_inc;
    s_slope[i].dec = g_c620_ramp_dec;

    if (!C620_IsOnline(motor) || C620_HasFault(motor)) {
      Pid_Reset(&speed_pid[i]);
      Slope_Reset(&s_slope[i], 0.0f);
      raw_out[i] = 0.0f;
      wheel_rpm[i] = 0.0f;
      g_c620_pid_err[i] = 0.0f;
      g_c620_pid_out[i] = 0.0f;
      g_c620_pid_integral[i] = 0.0f;
      g_c620_target_ramped[i] = 0.0f;
      g_c620_blocked[i] = 0;
      s_block_retry_ms[i] = 0;
      continue;
    }

    const float ramped = Slope_Update(&s_slope[i], g_c620_target_rpm[i],
                                      motor->measure.speed_rpm_out);
    const float out = Pid_Control(&speed_pid[i], ramped,
                                  motor->measure.speed_rpm_out, C620_CTRL_DT);

    raw_out[i] = out;
    wheel_rpm[i] = motor->measure.speed_rpm_out;

    g_c620_pid_err[i] = speed_pid[i].err;
    g_c620_pid_integral[i] = speed_pid[i].integral;
    g_c620_target_ramped[i] = ramped;
    g_c620_blocked[i] = speed_pid[i].blocked;

    if (speed_pid[i].blocked) {
      s_block_retry_ms[i] += (uint16_t)(C620_CTRL_DT * 1000.0f);
      if (s_block_retry_ms[i] >= C620_BLOCK_RETRY_MS) {
        Pid_Reset(&speed_pid[i]);
        s_block_retry_ms[i] = 0;
      }
    } else {
      s_block_retry_ms[i] = 0;
    }
  }

  /* 统一等比缩放四轮输出，保证限功率时不破坏四轮比例 */
  const Power_Limit_s power = {
      .K0 = g_power_k0,
      .K1 = g_power_k1,
      .K2 = g_power_k2,
      .p_static = g_power_static_w,
      .p_limit = g_power_limit_w,
  };
  g_power_scale =
      Power_Limit_Apply(&power, raw_out, wheel_rpm, &g_power_pred_w);

  for (uint8_t i = 0; i < APP_C620_MOTOR_NUM; i++) {
    C620_Instance *motor = App_Get_C620(i);
    if (motor != NULL) {
      C620_SetCurrent(motor, (int16_t)raw_out[i]);
      g_c620_pid_out[i] = raw_out[i];
    }
  }
}

static void C620_Publish(void) {
  Bus_Motor_State state = {.all_online = true};
  Chassis_Wheel_Rpm_t real_wheel = {0};
  for (uint8_t i = 0; i < APP_C620_MOTOR_NUM; i++) {
    const C620_Instance *motor = App_Get_C620(i);
    if (motor == NULL) {
      state.all_online = false;
      continue;
    }

    real_wheel.rpm[i] =
    motor->measure.speed_rpm_out; /* 收集第 i 个轮子的实测转速 */

    g_c620_angle_deg[i] = motor->measure.angle_deg;
    g_c620_speed_rpm[i] = motor->measure.speed_rpm_out;
    g_c620_current_a[i] = motor->measure.current_a;
    g_c620_online[i] = C620_IsOnline(motor) ? 1 : 0;
    g_c620_error_code[i] = motor->measure.error_code;

    if (!g_c620_online[i] || C620_HasFault(motor)) {
      state.all_online = false;
    }
  }
  Chassis_Velocity_t real_vel = {0};
  Chassis_Forward(&real_wheel, &real_vel);
  state.vx_real_mm_s = real_vel.vx_mm_s;
  state.vy_real_mm_s = real_vel.vy_mm_s;
  state.wz_real_rad_s = real_vel.wz_rad_s;

  BUS_Publish(g_robot_bus.motor_state, &state);

  const Power_Meter_Instance *pm = App_Get_Power_Meter();
  if (pm != NULL) {
    const Bus_Power_Meter_State pm_state = {
        .voltage = pm->measure.voltage,
        .current = pm->measure.current,
        .power = pm->measure.power,
        .energy = pm->measure.energy,
        .status = pm->measure.status,
        .data_valid = POWER_DataValid(pm),
        .online = POWER_IsOnline(pm),
    };
    BUS_Publish(g_robot_bus.power_meter_state, &pm_state);
}
}

void C620_Task(void *argument) {
  (void)argument;

  for (uint8_t i = 0; i < APP_C620_MOTOR_NUM; i++) {
    const float out_max = g_c620_speed_limit_a * C620_RAW_PER_AMP;
    Pid_Init(&speed_pid[i], g_c620_speed_kp, g_c620_speed_ki, g_c620_speed_kd,
             g_c620_speed_kf, out_max, out_max * g_c620_speed_integral_ratio);
    Slope_Init(&s_slope[i], g_c620_ramp_inc, g_c620_ramp_dec, 0.0f);
    s_block_retry_ms[i] = 0;
  }

  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    C620_UpdateTarget();
    C620_SpeedLoop();

    if (C620_SendAll(&hfdcan1) != HAL_OK) {
      g_c620_send_fail++;
    }

    C620_Publish();

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(C620_TASK_PERIOD_MS));
  }
}
