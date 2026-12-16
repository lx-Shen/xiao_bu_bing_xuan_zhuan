#include "chassis.h"
#include "head.h"
#include "pid.h"
#include "Motor.h"
#include "mecanum.h"
#include "tim.h"
#include "gpio.h"
#include "gyro.h"
#include <math.h>


static void Chassis_DistanceUpdate(void);

static void Chassis_SpinDriveUpdate(void);

static float Chassis_ClampRpm(float rpm)
{
    if (rpm > CHASSIS_RPM_MAX)
    {
        return CHASSIS_RPM_MAX;
    }
    if (rpm < -CHASSIS_RPM_MAX)
    {
        return -CHASSIS_RPM_MAX;
    }
    return rpm;
}


/* ---------------- 边走直线边自旋 ---------------- */
static uint8_t  sd_on    = 0;
static float    sd_v_tgt = 0, sd_s_tgt = 0;   /* 目标：前进 / 自旋，单位轮速 rpm */
static float    sd_v_now = 0, sd_s_now = 0;   /* 斜坡后 */
static float    sd_th    = 0;                 /* 世界系航向，弧度 */
static float    sd_w_filt = 0;                /* 低通滤波后的自旋角速度，°/s（用于相位超前补偿） */
static uint32_t sd_tick  = 0;
static float    sd_yaw0  = 0;        /* 起跑瞬间的陀螺仪累计角，度 */
static uint8_t  sd_need_yaw0 = 0;

static uint8_t  sd_dist_en   = 0;      /* 1 = 本次任务带距离目标；默认 0，旧行为不变 */
static uint8_t  sd_dist_done = 0;      /* 1 = 已到位停车 */
static float    sd_dist_lim  = 0.0f;   /* 目标距离，米，恒正 */
static float    sd_travel    = 0.0f;   /* 已走世界系里程，米，带符号 */
volatile float  g_spin_travel = 0.0f;  /* Watch：已走直线里程 */

static uint8_t  sd_rt_en     = 0;      /* 1 = 往返模式：第一段到位后自动折返 */
static uint8_t  sd_rt_back   = 0;      /* 1 = 已在回程段 */
static uint8_t  sd_wait_arm  = 0;      /* 1 = 到终点后等待触发，不自动折返 */
static uint8_t  sd_wait      = 0;      /* 1 = 已到终点，正在等待 */
static uint8_t  sd_wait_spin = 0;      /* 1 = 等待时原地自转；0 = 完全停车 */

volatile float  g_spin_deg = 0;               /* Watch：当前航向 */
volatile float  g_spin_w   = 0;               /* Watch：实测自旋 °/s */

#define SPIN_THETA_K       1.84f   /* 实测标定：S=50 时四轮差稳定 50rpm，10 圈 39.14s→92.0°/s，K=92/50=1.84 */
#define SPIN_RAMP          0.15f   /* 每 10ms 逼近 15%，约 0.2s 起转 */
#define SPIN_GYRO_SIGN     (+1.0f) /* 逆时针转为正时 +1，反了改 -1 */
#define SPIN_PHASE_LEAD_S  0.08f   /* 相位超前补偿时间(s)：抵消电机惯性与测速延迟导致的偏左/偏右 */
#define SPIN_W_FILT_ALPHA  0.20f   /* 角速度低通系数，滤掉 10ms 整数毫秒计时的跳变 */



void Chassis_Init(void)
{
    /* 1. 编码器：必须先于 PID_Init，PID_Init 会立刻读一次编码器做基准 */
    Encoder_Init(&encM1, &htim2);
    Encoder_SetDir(&encM1, -1);
    Encoder_Init(&encM2, &htim3);
    Encoder_SetDir(&encM2, -1);
    Encoder_Init(&encM3, &htim4);
    Encoder_Init(&encM4, &htim5);

    /* 2. 四路 PID 清零 */
    PID_Init(&chM1);
    PID_Init(&chM2);
    PID_Init(&chM3);
    PID_Init(&chM4);

    /* 3. 电机驱动：方向脚拉低 + PWM 通道启动（此时占空比为 0） */
    MOTOR_M1_Init();
    MOTOR_M2_Init();
    MOTOR_M3_Init();
    MOTOR_M4_Init();

    /* 4. 目标先给 0，上电不动作 */
    Chassis_Stop();
    Gyro_Init();
}

void Chassis_Update(void)
{
    Gyro_Poll();  /* 解析陀螺仪数据，更新 g_spin_deg / g_spin_w */

    /* 调试量：不管跑不跑都更新，上电手转车就能在 Watch 里看到 */
    g_spin_deg = (Gyro_YawTotal() - sd_yaw0) * SPIN_GYRO_SIGN;
    g_spin_w   = Gyro_Rate();

    PID_Update(&chM1);
    PID_Update(&chM2);
    PID_Update(&chM3);
    PID_Update(&chM4);

    Chassis_SpinDriveUpdate();

    Chassis_DistanceUpdate();
}


/* ---------------- 定距行驶 ---------------- */
// 轮子直径，单位：米
#define WHEEL_DIA_M      0.09779f
// 轮子转一圈，编码器产生多少个脉冲（一圈脉冲数）
#define PULSE_PER_REV    1320.0f
// 每走1米需要多少编码器脉冲： 一圈脉冲 ÷ 轮子周长(πD)
#define PULSE_PER_METER  (PULSE_PER_REV / (3.14159265f * WHEEL_DIA_M))  /* 2644 脉冲/米 */
#define RPM_TO_MPS           (3.14159265f * WHEEL_DIA_M / 60.0f)  /* 轮 rpm → m/s，0.00983 */
#define SPIN_DIST_SLOW_ZONE  0.20f    /* 最后 20cm 开始线性降速 */
#define SPIN_DIST_MIN_RPM    10.0f    /* 降速下限，防掉进电机死区 */
// 剩余距离小于这个值（0.15米），就进入减速区，线性降速
#define DIST_SLOW_ZONE   0.03f
// 减速最低转速，低于这个转速电机容易卡死、进入死区不走，所以限制下限
#define DIST_MIN_RPM     70.0f






static int32_t dist_start   = 0;   // 启动定距时，记录的编码器初始平均值
static float   dist_target  = 0.0f; // 本次要走的目标距离，单位米（正数前进，负数后退）
static float   dist_rpm     = 0.0f; // 本次定距的基准目标转速（绝对值）
static uint8_t dist_running = 0;    // 定距任务标志：1=正在跑定距，0=定距结束/空闲

/* 只读字段求和。注意：不能在这里调 Read_Encoder_Extended，
   否则 PID 里 ReadSpeed 拿到的增量会变成 0，actual 归零、输出暴冲 */
// 取4个轮子编码器计数值的平均值，用来估算底盘整体位移
static int32_t Chassis_EncoderAvg(void)
{
    // M1+M2+M3+M4四个编码器数值相加，除以4取平均
    return (encM1.encoder_count + encM2.encoder_count +
            encM3.encoder_count + encM4.encoder_count) / 4;
}

/**
 * @brief  启动定距行驶任务
 * @param  meters：目标距离，单位m，正数向前、负数向后
 * @param  rpm：期望的行驶转速（正值）
 * @retval 无
 */
void Chassis_MoveDistance(float meters, float rpm)
{
    // 记录当前编码器平均值，作为本次行程起点
    dist_start   = Chassis_EncoderAvg();
    // 保存目标距离
    dist_target  = meters;
    // 保存转速的绝对值，后面统一用方向符号控制正反走
    dist_rpm     = (rpm > 0.0f) ? rpm : -rpm;

    sd_on = 0; sd_v_now = 0; sd_s_now = 0;
    sd_dist_en = 0;   /* 纯定距与边走边转定距互斥 */
    sd_rt_en = 0; sd_rt_back = 0;
    sd_wait_arm = 0; sd_wait = 0; sd_wait_spin = 0;

    // 标记定距任务开始运行
    dist_running = 1;

    // 调用底盘前进函数：距离>=0 向前，距离<0向后
    Chassis_Forward((meters >= 0.0f) ? dist_rpm : -dist_rpm);
}

/**
 * @brief  查询定距任务是否走完
 * @retval 1=走完停止，0=还在走
 */
uint8_t Chassis_MoveDone(void)
{
    // dist_running为0代表任务结束，返回1；否则0
    return (dist_running == 0) ? 1 : 0;
}

/**
 * @brief  获取从本次定距起点到现在已经走了多少米
 * @retval 已走距离（米，可正可负）
 */
float Chassis_GetDistance(void)
{
    // 当前编码器平均 - 起点编码器 = 脉冲差值
    int32_t d = Chassis_EncoderAvg() - dist_start;
    // 脉冲数 ÷ 每米脉冲数 = 米数
    return (float)d / PULSE_PER_METER;
}

/* 每个控制周期推进一步，必须在四个 PID_Update 之后调用 */
// 定距任务状态机更新函数，放在主循环/定时器周期里周期性执行
static void Chassis_DistanceUpdate(void)
{
    float dir, traveled, remain, cmd;

    // 如果没有开启定距任务，直接退出，什么都不做
    if (!dist_running)
    {
        return;
    }

    // dir：方向系数，目标距离>=0向前(+1)，<0向后(-1)
    dir      = (dist_target >= 0.0f) ? 1.0f : -1.0f;
    // traveled：沿目标方向，已经走了多少米（统一转为正向计算，方便算剩余）
    traveled = Chassis_GetDistance() * dir;
    // remain：还剩多少米要走（恒≥0）
    remain   = dist_target * dir - traveled;

    // 剩余距离 ≤0：到达目标，结束任务，停车
    if (remain <= 0.0f)
    {
        dist_running = 0;
        Chassis_Stop();
        return;
    }

    // 默认指令转速 = 设置的基准转速
    cmd = dist_rpm;
    // 剩余距离进入减速区（小于0.15m），线性减速
    if (remain < DIST_SLOW_ZONE)
    {
        // 比例降速：越靠近终点，转速越低
        cmd = dist_rpm * (remain / DIST_SLOW_ZONE);
        // 限制最低转速，防止转速太低电机不动
        if (cmd < DIST_MIN_RPM)
        {
            cmd = DIST_MIN_RPM;
        }
    }
    // 输出带方向的转速给底盘前进函数
    Chassis_Forward(dir * cmd);
}




void Chassis_SetMotorRpm(float rpmM1, float rpmM2, float rpmM3, float rpmM4)
{
    PID_SetTarget(&chM1, Chassis_ClampRpm(rpmM1));
    PID_SetTarget(&chM2, Chassis_ClampRpm(rpmM2));
    PID_SetTarget(&chM3, Chassis_ClampRpm(rpmM3));
    PID_SetTarget(&chM4, Chassis_ClampRpm(rpmM4));
}

void Chassis_SetWheelRpm(float rpmM1, float rpmM2, float rpmM3, float rpmM4)
{
    Chassis_SetMotorRpm(rpmM1, rpmM2, rpmM3 ,rpmM4);
}

void Chassis_Forward(float wheel_rpm)
{
    Chassis_SetWheelRpm(wheel_rpm, wheel_rpm, wheel_rpm, wheel_rpm);
}

void Chassis_Spin(float wheel_rpm)
{
    Chassis_SetSpeed(0.0f, 0.0f, wheel_rpm);   /* vy=0, vx=0，只给自转 */
}

void Chassis_Stop(void)
{
    Chassis_SetMotorRpm(0.0f, 0.0f, 0.0f, 0.0f);
}


void Chassis_SpinDrive(float v_rpm, float spin_rpm)
{
    sd_dist_en = 0; sd_dist_done = 0;   /* 普通起动不继承上一轮定距目标 */
    sd_rt_en = 0; sd_rt_back = 0;       /* 普通起动退出往返模式 */
    sd_wait_arm = 0; sd_wait = 0; sd_wait_spin = 0;

    if (!sd_on) { sd_th = 0.0f; sd_w_filt = 0.0f; sd_v_now = 0.0f; sd_s_now = 0.0f;
              sd_need_yaw0 = 1; }   /* 基准等陀螺仪有数据再记 */
    sd_v_tgt = v_rpm;
    sd_s_tgt = spin_rpm;
    sd_on    = 1;
    sd_tick  = HAL_GetTick();
}

void Chassis_SpinDriveStop(void)
{
    sd_dist_en = 0;     /* 手动停车同时取消定距任务 */
    sd_rt_en = 0; sd_rt_back = 0;
    sd_wait_arm = 0; sd_wait = 0; sd_wait_spin = 0;

    sd_v_tgt = 0.0f;
    sd_s_tgt = 0.0f;
}

/* 统一取消所有运动任务并停车：串口 STOP 或切换模式前调用 */
void Chassis_AbortAll(void)
{
    /* 纯直线定距任务 */
    dist_running = 0;
    dist_target  = 0.0f;
    dist_rpm     = 0.0f;
    dist_start   = 0;

    /* 边走边转：普通、定距、往返、等待 */
    sd_on        = 0;
    sd_dist_en   = 0;
    sd_dist_done = 0;
    sd_rt_en     = 0;
    sd_rt_back   = 0;
    sd_wait_arm  = 0;
    sd_wait      = 0;
    sd_wait_spin = 0;

    sd_v_tgt     = 0.0f;
    sd_s_tgt     = 0.0f;
    sd_v_now     = 0.0f;
    sd_s_now     = 0.0f;
    sd_w_filt    = 0.0f;
    sd_dist_lim  = 0.0f;
    sd_travel    = 0.0f;
    g_spin_travel = 0.0f;

    Chassis_Stop();
}

/**
 * @brief  边走边转并走固定距离（世界系直线）
 * @param  meters：目标距离，米；取绝对值，方向由 v_rpm 正负决定
 * @param  v_rpm：前进轮速（负值后退）
 * @param  spin_rpm：自旋轮速差；0 等价于纯直行
 * @note   meters==0 或 v_rpm==0 时退回不限距的 Chassis_SpinDrive()
 */
void Chassis_SpinDriveDistance(float meters, float v_rpm, float spin_rpm)
{
    if (meters == 0.0f || v_rpm == 0.0f)
    {
        /* 0 = 不限距，退回旧行为 */
        Chassis_SpinDrive(v_rpm, spin_rpm);
        return;
    }
    if (meters < 0.0f) meters = -meters;

    Chassis_SpinDrive(v_rpm, spin_rpm);   /* 复用起步/斜坡/航向基准 */

    sd_dist_lim   = meters;               /* 方向跟 v_rpm 符号走 */
    sd_travel     = 0.0f;
    g_spin_travel = 0.0f;
    sd_dist_done  = 0;
    sd_dist_en    = 1;
    sd_wait_arm   = 0;
    sd_wait       = 0;
    sd_wait_spin  = 0;
}

/**
 * @brief  边走边转往返：沿出发航向走 meters 米，再原路返回起点
 * @param  meters：单程距离，米；取绝对值
 * @param  v_rpm：去程前进轮速（负值则朝反方向出发，回程自动取反）
 * @param  spin_rpm：自旋轮速差；去程回程同向同值，保持连续自转
 * @note   两段共用同一航向基准 sd_yaw0，不重新记零；
 *         Chassis_SpinDriveDone() 回到起点后才返回 1；
 *         g_spin_travel 为相对起点的带符号位移，去程到 ±meters，回程回 0。
 */
void Chassis_SpinDriveRoundTrip(float meters, float v_rpm, float spin_rpm)
{
    if (meters == 0.0f || v_rpm == 0.0f)
    {
        Chassis_SpinDrive(v_rpm, spin_rpm);
        return;
    }

    Chassis_SpinDriveDistance(meters, v_rpm, spin_rpm);
    sd_rt_en   = 1;
    sd_rt_back = 0;
}

/**
 * @brief  边走边转走固定距离，到终点后等待外部触发再原路返回
 * @param  meters：去程距离，米；取绝对值
 * @param  v_rpm：去程前进轮速（负值则朝反方向出发，回程自动取反）
 * @param  spin_rpm：自旋轮速差；0 等价于纯直行
 * @param  keep_spin：1 = 等待时原地保持自转；0 = 等待时完全停车
 * @note   共用出发时的 sd_yaw0 航向基准；到终点后 sd_wait=1，
 *         主循环条件满足时调用 Chassis_SpinDriveReturn() 触发回程；
 *         回到起点后 Chassis_SpinDriveDone() 才返回 1。
 */
void Chassis_SpinDriveDistanceWait(float meters, float v_rpm,
                                   float spin_rpm, uint8_t keep_spin)
{
    if (meters == 0.0f || v_rpm == 0.0f)
    {
        Chassis_SpinDrive(v_rpm, spin_rpm);
        return;
    }

    Chassis_SpinDriveDistance(meters, v_rpm, spin_rpm);

    sd_rt_en     = 1;
    sd_rt_back   = 0;
    sd_wait_arm  = 1;                  /* 到点后不自动折返，进入等待 */
    sd_wait_spin = keep_spin ? 1 : 0;
    sd_wait      = 0;
}

uint8_t Chassis_SpinDriveWaitReady(void)
{
    return sd_wait;                   /* 1 = 已到终点，正在等待回程触发 */
}

void Chassis_SpinDriveReturn(void)
{
    if (!sd_wait) return;             /* 还没到终点，或已经触发过了 */

    sd_wait     = 0;
    sd_wait_arm = 0;
    sd_rt_back  = 1;                  /* 切到回程 */
    sd_dist_en  = 1;                  /* 恢复里程积分和剩余距离判断 */
    sd_v_tgt    = -sd_v_tgt;          /* 前进方向反转 */
    sd_v_now    = 0.0f;               /* 前进斜坡从 0 重新起步 */

    if (!sd_wait_spin)
    {
        sd_s_now = 0.0f;              /* 停车等待：自转也从 0 重新斜坡 */
    }
    /* 自转等待：sd_s_now 保持当前值，自转不断档 */

    sd_on   = 1;
    sd_tick = HAL_GetTick();

    /* 注意：这里不能调用 Chassis_SpinDrive/Chassis_SpinDriveDistance，
       否则会重新记 sd_yaw0，回程方向就偏了 */
}

uint8_t Chassis_SpinDriveDone(void)
{
    return sd_dist_done;
}

float Chassis_GetSpinTravel(void)
{
    return sd_travel;
}

static void Chassis_SpinDriveUpdate(void)
{      
    uint32_t now;
    float dt, vx, vy, vx_m, vy_m, v_wd, v_cmd, s_cmd, sd_th_cmd;

    if (!sd_on) return;                        /* 1. 没在跑，什么都不碰 */

    if (!Gyro_Ok())                            /* 2. 掉线只停自旋这条路 */
    {
        sd_tick   = HAL_GetTick();             /* 恢复后 dt 不会跨掉线时段暴增 */
        sd_w_filt = 0.0f;
        Chassis_SetSpeed(0.0f, 0.0f, 0.0f);
        return;
    }

    if (sd_need_yaw0)                          /* 3. 陀螺仪活了，第一拍记基准 */
    {
        sd_yaw0      = Gyro_YawTotal();
        g_spin_deg   = 0.0f;
        sd_need_yaw0 = 0;
    }

    now = HAL_GetTick();
    dt  = (float)(now - sd_tick) * 0.001f;
    if (dt < 0.009f) return;                   /* 10ms 节拍，不能每个 while 都算 */
    sd_tick = now;

    if (dist_running) { sd_on = 0; sd_v_now = 0.0f; sd_s_now = 0.0f; return; }

    /* 等待回程触发：仅在“自转等待”时会进入这里（停车等待时 sd_on=0） */
    if (sd_wait)
    {
        sd_s_now += (sd_s_tgt - sd_s_now) * SPIN_RAMP;
        Chassis_SetSpeed(0.0f, 0.0f, sd_s_now / WHEEL_R);
        return;
    }

    /* 斜坡：直接阶跃会让四轮同时侧滑，车先"搓"一下 */
    sd_v_now += (sd_v_tgt - sd_v_now) * SPIN_RAMP;
    sd_s_now += (sd_s_tgt - sd_s_now) * SPIN_RAMP;

    sd_th = g_spin_deg * 0.0174533f;           /* 航向已在 Chassis_Update 里算好 */
    sd_w_filt += (g_spin_w * SPIN_GYRO_SIGN - sd_w_filt) * SPIN_W_FILT_ALPHA;

    /* 用编码器实测轮速估计世界系前进速度，用于里程积分 */
    vx_m = ( chM1.actual + chM2.actual + chM3.actual + chM4.actual) * 0.25f;
    vy_m = (-chM1.actual + chM2.actual - chM3.actual + chM4.actual) * 0.25f;
    v_wd = (vx_m * cosf(sd_th) - vy_m * sinf(sd_th) * CHASSIS_VY_SIGN) * RPM_TO_MPS;

    v_cmd = sd_v_now;      /* 默认：完全等于现在的输出 */
    s_cmd = sd_s_now;

    if (sd_dist_en)
    {
        float dir    = (sd_v_tgt >= 0.0f) ? 1.0f : -1.0f;
        float remain;

        sd_travel += v_wd * dt;
        g_spin_travel = sd_travel;

        if (sd_rt_en && sd_rt_back)
            remain = -sd_travel * dir;             /* 回程：到起点的剩余距离 */
        else
            remain = sd_dist_lim - sd_travel * dir; /* 去程/单程：到终点的剩余距离 */

        if (remain <= 0.0f)
        {
            if (sd_rt_en && !sd_rt_back)
            {
                if (sd_wait_arm)
                {
                    /* 到点等待：冻结里程，等 Chassis_SpinDriveReturn() 触发回程 */
                    sd_wait    = 1;
                    sd_dist_en = 0;
                    sd_v_now   = 0.0f;

                    if (sd_wait_spin)
                    {
                        /* sd_on 保持 1，下个周期在 sd_wait 分支继续原地自转 */
                    }
                    else
                    {
                        sd_s_now = 0.0f;
                        sd_on    = 0;
                        Chassis_Stop();
                    }
                    return;
                }

                /* 去程到位：掉头回程，保留 sd_yaw0 航向基准，sd_travel 连续积分 */
                sd_rt_back = 1;
                sd_v_tgt   = -sd_v_tgt;            /* 平移反向，自旋目标不变 */
                sd_v_now   = 0.0f;                 /* 从 0 重新斜坡，避免掉头猛冲 */
                sd_s_now   = 0.0f;
                return;
            }

            /* 单程到位，或往返已回到起点：两路一起停 */
            sd_dist_en = 0; sd_dist_done = 1; sd_on = 0;
            sd_rt_en = 0; sd_rt_back = 0;
            sd_wait_arm = 0; sd_wait = 0; sd_wait_spin = 0;
            sd_v_now = 0.0f; sd_s_now = 0.0f;
            Chassis_Stop();
            return;
        }
        if (remain < SPIN_DIST_SLOW_ZONE)          /* 收尾线性降速，保持 v/spin 比例 */
        {
            float f = remain / SPIN_DIST_SLOW_ZONE;

            /* 前进分量不低于下限，防 PID 输出进死区后卡在终点前 */
            if (fabsf(sd_v_now) * f < SPIN_DIST_MIN_RPM && fabsf(sd_v_now) > 0.001f)
            {
                f = SPIN_DIST_MIN_RPM / fabsf(sd_v_now);
            }
            if (f > 1.0f) f = 1.0f;

            v_cmd = sd_v_now * f;
            s_cmd = sd_s_now * f;
        }
    }

    /* 世界系速度 -> 车体系（下发指令使用相位超前航向，抵消系统滞后引起的偏左/偏右） */
    sd_th_cmd = (g_spin_deg + sd_w_filt * SPIN_PHASE_LEAD_S) * 0.0174533f;
    vx =  v_cmd * cosf(sd_th_cmd);
    vy = -v_cmd * sinf(sd_th_cmd) * CHASSIS_VY_SIGN;
    Chassis_SetSpeed(vx, vy, s_cmd / WHEEL_R);
}




void Chassis_SetSpeed(float vx, float vy, float w)
{
    float tar1, tar2, tar3, tar4;
    float mx, k;  

    /* 麦轮逆解：底盘速度 -> 四个轮子目标转速 */
    Mecanum_Inv(vx, vy, w, &tar1, &tar2, &tar3, &tar4);

    /* 斜行时单轮转速是 |vx|+|vy| 的叠加，可能超出 CHASSIS_RPM_MAX。
     * 这里按四轮最大值统一等比缩放，而不是逐轮硬钳位——
     * 逐轮钳位只压住超限的那个轮子，其他轮照原样跑，车会走歪 */
    mx = (tar1 > 0.0f) ? tar1 : -tar1;
    if ((tar2 > 0.0f ? tar2 : -tar2) > mx) mx = (tar2 > 0.0f ? tar2 : -tar2);
    if ((tar3 > 0.0f ? tar3 : -tar3) > mx) mx = (tar3 > 0.0f ? tar3 : -tar3);
    if ((tar4 > 0.0f ? tar4 : -tar4) > mx) mx = (tar4 > 0.0f ? tar4 : -tar4);

    if (mx > CHASSIS_RPM_MAX)
    {
        k = CHASSIS_RPM_MAX / mx;
        tar1 *= k;
        tar2 *= k;
        tar3 *= k;
        tar4 *= k;
    }

    /* 送进底盘：仍然走限幅函数，作为最后一道保险 */
    Chassis_SetMotorRpm(tar1, tar2, tar3, tar4);
}
