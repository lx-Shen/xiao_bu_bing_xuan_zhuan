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
static uint32_t sd_tick  = 0;
static float    sd_yaw0  = 0;        /* 起跑瞬间的陀螺仪累计角，度 */
static uint8_t  sd_need_yaw0 = 0;

/* 限距（可选）：sd_dist_en = 0 时行为与原来完全一致，不限距离 */
static uint8_t  sd_dist_en  = 0;      /* 1 = 本次任务带距离目标 */
static uint8_t  sd_done     = 0;      /* 1 = 限距任务已到位 */
static float    sd_dist_lim = 0.0f;   /* 目标里程，恒为正，米 */
static float    sd_travel   = 0.0f;   /* 已走直线里程，米，带符号 */

volatile float  g_spin_deg = 0;               /* Watch：当前航向 */
volatile float  g_spin_w   = 0;               /* Watch：实测自旋 °/s */
volatile float  g_spin_travel = 0;            /* Watch：已走直线里程，米 */

#define SPIN_THETA_K   1.84f   /* 实测标定：S=50 时四轮差稳定 50rpm，10 圈 39.14s→92.0°/s，K=92/50=1.84 */
#define SPIN_RAMP      0.15f    /* 每 10ms 逼近 15%，约 0.2s 起转 */
#define SPIN_GYRO_SIGN   (+1.0f)   /* 逆时针转为正时 +1，反了改 -1 */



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
#define WHEEL_DIA_M      0.1878f
// 轮子转一圈，编码器产生多少个脉冲（一圈脉冲数）
#define PULSE_PER_REV    1320.0f
// 每走1米需要多少编码器脉冲： 一圈脉冲 ÷ 轮子周长(πD)
#define PULSE_PER_METER  (PULSE_PER_REV / (3.14159265f * WHEEL_DIA_M))  /* 2237.6 脉冲/米 */
// 剩余距离小于这个值（0.03米），就进入减速区，线性降速
#define DIST_SLOW_ZONE   0.03f
// 减速最低转速，低于这个转速电机容易卡死、进入死区不走，所以限制下限
#define DIST_MIN_RPM     70.0f

/* ---- 边走边转限距用（与上面定距参数分开，因为自旋时车速更高、需要更长减速区） ---- */
// 轮速 rpm → 车速 m/s。PID 里的 actual/target 都是「轮转速」，
// 已经除过 30 减速比，所以这里只需要 ÷60 换成每秒、再乘周长
#define RPM_TO_MPS       (3.14159265f * WHEEL_DIA_M / 60.0f)   /* 1 rpm ≈ 0.00983 m/s */
// 最后 0.2 米开始线性减速（按 100rpm ≈ 0.98m/s 估，约 0.2 秒滑完）
#define SD_DIST_SLOW_ZONE  0.20f
// 减速时的最低轮速，太低电机会卡在死区不走
#define SD_DIST_MIN_RPM    30.0f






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

    sd_on = 0; sd_v_now = 0; 
    sd_s_now = 0;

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
    if (!sd_on) { sd_th = 0.0f; sd_v_now = 0.0f; sd_s_now = 0.0f;
              sd_need_yaw0 = 1;          /* 基准等陀螺仪有数据再记 */
              sd_travel = 0.0f; sd_done = 0; g_spin_travel = 0.0f; }
    sd_v_tgt = v_rpm;
    sd_s_tgt = spin_rpm;
    sd_on    = 1;
    sd_tick  = HAL_GetTick();

    /* 每次下命令都默认「不限距离」，免得上一次的限距被下一次普通指令继承 */
    sd_dist_en = 0;
}

/**
 * @brief  边走直线边自旋，并且只走 meters 米就停
 * @param  meters：目标里程，米，正数前进、负数后退
 * @param  v_rpm ：直线方向的轮速（绝对值），太小会卡在死区，内部抬到下限
 * @param  spin_rpm：自旋轮速，正负决定转向，与 meters 的符号无关
 * @note   直线方向按世界系锁定：靠陀螺仪航向做旋转补偿，
 *         所以边转边走，车在地面上依然沿同一条直线走。
 */
void Chassis_SpinDriveDistance(float meters, float v_rpm, float spin_rpm)
{
    float v   = (v_rpm >= 0.0f) ? v_rpm : -v_rpm;
    float dir = (meters >= 0.0f) ? 1.0f : -1.0f;

    /* 速度太小会卡在电机死区，永远走不到终点，这里抬到下限 */
    if (v < SD_DIST_MIN_RPM) v = SD_DIST_MIN_RPM;

    Chassis_SpinDrive(dir * v, spin_rpm);   /* 内部会把 sd_dist_en 清 0 */

    sd_dist_lim = (meters >= 0.0f) ? meters : -meters;
    sd_dist_en  = 1;
    sd_done     = 0;
    sd_travel   = 0.0f;
    g_spin_travel = 0.0f;
}

/**
 * @brief  查询限距任务是否走完
 * @retval 1 = 已到位并停车，0 = 还在走 / 没在跑
 */
uint8_t Chassis_SpinDriveDone(void)
{
    return sd_done;
}

/**
 * @brief  查本次任务已走的直线里程
 * @retval 米，带符号（后退为负）
 */
float Chassis_GetTravel(void)
{
    return sd_travel;
}

void Chassis_SpinDriveStop(void)
{
    sd_v_tgt   = 0.0f;
    sd_s_tgt   = 0.0f;
    sd_dist_en = 0;      /* 手动停车同时取消限距任务 */
}

static void Chassis_SpinDriveUpdate(void)
{      
    uint32_t now;
    float dt, vx, vy, v_cmd, s_cmd;

    if (!sd_on) return;                        /* 1. 没在跑，什么都不碰 */

    if (!Gyro_Ok())                            /* 2. 掉线只停自旋这条路 */
    {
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

    /* 斜坡：直接阶跃会让四轮同时侧滑，车先"搓"一下 */
    sd_v_now += (sd_v_tgt - sd_v_now) * SPIN_RAMP;
    sd_s_now += (sd_s_tgt - sd_s_now) * SPIN_RAMP;

    sd_th = g_spin_deg * 0.0174533f;           /* 航向已在 Chassis_Update 里算好 */

    v_cmd = sd_v_now;
    s_cmd = sd_s_now;

    /* ---- 限距：累加已走里程，并在终点前减速 ---- */
    if (sd_dist_en)
    {
        /* 用实测轮速反算车速，而不是直接拿「四轮平均」当里程。
         * 原因：自旋时四轮平均 = v·cosθ，转满一圈积分会变成 0，
         * 而实际直线位移是 v·t。所以要先麦轮正解出车体系 vx/vy，
         * 再按当前航向把车体系速度投影到「世界系前进方向」上。 */
        float a1 = chM1.actual, a2 = chM2.actual;
        float a3 = chM3.actual, a4 = chM4.actual;
        float vx_m = ( a1 + a2 + a3 + a4) * 0.25f;
        float vy_m = (-a1 + a2 + a3 - a4) * 0.25f;
        float v_wd = vx_m * cosf(sd_th) - vy_m * sinf(sd_th) / CHASSIS_VY_SIGN;
        float dir  = (sd_v_tgt >= 0.0f) ? 1.0f : -1.0f;
        float remain;

        sd_travel += v_wd * RPM_TO_MPS * dt;
        g_spin_travel = sd_travel;

        remain = sd_dist_lim - sd_travel * dir;
        if (remain <= 0.0f)                    /* 到位：前进和自旋一起停 */
        {
            sd_on     = 0;
            sd_v_tgt  = 0.0f;
            sd_s_tgt  = 0.0f;
            sd_v_now  = 0.0f;
            sd_s_now  = 0.0f;
            sd_dist_en = 0;
            sd_done   = 1;
            Chassis_Stop();
            return;
        }

        if (remain < SD_DIST_SLOW_ZONE)
        {
            /* 前进和自旋按同一比例降下来，保持比例不变，
             * 否则最后一段会变成「原地打转」而不是沿直线收尾 */
            float f = remain / SD_DIST_SLOW_ZONE;
            v_cmd = sd_v_now * f;
            s_cmd = sd_s_now * f;

            /* 前进速度别掉进电机死区，否则永远差最后几厘米 */
            if ((v_cmd >= 0.0f ? v_cmd : -v_cmd) < SD_DIST_MIN_RPM)
            {
                v_cmd = (sd_v_tgt >= 0.0f) ? SD_DIST_MIN_RPM : -SD_DIST_MIN_RPM;
            }
        }
    }

    /* 世界系速度 -> 车体系 */
    vx =  v_cmd * cosf(sd_th);
    vy = -v_cmd * sinf(sd_th) * CHASSIS_VY_SIGN;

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
