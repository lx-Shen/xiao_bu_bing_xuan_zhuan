#include "pid.h"
#include "head.h"
#include "Motor.h"
#include "pid.h"
#include <math.h>
#include <stdint.h>

#define OUT_MAX    1000.0f
#define OUT_MIN   (-1000.0f)
#define OUT_SLEW    100.0f

/* 输出死区：低于这个刻度的占空比克服不了静摩擦和换向死区，
 * 电机不转只会发热和嗡嗡抖，直接把指令钳到 0 */
#define OUT_DEAD    30.0f

#define CTRL_HZ    100
#define CTRL_PERIOD    (1000 / CTRL_HZ)  // 控制周期，单位：毫秒
#define CTRL_DT    (1.0f / (float)CTRL_HZ)

/* I 项允许独自输出的最大值，取满幅的 20%。
 * 标准做法是让积分只负责消静差，不主导输出；原来的 OUT_MAX/ki 让 I 项能顶到满幅 1000，
 * 一旦累积就会长时间饱和，是「越转越快」和「停车后仍在推」的根源 */
#define INT_OUT_MAX  800.0f
#define INT_LIMIT(ki)  (((ki) > 0.0f) ? (INT_OUT_MAX / (ki)) : OUT_MAX)

#define STALL_ERR    10.0f
#define STALL_OUT    250.0f
#define STALL_TIMES   200

#define ENCODER_PPR           11.0f   /* 编码器线数 */
#define ENCODER_QUAD          4.0f    /* 4 倍频 */
#define CHASSIS_GEAR          30.0f   /* 减速比 */
#define TOTAL_PULSES_PER_REV  (ENCODER_PPR * ENCODER_QUAD * CHASSIS_GEAR)  


Encoder_t encM1;
Encoder_t encM2;
Encoder_t encM3;
Encoder_t encM4;



PID_CH  chM1 = 
{
    .kp = 7.0f,
    .ki = 1.0f,
    .kd = 0.0f,
    .enable  = 1,
    .encoder_inst = &encM1,
    .read_enc  = Read_Encoder_Extended,
    .set_speed  = MOTOR_M1_SetSpeed,
};

PID_CH  chM2 = 
{
    .kp = 7.0f,
    .ki = 1.0f,
    .kd = 0.0f,
    .enable  = 1,
    .encoder_inst = &encM2,
    .read_enc  = Read_Encoder_Extended,
    .set_speed  = MOTOR_M2_SetSpeed,
};

PID_CH  chM3 = 
{
    .kp = 7.0f,
    .ki = 1.0f,
    .kd = 0.0f,
    .enable  = 1,
    .encoder_inst = &encM3,
    .read_enc  = Read_Encoder_Extended,
    .set_speed  = MOTOR_M3_SetSpeed,
};

PID_CH  chM4 = 
{
    .kp = 7.0f,
    .ki = 1.0f,
    .kd = 0.0f,
    .enable  = 1,
    .encoder_inst = &encM4,
    .read_enc  = Read_Encoder_Extended,
    .set_speed  = MOTOR_M4_SetSpeed,
};

float ReadSpeed(PID_CH *c)
{
    int32_t total = c->read_enc(c->encoder_inst);

    int32_t delta = total - c->last_total;
    c->last_total = total;

    /* 16 位硬件计数器回绕修正：一圈是 65536，不是 32000 */
    if (delta > 32000)
    {
        delta -= 65536;
    }
    else if (delta < -32000)
    {
        delta += 65536;
    }

    c->win[c->win_idx] = (int16_t)delta;
    c->win_idx = (uint8_t)((c->win_idx + 1) % PID_SPD_WIN);

    /* 直接对窗口数组求和。
     * 原来用 win_sum 增量累加，实测会与 win[] 不同步（M1 上窗口 88+88+88 而 win_sum 只有 131），
     * 导致 actual 只算出真实转速的一半，闭环就会把电机的实际转速推到目标的 2 倍 */
    int32_t sum = 0;
    for (uint8_t i = 0; i < PID_SPD_WIN; i++)
    {
        sum += c->win[i];
    }
    c->win_sum = sum;

    return ((float)sum / (float)TOTAL_PULSES_PER_REV) / (CTRL_DT * (float)PID_SPD_WIN) * 60.0f;
}

void PID_Init(PID_CH *c)
{
    c->target = 0.0f;
    c->actual = 0.0f;
    c->out = 0.0f;
    c->err0 = 0.0f;
    c->err1 = 0.0f;
    c->integ = 0.0f;
    c->enable = 1;
    c->stalled = 0;
    c->stall_cnt = 0;

    c->last_total = c->read_enc(c->encoder_inst);


    for (uint8_t i = 0; i < PID_SPD_WIN; i++)
    {
        c->win[i] = 0;
    }
    c->win_idx = 0;
    c->win_sum = 0;

    c->last_tick = HAL_GetTick();
}

void PID_SetTarget(PID_CH *c, float rpm)
{
    float old = c->target;

    if (rpm >  1000.0f) rpm =  1000.0f;
    if (rpm < -1000.0f) rpm = -1000.0f;

    /* 降速时积分按目标比例收缩。
       不做这一步，ki=1 每秒只能退 err×1，小幅度降速要 3~4 秒才跟得上，
       这段迟滞就是"降速降不下来"的直接原因 */
    if (fabsf(rpm) < fabsf(old) && fabsf(old) > 1.0f)
    {
        c->integ *= rpm / old;
    }

    c->target = rpm;
}


void PID_Enable(PID_CH *c, uint8_t en)
{
    c->enable = en ? 1 : 0;

    if (!c->enable)
    {
        c->out = 0.0f;
        c->err0 = 0.0f;
        c->err1 = 0.0f;
        c->integ = 0.0f;
        c->stalled= 0;
        c->stall_cnt = 0;
        c->set_speed(0);
    }
    else
    {
        /* 重新使能时清掉堵转故障与残留积分。
         * 否则 stalled 一旦置位就永久锁死：PID_Update 一进来就 set_speed(0) 返回，
         * 表现为「设多大速度都不转」，只能断电重启 */
        c->stalled = 0;
        c->stall_cnt = 0;
        c->out = 0.0f;
        c->integ = 0.0f;
        c->err0 = 0.0f;
        c->err1 = 0.0f;
        c->last_total = c->read_enc(c->encoder_inst);
        c->last_tick = HAL_GetTick();
    }
}

void PID_Update(PID_CH *c)
{
    float P, I, D, out;
    int16_t cmd;
    uint32_t now = HAL_GetTick();

    if((uint32_t)(now - c ->last_tick) < CTRL_PERIOD)
    {
        return;
    }
    c->last_tick += CTRL_PERIOD;

    if ((uint32_t)(now - c->last_tick) > (CTRL_PERIOD * 5))
    {
        c->last_tick = now;
    }

    c->actual = ReadSpeed(c);

    if(c->enable && !c->stalled)
    {
        float err_abs = (c->target > c->actual) ? (c->target - c->actual)
                                                : (c->actual - c->target);
        float out_abs = (c->out > 0.0f) ? c->out : -c->out;
        /* 误差很大 + 输出功率已经顶到阈值，满足堵转判定条件 */
        if (err_abs > STALL_ERR && out_abs >= STALL_OUT)
        {
            /* 堵转计数+1，连续多次满足才判定堵转，防止误触发 */
            if (++c->stall_cnt >= STALL_TIMES)
            {
                c->stalled = 1;          // 打上堵转故障标记
               // c->enable  = 0;          // 关闭PID通道
                c->out     = 0.0f;       // PID输出清零
                c->integ   = 0.0f;       // 积分项清零，防止积分饱和
                c->set_speed(0);         // 电机停机，避免持续大电流发热
                return;                  // 直接退出本函数，不再执行后面PID计算
            }
        }
        else
        {
            c->stall_cnt = 0;         // 不满足堵转条件，连续计数清零
        }
    }

    /* ===================== 3. 故障拦截：通道关闭 / 已经堵转，直接停机退出 ===================== */
    /* PID关闭或者已经堵转故障，直接输出0，不跑PID运算 */
if (!c->enable || c->stalled)
{
    c->set_speed(0);

    /* 堵转后冷却 2 秒自动重试，stall_cnt 在这里兼作冷却计时 */
    if (c->stalled && ++c->stall_cnt >= 200)
    {
        c->stalled    = 0;
        c->stall_cnt  = 0;
        c->integ      = 0.0f;
        c->out        = 0.0f;
        c->err0       = 0.0f;
        c->err1       = 0.0f;
        /* 冷却这 2 秒轮子可能被手转过，重算基准，否则重启瞬间会算出假速度 */
        c->last_total = c->read_enc(c->encoder_inst);
    }
    return;
}

    /* ===================== 4. 计算误差：目标转速和实际转速的差值 ===================== */
    /* 把上一轮的误差保存到err1，给微分项D使用 */
    c->err1 = c->err0;
    /* 计算本次误差：目标转速 - 实际转速 */
    c->err0 = c->target - c->actual;

    /* ===================== 5. 计算比例P、微分D项（标准位置式） ===================== */
    /* 比例项：误差越大，输出越大，快速响应偏差 */
    P = c->kp * c->err0;
    /* 微分项：标准形式要对误差差商除以采样周期 T，
     * 否则 kd 的数值含义会随控制周期变化。kd=0 时该项无效 */
    D = c->kd * (c->err0 - c->err1) / CTRL_DT;

    /* ===================== 6. 积分I项，带积分防饱和保护 ===================== */
    /* 只有输出没有顶到最大限幅的时候，才累加积分，防止积分饱和。
     * 标准位置式：累加的是 e*T（单位 rpm·秒），不是「每调用一次加一次 e」 */
    if (c->out < OUT_MAX && c->out > OUT_MIN)
    {
        float lim = INT_LIMIT(c->ki);
        c->integ += c->err0 * CTRL_DT;
        if (c->integ >  lim) c->integ =  lim; // 积分上限限制
        if (c->integ < -lim) c->integ = -lim; // 积分下限限制
    }
    /* 积分项输出，用来消除稳态静差 */
    I = c->ki * c->integ;

    /* ===================== 7. P+I+D合并输出，总幅度限幅 ===================== */
    /* 三项相加得到PID原始输出 */
    out = P + I + D;
    /* 输出上限限幅 */
    if (out > OUT_MAX) out = OUT_MAX;
    /* 输出下限限幅 */
    if (out < OUT_MIN) out = OUT_MIN;

    /* ===================== 8. 斜率限幅：限制单次输出变化量，抑制冲击、打滑 ===================== */
    /* 限制输出正向最大变化步长 */
    if (out - c->out >  OUT_SLEW) out = c->out + OUT_SLEW;
    /* 限制输出负向最大变化步长 */
    if (out - c->out < -OUT_SLEW) out = c->out - OUT_SLEW;

    /* 保存本次输出，给下一轮斜率限幅使用 */
    c->out = out;

    /* ===================== 9. 下发速度指令给电机驱动 ===================== */
    /* 四舍五入转为整数，调用电机函数指针设置PWM输出 */
    cmd = (int16_t)((out >= 0.0f) ? (out + 0.5f) : (out - 0.5f));

    /* 输出死区：这么小的占空比克服不了静摩擦和换向死区，
     * 电机只会嗡嗡抖、一卡一卡，直接给 0 更干净 */
    if (cmd > -(int16_t)OUT_DEAD && cmd < (int16_t)OUT_DEAD)
    {
        cmd = 0;
    }

    c->set_speed(cmd);
}

/**
 * @brief  设置一路PID的参数，同时清零积分
 * @param  c: 对应PID通道指针
 * @param  kp,ki,kd: PID参数
 */
void PID_SetParam(PID_CH *c, float kp, float ki, float kd)
{
    c->kp = kp;
    c->ki = ki;
    c->kd = kd;
    c->integ = 0.0f;
}

