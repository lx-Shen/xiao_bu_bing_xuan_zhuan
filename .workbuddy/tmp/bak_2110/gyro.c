#include "gyro.h"
#include <string.h>
//zhishi12.9(无关注释)
/* ======================== 可改参数 ======================== */
#define GYRO_BAUD 115200U      /* 波特率，必须和陀螺仪模块配置一致 */
#define GYRO_LEN 21U           /* 一帧总字节长度：CH340 抓包实测 21 字节 */
#define GYRO_H0 0x5AU          /* 帧头第一个字节 */
#define GYRO_H1 0xA5U          /* 帧头第二个字节 */
#define RING_SIZE 64U          /* 环形缓冲区大小，存多帧；满了丢弃新字节 */

/* ======================== 串口资源映射 ========================
 * 具体用哪个串口由 gyro.h 里的 GYRO_USE_USART1 决定，本文件不直接写死
 * USART1/USART2，避免出现"引脚换了但外设没换"这种半截配置。
 */
#if GYRO_USE_USART1
  #define GYRO_USART          USART1
  #define GYRO_USART_IRQn     USART1_IRQn
  #define GYRO_IRQ_HANDLER    USART1_IRQHandler
  #define GYRO_RCC_ENABLE()   __HAL_RCC_USART1_CLK_ENABLE()
  #define GYRO_PINS           (GPIO_PIN_9 | GPIO_PIN_10)   /* PA9=TX PA10=RX */
  #define GYRO_AF             GPIO_AF7_USART1
  #define GYRO_PCLK_FREQ()    HAL_RCC_GetPCLK2Freq()       /* USART1 挂 APB2 */
#else
  #define GYRO_USART          USART2
  #define GYRO_USART_IRQn     USART2_IRQn
  #define GYRO_IRQ_HANDLER    USART2_IRQHandler
  #define GYRO_RCC_ENABLE()   __HAL_RCC_USART2_CLK_ENABLE()
  #define GYRO_PINS           (GPIO_PIN_2 | GPIO_PIN_3)    /* PA2=TX PA3=RX */
  #define GYRO_AF             GPIO_AF7_USART2
  #define GYRO_PCLK_FREQ()    HAL_RCC_GetPCLK1Freq()       /* USART2 挂 APB1 */
#endif

/* ======================== 环形缓冲 ========================
 * 用途：串口中断快速存入字节，主循环慢慢取出来解析
 * 好处：中断里面只做丢字节，不跑复杂解析，不会拖慢其他中断
 */
static volatile uint8_t ring[RING_SIZE];
// volatile：中断和主循环都会读写，告诉编译器不要优化
static volatile uint8_t r_head = 0, r_tail = 0;
// r_head：写入位置（中断放新数据）
// r_tail：读取位置（主循环取数据）

/**
 * @brief 环形缓冲区写入一个字节
 * @param b 待写入字节
 * @note 缓冲区满时直接丢掉新来的数据，不覆盖旧数据
 */
static void Ring_Put(uint8_t b)
{
    // 预判下一个写位置
    uint8_t n = (uint8_t)((r_head + 1U) % RING_SIZE);
    if (n != r_tail)  /* 不等于读指针 → 缓冲区没满，才写入 */
    {
        ring[r_head] = b;
        r_head = n;   // 更新写指针
    }
    // 满了：什么都不做，新字节直接丢弃
}

/**
 * @brief 从环形缓冲区取出一个字节
 * @param b 输出读到的字节
 * @return 1 成功读到；0 缓冲区为空
 */
static uint8_t Ring_Get(uint8_t *b)
{
    if (r_head == r_tail)
        return 0;    /* 头尾相等 → 缓冲区空，没有数据 */

    *b = ring[r_tail];
    r_tail = (uint8_t)((r_tail + 1U) % RING_SIZE);
    return 1;
}

/* ======================== 解析状态机 ========================
 * st=0：寻找第一个帧头 0x5A
 * st=1：等待第二个帧头 0xA5；如果再次收到 0x5A，留在状态 1，防止 5A 5A A5 丢帧
 * st=2：接收后续数据，收满一帧后进入校验解析
 */
static uint8_t frame[GYRO_LEN];  // 临时存放正在接收的一帧完整数据
static uint8_t f_idx = 0;        // 当前在 frame 数组里的下标
static uint8_t f_st = 0;         // 解析状态机状态

/* ======================== 解析结果（全局对外姿态） ======================== */
volatile float g_gyro_yaw = 0.0f;         // yaw 航向角 [-180,180]
volatile float g_gyro_yaw_total = 0.0f;   // 解绕累计航向，转圈不会跳变
volatile float g_gyro_pitch = 0.0f;       // 俯仰角
volatile float g_gyro_roll = 0.0f;        // 横滚角
volatile float g_gyro_rate = 0.0f;        // 估算 yaw 角速度（度/秒）
volatile uint32_t g_gyro_frames = 0;     // 合法帧计数，调试看是否持续上涨
volatile uint32_t g_gyro_bad = 0;        // 校验失败、坏帧计数

static uint32_t last_ok_ms = 0;          // 上一帧合法帧的系统时间戳，HAL_GetTick
static float prev_yaw_total = 0.0f;       // 上一帧累计角度，用来算角速度
static uint8_t has_prev = 0;             // 是否已经有上一帧有效数据

/**
 * @brief 一帧收齐之后：校验 + 解析浮点数
 * @note 实测帧格式（CH340 直连模块 TX 抓包确认，100 Hz）：
 *       [0..1] 5A A5 | [2..5] yaw | [6..9] yaw_total |
 *       [10..13] pitch | [14..17] roll |
 *       [18] 校验和 = sum([0..17]) & 0xFF | [19] 0D | [20] 0A   共 21 字节
 * @note 小端存储，直接 memcpy 转 float 适合 STM32 小端平台
 */
static void Gyro_Parse(void)
{
    uint8_t sum = 0, i;
    // 求和校验：前 18 个字节累加
    for (i = 0; i < 18U; i++)
        sum = (uint8_t)(sum + frame[i]);

    // 校验和不对，或者帧尾不是 \r\n → 判定坏帧
    if (sum != frame[18] || frame[19] != 0x0D || frame[20] != 0x0A)
    {
        g_gyro_bad++;
        return; // 坏帧直接丢弃，保留上一次有效的角度
    }

    {
        float y, yt, p, r;
        uint32_t now = HAL_GetTick();

        // 按协议偏移取出四个 float，依赖小端
        memcpy(&y,  &frame[2],  4);   // yaw [-180,180]
        memcpy(&yt, &frame[6],  4);   // yaw_total 累计角度
        memcpy(&p,  &frame[10], 4);   // pitch
        memcpy(&r,  &frame[14], 4);   // roll

        // 有上一帧，并且时间间隔合理，估算角速度
        if (has_prev)
        {
            uint32_t d = now - last_ok_ms; // 间隔 ms
            if (d > 0U && d < 200U)
            {
                // 角度差 ÷ 时间，换算成 °/s
                g_gyro_rate = (yt - prev_yaw_total) * 1000.0f / (float)d;
            }
        }
        prev_yaw_total = yt;
        has_prev = 1;

        // 更新对外的姿态变量
        g_gyro_yaw = y;
        g_gyro_yaw_total = yt;
        g_gyro_pitch = p;
        g_gyro_roll = r;
        last_ok_ms = now;
        g_gyro_frames++; // 合法帧计数 +1
    }
}

/**
 * @brief 对外轮询入口
 * 在主循环 while(1) 里周期性调用，消费环形缓冲区里的字节
 * 作用：把环形缓冲里的字节拿出来，跑状态机组帧、校验、解析
 */
void Gyro_Poll(void)
{
    uint8_t c;
    while (Ring_Get(&c)) // 只要缓冲区还有字节就持续取
    {
        switch (f_st)
        {
            case 0:
                // 寻找第一帧头 0x5A
                if (c == GYRO_H0)
                {
                    frame[0] = c;
                    f_idx = 1;
                    f_st = 1;
                }
                break;

            case 1:
                // 已经收到 0x5A，等待第二个帧头 0xA5
                if (c == GYRO_H1)
                {
                    frame[1] = c;
                    f_idx = 2;
                    f_st = 2;
                }
                else if (c != GYRO_H0)
                {
                    // 不是 A5，也不是 5A → 同步失败，回到找帧头
                    f_st = 0;
                    f_idx = 0;
                }
                // 如果 c == 0x5A：留在 state1，处理 5A 5A A5 这种情况，不丢帧
                break;

            case 2:
                // 接收帧体数据，逐个存入 frame
                frame[f_idx++] = c;
                if (f_idx >= GYRO_LEN)
                {
                    // 收满一帧（GYRO_LEN 字节），进入解析校验
                    Gyro_Parse();
                    f_st = 0;
                    f_idx = 0;
                }
                break;
        }
    }
}

/**
 * @brief 对外读取接口，供控制逻辑调用
 */
float Gyro_YawTotal(void)
{
    return g_gyro_yaw_total;
}
float Gyro_Yaw(void)
{
    return g_gyro_yaw;
}
float Gyro_Rate(void)
{
    return g_gyro_rate;
}

/**
 * @brief 判断陀螺仪是否正常活着
 * @return 1：最近 100ms 收到合法帧；0：超时失联
 */
uint8_t Gyro_Ok(void)
{
    if (!has_prev) return 0; 
    return (uint8_t)((HAL_GetTick() - last_ok_ms) < 100U);
}

/**
 * @brief 陀螺仪接收中断（函数名由 GYRO_IRQ_HANDLER 决定：USART1 或 USART2）
 * 功能：收到一个字节就丢进环形缓冲，动作尽量快，马上退出中断
 */
void GYRO_IRQ_HANDLER(void)
{
    // 读 SR 再读 DR，清除 RXNE、ORE 溢出标志，标准做法
    if (GYRO_USART->SR & USART_SR_RXNE)
    {
        Ring_Put((uint8_t)(GYRO_USART->DR & 0xFFU));
    }
}

/**
 * @brief 陀螺仪初始化
 * 功能：GPIO 配置、波特率、串口接收中断、NVIC 配置
 */
void Gyro_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GYRO_RCC_ENABLE();

    /* 引脚与复用号由上方映射块统一给出，改开关就换串口 */
    g.Pin = GYRO_PINS;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;  // 上拉，减少串口浮空噪声
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GYRO_AF;
    HAL_GPIO_Init(GPIOA, &g);

    /* 寄存器直接写 BRR 配置波特率，轻量，不依赖 HAL_UART 状态机。
     * PCLK 频率也由映射块给：USART1 是 APB2(84M)，USART2 是 APB1(42M)。 */
    GYRO_USART->BRR = (GYRO_PCLK_FREQ() + (GYRO_BAUD / 2U)) / GYRO_BAUD;

    /* 开启 UE、发送、接收、接收非空中断 */
    GYRO_USART->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    /* 中断优先级 6：比命令串口（优先级 5）低，保证命令应答优先 */
    NVIC_SetPriority(GYRO_USART_IRQn, 6);
    NVIC_EnableIRQ(GYRO_USART_IRQn);
}
