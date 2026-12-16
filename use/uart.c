#include "uart.h"
#include "chassis.h"
#include "mecanum.h"

#define UART_RX_SIZE   64U
#define UART_LINE_MAX  48U

/* ======================== 接收环形缓冲 ======================== */
static volatile uint8_t rx_buf[UART_RX_SIZE];
static volatile uint8_t rx_head = 0U, rx_tail = 0U;

static void Rx_Put(uint8_t c)
{
    uint8_t next = (uint8_t)((rx_head + 1U) % UART_RX_SIZE);
    if (next != rx_tail)                 /* 缓冲未满才存，满了丢弃新字节 */
    {
        rx_buf[rx_head] = c;
        rx_head = next;
    }
}

static uint8_t Rx_Get(uint8_t *c)
{
    if (rx_head == rx_tail) return 0U;
    *c = rx_buf[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1U) % UART_RX_SIZE);
    return 1U;
}

/* ======================== 发送 ======================== */
static void Uart_PutC(uint8_t c)
{
    while ((USART1->SR & USART_SR_TXE) == 0) { }
    USART1->DR = c;
}

static void Uart_Send(const char *s)
{
    while (*s != '\0')
    {
        Uart_PutC((uint8_t)*s);
        s++;
    }
}

static void Uart_PutInt(int32_t v)
{
    char     tmp[11];
    uint8_t  n = 0;
    uint32_t u;

    if (v < 0)
    {
        Uart_PutC('-');
        u = (uint32_t)(-v);
    }
    else
    {
        u = (uint32_t)v;
    }

    if (u == 0U)
    {
        Uart_PutC('0');
        return;
    }
    while (u > 0U && n < 11U)
    {
        tmp[n++] = (char)('0' + (u % 10U));
        u /= 10U;
    }
    while (n > 0U) Uart_PutC((uint8_t)tmp[--n]);
}

/* ======================== 行缓冲与解析 ======================== */
static char    line_buf[UART_LINE_MAX];
static uint8_t line_len  = 0U;
static uint8_t line_over = 0U;

static float ClampRpm(int32_t rpm)
{
    if (rpm > (int32_t)CHASSIS_RPM_MAX)  rpm =  (int32_t)CHASSIS_RPM_MAX;
    if (rpm < -(int32_t)CHASSIS_RPM_MAX) rpm = -(int32_t)CHASSIS_RPM_MAX;
    return (float)rpm;
}

/* 跳空格后解析一个带符号整数；成功返回1，并把指针移到整数后面的空格之后 */
static uint8_t NextInt(char **pp, int32_t *out)
{
    char   *s = *pp;
    uint8_t neg = 0U, digits = 0U;
    int32_t v = 0;

    while (*s == ' ' || *s == '\t') s++;
    if (*s == '+' || *s == '-')
    {
        if (*s == '-') neg = 1U;
        s++;
    }
    while (*s >= '0' && *s <= '9')
    {
        if (v > 10000000) return 0U;     /* 防溢出 */
        v = v * 10 + (int32_t)(*s - '0');
        digits++;
        s++;
    }
    if (digits == 0U) return 0U;

    *out = neg ? -v : v;
    while (*s == ' ' || *s == '\t') s++;
    *pp = s;
    return 1U;
}

static uint8_t OnlySpace(const char *p)
{
    while (*p == ' ' || *p == '\t') p++;
    return (*p == '\0') ? 1U : 0U;
}

static void SendStatus(void)
{
    Uart_Send("STAT move=");
    Uart_PutInt((int32_t)Chassis_MoveDone());
    Uart_Send(" spin=");
    Uart_PutInt((int32_t)Chassis_SpinDriveDone());
    Uart_Send(" wait=");
    Uart_PutInt((int32_t)Chassis_SpinDriveWaitReady());
    Uart_Send(" dmm=");
    Uart_PutInt((int32_t)(Chassis_GetDistance() * 1000.0f));
    Uart_Send(" smm=");
    Uart_PutInt((int32_t)(Chassis_GetSpinTravel() * 1000.0f));
    Uart_Send(" deg=");
    Uart_PutInt((int32_t)g_spin_deg);
    Uart_Send("\r\n");
}

static void Uart_Execute(char *s)
{
    char    *p = s;
    uint8_t  cmd;
    int32_t  a, b, c;

    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0') return;

    cmd = (uint8_t)*p++;
    if (!(*p == '\0' || *p == ' ' || *p == '\t'))
    {
        Uart_Send("ERR\r\n");
        return;
    }

    switch (cmd)
    {
    case 'F':   /* F <rpm>：前进 F+数字(转速))*/
        if (!NextInt(&p, &a) || !OnlySpace(p))
        { Uart_Send("ERR\r\n"); return; }
        Chassis_AbortAll();
        Chassis_SpinDrive(ClampRpm(a), 0.0f);
        break;

    case 'B':   /* B <rpm>：后退 B+数字(转速) */
        if (!NextInt(&p, &a) || !OnlySpace(p))
        { Uart_Send("ERR\r\n"); return; }
        Chassis_AbortAll();
        Chassis_SpinDrive(-ClampRpm(a), 0.0f);
        break;

    case 'S':   /* S <rpm>：纯自转 S+数字(转速) */
        if (!NextInt(&p, &a) || !OnlySpace(p))
        { Uart_Send("ERR\r\n"); return; }
        Chassis_AbortAll();
        Chassis_SpinDrive(0.0f, ClampRpm(a));
        break;

    case 'A':   /* A <v_rpm> <spin_rpm>：边走边转 A+数字(线速度) B+数字(角速度) */
        if (!NextInt(&p, &a) || !NextInt(&p, &b) || !OnlySpace(p))
        { Uart_Send("ERR\r\n"); return; }
        Chassis_AbortAll();
        Chassis_SpinDrive(ClampRpm(a), ClampRpm(b));
        break;

    case 'D':   /* D <mm> <rpm>：纯直线定距，mm 可带符号 D+数字(距离) */
        if (!NextInt(&p, &a) || !NextInt(&p, &b) || !OnlySpace(p) ||
            a < -10000 || a > 10000)
        { Uart_Send("ERR\r\n"); return; }
        Chassis_AbortAll();
        Chassis_MoveDistance((float)a * 0.001f, ClampRpm(b));
        break;

    case 'W':   /* W <mm> <v_rpm> <spin_rpm>：边走边转定距，到点原地自转等待 5s 后返回 W+数字(距离) +数字(线速度) +数字(角速度) */
        if (!NextInt(&p, &a) || !NextInt(&p, &b) || !NextInt(&p, &c) ||
            !OnlySpace(p) || a <= 0 || a > 10000 || ClampRpm(b) == 0.0f)
        { Uart_Send("ERR\r\n"); return; }
        Chassis_AbortAll();
        Chassis_SpinDriveDistanceWait((float)a * 0.001f,
                                       ClampRpm(b), ClampRpm(c), 1);
        break;

    case 'T':   /* T <vx> <vy> <spin_rpm>：直接给底盘速度 T+数字(线速度) U+数字(线速度) V+数字(角速度) */
        if (!NextInt(&p, &a) || !NextInt(&p, &b) || !NextInt(&p, &c) ||
            !OnlySpace(p))
        { Uart_Send("ERR\r\n"); return; }
        Chassis_AbortAll();
        Chassis_SetSpeed(ClampRpm(a), ClampRpm(b),
                         ClampRpm(c) / WHEEL_R);
        break;

    case 'X':   /* X：停止并取消所有任务 */
        if (!OnlySpace(p))
        { Uart_Send("ERR\r\n"); return; }
        Chassis_AbortAll();
        break;

    case '?':   /* ?：查询状态 */
        if (!OnlySpace(p))
        { Uart_Send("ERR\r\n"); return; }
        SendStatus();
        return;

    default:
        Uart_Send("ERR\r\n");
        return;
    }

    Uart_Send("OK\r\n");
}

/* ======================== 中断与轮询 ======================== */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;

    if (sr & (USART_SR_RXNE | USART_SR_ORE))
    {
        uint8_t c = (uint8_t)(USART1->DR & 0xFFU);  /* 读DR清RXNE和ORE */
        if (sr & USART_SR_RXNE)
        {
            Rx_Put(c);
        }
    }
}

void Uart_Poll(void)
{
    uint8_t c;

    while (Rx_Get(&c))
    {
        if (c == '\r') continue;                    /* 忽略回车符 */

        if (c == '\n')                              /* 行结束：解析执行 */
        {
            if (line_over)
            {
                line_over = 0U;
            }
            else if (line_len > 0U)
            {
                line_buf[line_len] = '\0';
                Uart_Execute(line_buf);
            }
            line_len = 0U;
            continue;
        }

        if (line_len < (UART_LINE_MAX - 1U))
        {
            line_buf[line_len++] = (char)c;
        }
        else
        {
            line_over = 1U;                         /* 超长行，整行丢弃 */
        }
    }
}

void Uart_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    /* USART1 在 APB2；115200 波特率 */
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + 57600U) / 115200U;

    /* 清掉上电残留标志 */
    (void)USART1->SR;
    (void)USART1->DR;

    rx_head = 0U;
    rx_tail = 0U;
    line_len = 0U;
    line_over = 0U;

    /* UE=开串口，TE=开发送，RE=开接收，RXNEIE=接收非空中断 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    NVIC_SetPriority(USART1_IRQn, 5);
    NVIC_EnableIRQ(USART1_IRQn);
}
