#include "uart.h"
#include "chassis.h"
#include "gyro.h"      /* 只用它的 GYRO_USE_USART1 开关：陀螺仪占了 USART1 就让位 */
#include <stdlib.h>

/* 陀螺仪改用 PA9/PA10（USART1）时，命令口整体停用：
 * 否则两个文件会同时定义 USART1_IRQHandler，链接直接失败；
 * 而且 Uart_Poll 里的 NVIC_DisableIRQ(USART1_IRQn) 会把陀螺仪接收一起关掉。 */
#if (GYRO_USE_USART1 == 0)

/* ============================ 私有变量 ============================ */

/* 便签：最多记 3 位数字（0~100），再加一个字符串结尾符 */
static char     input_buf[4];
static uint8_t  input_len = 0;
static uint8_t input_neg = 0;

/* 最后一个数字字符到达的时刻，用于"停顿 50ms 就执行" */
static uint32_t last_rx_ms = 0;

/* ============================ 发送（回显用） ============================ */

/* 发一个字节：等发送寄存器空，再写入。115200 下一个字节约 87us */
static void Uart_PutC(uint8_t c)
{
    while ((USART1->SR & USART_SR_TXE) == 0)
    {
        /* 等待上一个字节发完 */
    }
    USART1->DR = c;
}

static void Uart_Puts(const char *s)
{
    while (*s != '\0')
    {
        Uart_PutC((uint8_t)*s);
        s++;
    }
}

/* 打印 0~65535 的整数，不用 printf，省 flash */
static void Uart_PutNum(uint16_t v)
{
    char    tmp[5];
    uint8_t n = 0;

    if (v == 0)
    {
        Uart_PutC('0');
        return;
    }
    while (v > 0 && n < 5)
    {
        tmp[n] = (char)('0' + (v % 10));
        v /= 10;
        n++;
    }
    while (n > 0)
    {
        n--;
        Uart_PutC((uint8_t)tmp[n]);
    }
}

/* ============================ 转速下发 ============================ */

static void ApplySpinSpeed(int16_t rpm)
{
    if (rpm > (int16_t)CHASSIS_RPM_MAX)
    {
        rpm = (int16_t)CHASSIS_RPM_MAX;      /* 超过轮速上限就压回来 */
    }
    Chassis_SpinDrive(0.0f, (float)rpm);      /* v=0 → 只自转，不前进 */
}

/* ====================== 把便签上的数字执行掉 ====================== */

/* 只在 input_len > 0 时动作；回车和"停顿超时"两条路都走这里 */
static void Uart_Execute(void)
{
    int16_t rpm;

    if (input_len == 0)
    { 
        input_neg = 0;
        return;                               /* 便签是空的，什么也不做 */
    }

    input_buf[input_len] = '\0';              /* "50" 变成一个合法字符串 */
    rpm = (int16_t)atoi(input_buf);          /* "50" → 50 */
    if (input_neg) rpm = -rpm;
    input_neg = 0;                            /* 擦掉负号标记，便签清空 */
    input_len = 0;                            /* 擦干净便签 */

    ApplySpinSpeed(rpm);

    /* 回显：告诉你板子确实收到了这个数，以及实际用了多少 */
    Uart_Puts("\r\nspin ");
    if (rpm < 0) { Uart_PutC('-'); Uart_PutNum((uint16_t)(-rpm)); }
    else          { Uart_PutNum((uint16_t)rpm); }
    Uart_Puts(" rpm\r\n");
}

/* ====================== 处理一个收到的字符 ====================== */

static void HandleChar(uint8_t c)
{
    if (c == '-')
    {  
        input_neg = 1;
        last_rx_ms = HAL_GetTick();   /* 否则等 50ms 会提前触发 */
        Uart_PutC(c);
    }
    else if (c >= '0' && c <= '9')
    {
        /* 情况一：数字。先记在便签上，此时车还不动 */
        if (input_len < 3)
        {
            input_buf[input_len] = (char)c;
            input_len++;
        }
        last_rx_ms = HAL_GetTick();           /* 记下"最后一个数字到的时间" */
        Uart_PutC(c);                         /* 原样回显，看到数字就说明链路通了 */
    }
    else if (c == 's' || c == 'S')
    {
        /* 情况二：按 s，立刻停车，便签清空 */
        input_len = 0;
        input_neg = 0;
        ApplySpinSpeed(0);
        Uart_Puts("\r\nSTOP\r\n");
    }
    else
    {
        /* 情况三：回车、换行或其它字符 —— 若便签上有数字，执行它 */
        Uart_Execute();
    }
}

/* ========================= 串口中断入口 ========================= */

void USART1_IRQHandler(void)
{
    /* 先读 SR 判断、再读 DR 取值：这一对操作会同时清掉 RXNE 和溢出标志 ORE。
     * 只读 DR 不清 SR 的话，一旦溢出就再也进不了中断。 */
    if (USART1->SR & USART_SR_RXNE)
    {
        HandleChar((uint8_t)(USART1->DR & 0xFFU));
    }
}

/* ==================== 主循环轮询：不用回车也能执行 ==================== */

void Uart_Poll(void)
{
    if (input_len == 0)
    {
        return;
    }
    if ((HAL_GetTick() - last_rx_ms) <= 50U)
    {
        return;                               /* 数字还在陆续到达，再等等 */
    }

    /* 关闭串口中断，避免执行和接收同时改便签 */
    NVIC_DisableIRQ(USART1_IRQn);
    Uart_Execute();
    NVIC_EnableIRQ(USART1_IRQn);
}

/* ============================ 初始化 ============================ */

void Uart_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    /* PA9 = TX，PA10 = RX，复用成 USART1 功能（AF7） */
    g.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &g);

    /* 波特率分频：USART1 挂在 APB2（本例 84MHz）。
     * BRR 的分频值就等于 PCLK2 / 波特率，加半个除数做四舍五入。
     * 84000000 / 115200 = 729.17 → 729，误差 0.02%，安全。 */
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + 57600U) / 115200U;

    /* UE=开串口，TE=开发送，RE=开接收，RXNEIE=收到一个字节就进中断 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    NVIC_SetPriority(USART1_IRQn, 5);
    NVIC_EnableIRQ(USART1_IRQn);
}

#endif /* (GYRO_USE_USART1 == 0) ：命令口启用时才编译 */
