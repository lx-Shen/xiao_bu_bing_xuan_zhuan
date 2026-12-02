#include "delay.h"

/* ==========================================================================
 * 延时实现说明
 * --------------------------------------------------------------------------
 * 微秒延时用 Cortex-M4 内核自带的 DWT->CYCCNT（周期计数器）实现：
 *   - 计数频率 = HCLK（当前工程 168MHz），与主频严格同步，改主频不用改代码
 *   - 不依赖 SysTick 中断和 uwTick，因此开机早期、关中断、在中断服务函数里
 *     调用都能正常工作
 *   - 注意：DWT 计数在整个执行过程中不停（中断里也在走），所以如果延时期间
 *     被其他中断打断，实际延时会略长于设定值（多出的就是中断耗时）
 *
 * 毫秒延时不用 HAL_Delay，原因有两个：
 *   1. HAL_Delay 依赖 SysTick 中断和 uwTick，中断被关掉时会死等
 *   2. HAL_Delay 的时间分辨率是 1ms，短延时（如 2ms）误差可能达 50%
 * 这里用 delay_us 按 1ms 分块累加，精度和中断无关。
 * ========================================================================== */

static uint8_t s_dwt_ready = 0U;

void Delay_Init(void)
{
    /* TRCENA 是 DWT 的总开关，不置位 CYCCNT 不会计数 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* 回读确认真的打开了，没打开就退回软件循环（极少发生） */
    s_dwt_ready = ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U) ? 1U : 0U;
}

void delay_us(uint32_t us)
{
    if (us == 0U)
    {
        return;
    }

    if (s_dwt_ready != 0U)
    {
        /* 每微秒的周期数：168MHz 时即 168 */
        const uint32_t ticks_per_us = SystemCoreClock / 1000000U;
        const uint32_t start = DWT->CYCCNT;
        const uint32_t ticks = us * ticks_per_us;

        /* 用无符号减法比较，CYCCNT 回绕（约 25.6 秒一次）也不会出错 */
        while ((DWT->CYCCNT - start) < ticks)
        {
        }
    }
    else
    {
        /* 兜底：按主频粗略估算的软件空转，精度差，仅保证"有延时" */
        volatile uint32_t loops = us * (SystemCoreClock / 1000000U) / 8U;
        while (loops != 0U)
        {
            loops--;
            __NOP();
        }
    }
}

void delay_ms(uint32_t ms)
{
    /* 分块累加，避免单次 us * 168 超出 uint32_t 范围 */
    while (ms >= 10U)
    {
        delay_us(10000U);
        ms -= 10U;
    }

    if (ms != 0U)
    {
        delay_us(ms * 1000U);
    }
}
