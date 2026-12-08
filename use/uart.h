#ifndef __UART_H
#define __UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 初始化 USART1（PA9=TX，PA10=RX，115200-8-N-1），并开始等待第一个字符。
 * 在 main() 里 Chassis_Init() 之后调用一次。 */
void Uart_Init(void);

/* 放在主循环里，每圈调一次。
 * 作用：数字后面停顿 50ms 就自动执行，串口助手不用勾"发送新行" */
void Uart_Poll(void);

#ifdef __cplusplus
}
#endif

#endif
