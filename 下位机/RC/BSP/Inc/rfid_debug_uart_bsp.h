#ifndef RFID_DEBUG_UART_BSP_H
#define RFID_DEBUG_UART_BSP_H

#include <stddef.h>

/* USART3调试串口：PD8=TX、PD9=RX，默认921600 8N1。 */
void RfidDebugUart_Start(void);
/* 向电脑串口发送一段文本；仅由RfidTask在任务上下文调用。 */
void RfidDebugUart_Write(const char *text, size_t length);

#endif
