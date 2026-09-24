/* RFID状态调试串口：把读卡流程以ASCII文本输出到USART3。 */
#include "rfid_debug_uart_bsp.h"

#include <stdint.h>

#include "usart.h"

void RfidDebugUart_Start(void) {
  /* USART3由CubeMX在启动调度器前初始化，这里保留统一启动入口。 */
}

void RfidDebugUart_Write(const char *text, size_t length) {
  if ((text == 0) || (length == 0U) || (length > UINT16_MAX)) return;
  (void)HAL_UART_Transmit(&huart3, (uint8_t *)text, (uint16_t)length, 20U);
}
