#ifndef ROS_UART_BSP_H
#define ROS_UART_BSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool RosUartBsp_Start(void);
size_t RosUartBsp_Read(uint8_t *data, size_t capacity, bool *overflowed);
bool RosUartBsp_WriteAsync(const uint8_t *data, size_t length);
bool RosUartBsp_TxBusy(void);
uint32_t RosUartBsp_RxOverflowCount(void);
void RosUartBsp_RxEventFromISR(uint16_t position);
void RosUartBsp_TxCompleteFromISR(void);

#endif
