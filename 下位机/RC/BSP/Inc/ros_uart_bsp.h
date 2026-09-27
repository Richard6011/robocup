/* USART2 ROS二进制收发的板级接口。 */
#ifndef ROS_UART_BSP_H
#define ROS_UART_BSP_H

#include <stddef.h>
#include <stdint.h>

/* 启动PD5/PD6、921600 8N1中断接收。 */
uint8_t RosUartBsp_Start(void);
/* 从RX环形缓冲复制字节。overflowed 只在环形缓冲溢出或接收无法重启时置位。 */
size_t RosUartBsp_Read(uint8_t *data, size_t capacity, uint8_t *overflowed);
/* 复制到静态缓冲后启动中断发送，返回1表示已启动。 */
uint8_t RosUartBsp_WriteAsync(const uint8_t *data, size_t length);
uint8_t RosUartBsp_TxBusy(void);
/* 返回累计 RX 溢出次数。 */
uint32_t RosUartBsp_RxOverflowCount(void);

#endif
