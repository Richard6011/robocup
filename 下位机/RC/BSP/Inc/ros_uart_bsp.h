/* USART3 DMA 收发的板级接口。 */
#ifndef ROS_UART_BSP_H
#define ROS_UART_BSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 启动 USART3 的 DMA 循环接收。 */
bool RosUartBsp_Start(void);
/* 从 DMA 环形缓冲复制字节；overflowed 报告是否发生过溢出。 */
size_t RosUartBsp_Read(uint8_t *data, size_t capacity, bool *overflowed);
/* 复制到静态发送槽后启动异步 DMA 发送。 */
bool RosUartBsp_WriteAsync(const uint8_t *data, size_t length);
/* 查询当前是否有 TX DMA 正在发送。 */
bool RosUartBsp_TxBusy(void);
/* 返回累计 RX 溢出次数。 */
uint32_t RosUartBsp_RxOverflowCount(void);
/* HAL RX 事件回调转发入口，只允许执行轻量 ISR 操作。 */
void RosUartBsp_RxEventFromISR(uint16_t position);
/* HAL TX 完成回调转发入口。 */
void RosUartBsp_TxCompleteFromISR(void);

#endif
