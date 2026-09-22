#ifndef RFID_UART_BSP_H
#define RFID_UART_BSP_H

#include <stddef.h>
#include <stdint.h>

/* UART5读卡器底层接收缓冲大小，协议层只需要读取连续字节流。 */
#define RFID_UART_BSP_RX_BUFFER_SIZE 128U

/* 启动PC12/PD2、115200 8N1的中断接收。 */
uint8_t RfidUartBsp_Start(void);
void RfidUartBsp_Stop(void);

/* 从RX环形缓冲复制字节；overflowed报告接收错误或缓冲溢出。 */
size_t RfidUartBsp_Read(uint8_t *data, size_t capacity, uint8_t *overflowed);

/* 发送原始读卡器协议帧；发送在调用任务上下文中阻塞至完成或超时。 */
uint8_t RfidUartBsp_Write(const uint8_t *data, size_t length,
                          uint32_t timeout_ms);

/* 返回累计接收错误和缓冲溢出次数。 */
uint32_t RfidUartBsp_RxOverflowCount(void);

/* 由公共HAL串口回调转发，函数只在UART5中断上下文调用。 */
void RfidUartBsp_OnRxCompleteFromISR(void);
void RfidUartBsp_OnErrorFromISR(void);

#endif
