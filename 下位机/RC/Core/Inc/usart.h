#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart8;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern DMA_HandleTypeDef hdma_usart3_tx;

/* 通用辅助串口：PD5=TX、PD6=RX，921600 8N1。 */
void MX_USART2_UART_Init(void);
/* ROS 2 主控制串口：PD8=TX、PD9=RX，使用 DMA。 */
void MX_USART3_UART_Init(void);
/* 语音模块串口：PC10=TX，只发送，9600 8N1。 */
void MX_UART4_Init(void);
/* RFID调试串口：PC12=TX、PD2=RX，921600 8N1。 */
void MX_UART5_Init(void);
/* 读卡器串口：PE1=TX、PE0=RX，115200 8N1，中断接收。 */
void MX_UART8_Init(void);

#ifdef __cplusplus
}
#endif
#endif
