/* UART5读卡器板级支持：提供中断接收、环形缓冲和阻塞发送接口。 */
#include "rfid_uart_bsp.h"

#include <string.h>

#include "stm32h7xx_hal.h"
#include "usart.h"

/* HAL每次中断接收使用的单字节临时缓冲。 */
static uint8_t s_rx_byte;
/* 中断生产、任务消费的UART5接收环形缓冲。 */
static uint8_t s_rx_buffer[RFID_UART_BSP_RX_BUFFER_SIZE];
static volatile uint32_t s_rx_head;
static volatile uint32_t s_rx_tail;
/* 累计接收溢出、串口错误和接收重启失败次数。 */
static volatile uint32_t s_overflow_count;
/* 标记当前接收流已失效，需要由任务上下文恢复。 */
static volatile uint8_t s_rx_restart_required;
static volatile uint8_t s_started;

uint8_t RfidUartBsp_Start(void) {
  /* 启动前清空旧数据，避免复位前残留字节被当作新帧解析。 */
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_overflow_count = 0U;
  s_rx_restart_required = 0U;
  s_started = 1U;
  memset(s_rx_buffer, 0, sizeof(s_rx_buffer));

  if (HAL_UART_Receive_IT(&huart5, &s_rx_byte, 1U) != HAL_OK) {
    s_started = 0U;
    return 0U;
  }
  return 1U;
}

void RfidUartBsp_Stop(void) {
  /* 停止HAL接收，后续中断回调只保留，不再写入缓冲区。 */
  if (s_started != 0U) (void)HAL_UART_AbortReceive(&huart5);
  s_started = 0U;
  s_rx_restart_required = 0U;
}

size_t RfidUartBsp_Read(uint8_t *data, size_t capacity, uint8_t *overflowed) {
  size_t copied = 0U;

  if (overflowed != 0) *overflowed = 0U;
  if ((data == 0) || (capacity == 0U)) return 0U;

  if (s_rx_restart_required != 0U) {
    /* 丢弃当前不完整数据，先恢复接收，再由上层重新寻找协议帧头。 */
    (void)HAL_UART_AbortReceive(&huart5);
    s_rx_tail = s_rx_head;
    s_rx_restart_required = 0U;
    if (HAL_UART_Receive_IT(&huart5, &s_rx_byte, 1U) != HAL_OK)
      s_rx_restart_required = 1U;
    if (overflowed != 0) *overflowed = 1U;
    return 0U;
  }

  /* 一次最多取出调用方提供的容量，剩余字节留待下一次读取。 */
  while ((copied < capacity) && (s_rx_tail != s_rx_head)) {
    data[copied++] = s_rx_buffer[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1U) % sizeof(s_rx_buffer);
  }
  return copied;
}

uint8_t RfidUartBsp_Write(const uint8_t *data, size_t length,
                          uint32_t timeout_ms) {
  /* 读卡器协议帧很短，使用阻塞发送可避免额外维护TX状态机。 */
  if ((data == 0) || (length == 0U) || (length > UINT16_MAX) ||
      (s_started == 0U))
    return 0U;
  return HAL_UART_Transmit(&huart5, (uint8_t *)data, (uint16_t)length,
                           timeout_ms) == HAL_OK;
}

uint32_t RfidUartBsp_RxOverflowCount(void) {
  return s_overflow_count;
}

void RfidUartBsp_OnRxCompleteFromISR(void) {
  uint32_t next;

  if (s_started == 0U) return;
  /* 中断只负责入队并重启下一字节接收，不在ISR中解析协议。 */
  next = (s_rx_head + 1U) % sizeof(s_rx_buffer);
  if (next == s_rx_tail) {
    ++s_overflow_count;
    s_rx_restart_required = 1U;
  } else {
    s_rx_buffer[s_rx_head] = s_rx_byte;
    s_rx_head = next;
  }

  if (HAL_UART_Receive_IT(&huart5, &s_rx_byte, 1U) != HAL_OK) {
    ++s_overflow_count;
    s_rx_restart_required = 1U;
  }
}

void RfidUartBsp_OnErrorFromISR(void) {
  if (s_started == 0U) return;
  /* 错误恢复放到任务上下文，避免在中断中调用AbortReceive。 */
  ++s_overflow_count;
  s_rx_restart_required = 1U;
}
