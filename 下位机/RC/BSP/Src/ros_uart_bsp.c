/* USART2 ROS链路：中断收发，环形缓冲解耦ISR与协议任务。 */
#include "ros_uart_bsp.h"

#include <string.h>

#include "app_tasks.h"
#include "car_config.h"
#include "rfid_uart_bsp.h"
#include "usart.h"
#include "uart_protocol.h"

static uint8_t s_rx_byte;
static uint8_t s_rx_buffer[CAR_UART_RX_DMA_SIZE];
static uint8_t s_tx_buffer[UART_PROTOCOL_MAX_FRAME_SIZE];
static volatile uint32_t s_rx_head;
static volatile uint32_t s_rx_tail;
static volatile uint32_t s_overflow_count;
static volatile uint8_t s_tx_busy;
static volatile uint8_t s_rx_restart_required;
static volatile uint8_t s_buffer_overflow;

uint8_t RosUartBsp_Start(void) {
  s_rx_head = s_rx_tail = 0U;
  s_overflow_count = 0U;
  s_tx_busy = 0U;
  s_rx_restart_required = 0U;
  s_buffer_overflow = 0U;
  return HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U) == HAL_OK;
}

size_t RosUartBsp_Read(uint8_t *data, size_t capacity, uint8_t *overflowed) {
  size_t copied = 0U;
  if (overflowed != 0) *overflowed = 0U;
  if ((data == 0) || (capacity == 0U)) return 0U;
  if (s_rx_restart_required != 0U) {
    /* 停止RX后丢弃半帧，重启失败时保留故障标志供下轮重试。 */
    (void)HAL_UART_AbortReceive(&huart2);
    s_rx_tail = s_rx_head;
    s_rx_restart_required = 0U;
    if (HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U) != HAL_OK) {
      s_rx_restart_required = 1U;
      s_buffer_overflow = 1U;
    }
    /* 线路噪声只丢弃半帧并重新接收。环形缓冲溢出或接收重启失败才上报故障。 */
    if ((overflowed != 0) && (s_buffer_overflow != 0U)) {
      *overflowed = 1U;
      s_buffer_overflow = 0U;
    }
    return 0U;
  }
  while ((copied < capacity) && (s_rx_tail != s_rx_head)) {
    data[copied++] = s_rx_buffer[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1U) % sizeof(s_rx_buffer);
  }
  return copied;
}

uint8_t RosUartBsp_WriteAsync(const uint8_t *data, size_t length) {
  uint32_t primask;
  if ((data == 0) || (length == 0U) || (length > sizeof(s_tx_buffer)))
    return 0U;
  primask = __get_PRIMASK();
  __disable_irq();
  if (s_tx_busy != 0U) {
    if (primask == 0U) __enable_irq();
    return 0U;
  }
  s_tx_busy = 1U;
  if (primask == 0U) __enable_irq();
  memcpy(s_tx_buffer, data, length);
  if (HAL_UART_Transmit_IT(&huart2, s_tx_buffer, (uint16_t)length) != HAL_OK) {
    s_tx_busy = 0U;
    return 0U;
  }
  return 1U;
}

uint8_t RosUartBsp_TxBusy(void) { return s_tx_busy; }
uint32_t RosUartBsp_RxOverflowCount(void) { return s_overflow_count; }

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  uint32_t next;
  if (huart->Instance == UART5) {
    RfidUartBsp_OnRxCompleteFromISR();
    return;
  }
  if (huart->Instance != USART2) return;
  next = (s_rx_head + 1U) % sizeof(s_rx_buffer);
  if (next == s_rx_tail) {
    ++s_overflow_count;
    s_buffer_overflow = 1U;
    s_rx_restart_required = 1U;
  } else {
    s_rx_buffer[s_rx_head] = s_rx_byte;
    s_rx_head = next;
  }
  if (HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U) != HAL_OK) {
    ++s_overflow_count;
    s_buffer_overflow = 1U;
    s_rx_restart_required = 1U;
  }
  AppTasks_RosUartRxEventFromISR();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance != USART2) return;
  s_tx_busy = 0U;
  AppTasks_RosUartTxCompleteFromISR();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == UART5) {
    RfidUartBsp_OnErrorFromISR();
    return;
  }
  if (huart->Instance != USART2) return;
  s_rx_restart_required = 1U;
  ++s_overflow_count;
  AppTasks_RosUartRxEventFromISR();
}
