#include "rfid_uart_bsp.h"

#include <string.h>

#include "stm32h7xx_hal.h"
#include "usart.h"

static uint8_t s_rx_byte;
static uint8_t s_rx_buffer[RFID_UART_BSP_RX_BUFFER_SIZE];
static volatile uint32_t s_rx_head;
static volatile uint32_t s_rx_tail;
static volatile uint32_t s_overflow_count;
static volatile uint8_t s_rx_restart_required;
static volatile uint8_t s_started;

uint8_t RfidUartBsp_Start(void) {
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

  while ((copied < capacity) && (s_rx_tail != s_rx_head)) {
    data[copied++] = s_rx_buffer[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1U) % sizeof(s_rx_buffer);
  }
  return copied;
}

uint8_t RfidUartBsp_Write(const uint8_t *data, size_t length,
                          uint32_t timeout_ms) {
  if ((data == 0) || (length == 0U) || (length > UINT16_MAX) ||
      (s_started == 0U))
    return 0U;
  return HAL_UART_Transmit(&huart5, (uint8_t *)data, (uint16_t)length,
                           timeout_ms) == HAL_OK;
}

uint32_t RfidUartBsp_RxOverflowCount(void) { return s_overflow_count; }

void RfidUartBsp_OnRxCompleteFromISR(void) {
  uint32_t next;

  if (s_started == 0U) return;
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
  ++s_overflow_count;
  s_rx_restart_required = 1U;
}
