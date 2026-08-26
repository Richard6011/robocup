/* USART3 DMA 板级封装：ISR 只记录位置并通知任务，解析在线程中执行。 */
#include "ros_uart_bsp.h"

#include <string.h>

#include "app_tasks.h"
#include "car_config.h"
#include "usart.h"
#include "uart_protocol.h"

#define ROS_UART_TX_POOL_COUNT 2U
#define ROS_UART_TX_SLOT_PADDING \
  ((32U - (UART_PROTOCOL_MAX_FRAME_SIZE % 32U)) % 32U)

typedef struct {
  uint8_t data[UART_PROTOCOL_MAX_FRAME_SIZE];
  uint8_t padding[ROS_UART_TX_SLOT_PADDING];
} RosUartTxSlot;

#if defined(__GNUC__)
__attribute__((section(".dma_buffer"), aligned(32)))
#endif
static uint8_t s_rx_dma[CAR_UART_RX_DMA_SIZE];

#if defined(__GNUC__)
__attribute__((section(".dma_buffer"), aligned(32)))
#endif
static RosUartTxSlot s_tx_dma_pool[ROS_UART_TX_POOL_COUNT];

static volatile uint32_t s_produced;
static uint32_t s_consumed;
static volatile uint16_t s_last_dma_position;
static volatile uint32_t s_overflow_count;
static volatile bool s_tx_busy;
static volatile bool s_rx_restart_required;
static uint8_t s_tx_pool_index;

bool RosUartBsp_Start(void) {
  s_produced = 0U;
  s_consumed = 0U;
  s_last_dma_position = 0U;
  s_overflow_count = 0U;
  s_tx_busy = false;
  s_rx_restart_required = false;
  s_tx_pool_index = 0U;
  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_dma, sizeof(s_rx_dma)) != HAL_OK)
    return false;
  return true;
}

void RosUartBsp_RxEventFromISR(uint16_t position) {
  uint16_t previous = s_last_dma_position;
  uint32_t delta;
  if (position > CAR_UART_RX_DMA_SIZE) return;
  if (position >= previous) delta = (uint32_t)position - previous;
  else delta = (uint32_t)CAR_UART_RX_DMA_SIZE - previous + position;
  s_last_dma_position = position;
  s_produced += delta;
  AppTasks_RosUartRxEventFromISR();
}

size_t RosUartBsp_Read(uint8_t *data, size_t capacity, bool *overflowed) {
  uint32_t available;
  size_t copied = 0U;
  if (overflowed != 0) *overflowed = false;
  if ((data == 0) || (capacity == 0U)) return 0U;
  if (s_rx_restart_required) {
    s_rx_restart_required = false;
    (void)HAL_UART_AbortReceive(&huart3);
    s_last_dma_position = 0U;
    s_produced = s_consumed = 0U;
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_dma, sizeof(s_rx_dma));
    if (overflowed != 0) *overflowed = true;
  }
  available = s_produced - s_consumed;
  if (available > CAR_UART_RX_DMA_SIZE) {
    s_consumed = s_produced - CAR_UART_RX_DMA_SIZE;
    available = CAR_UART_RX_DMA_SIZE;
    ++s_overflow_count;
    if (overflowed != 0) *overflowed = true;
  }
  while ((copied < capacity) && (copied < available)) {
    data[copied++] = s_rx_dma[s_consumed % CAR_UART_RX_DMA_SIZE];
    ++s_consumed;
  }
  return copied;
}

bool RosUartBsp_WriteAsync(const uint8_t *data, size_t length) {
  /* TX 使用静态缓冲池，避免 DMA 未完成时引用临时栈数据。 */
  uint32_t primask;
  uint8_t *tx_data;
  if ((data == 0) || (length == 0U) ||
      (length > sizeof(s_tx_dma_pool[0].data))) return false;
  primask = __get_PRIMASK();
  __disable_irq();
  if (s_tx_busy) {
    if (primask == 0U) __enable_irq();
    return false;
  }
  s_tx_busy = true;
  if (primask == 0U) __enable_irq();
  tx_data = s_tx_dma_pool[s_tx_pool_index].data;
  memcpy(tx_data, data, length);
  if (HAL_UART_Transmit_DMA(&huart3, tx_data, (uint16_t)length) != HAL_OK) {
    s_tx_busy = false;
    return false;
  }
  s_tx_pool_index = (uint8_t)((s_tx_pool_index + 1U) % ROS_UART_TX_POOL_COUNT);
  return true;
}

void RosUartBsp_TxCompleteFromISR(void) {
  s_tx_busy = false;
  AppTasks_RosUartTxCompleteFromISR();
}

bool RosUartBsp_TxBusy(void) { return s_tx_busy; }
uint32_t RosUartBsp_RxOverflowCount(void) { return s_overflow_count; }

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
  if (huart->Instance == USART3) RosUartBsp_RxEventFromISR(size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART3) RosUartBsp_TxCompleteFromISR();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance != USART3) return;
  s_rx_restart_required = true;
  ++s_overflow_count;
  AppTasks_RosUartRxEventFromISR();
}
