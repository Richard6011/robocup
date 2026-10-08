/* Host-only RFID task tests: simulated UART5 replies and USART3 text output. */
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "monotonic_time.h"
#include "rfid_debug_uart_bsp.h"
#include "rfid_protocol.h"
#include "rfid_task.h"
#include "rfid_uart_bsp.h"

typedef enum {
  MOCK_NO_CARD,
  MOCK_CARD,
  MOCK_AUTH_FAILURE,
  MOCK_CARD_REMOVED,
  MOCK_START_FAILURE
} MockScenario;

static jmp_buf s_task_exit;
static MockScenario s_scenario;
static uint64_t s_time_ms;
static uint64_t s_start_ms;
static uint32_t s_duration_ms;
static uint8_t s_uid_length;
static uint8_t s_rx[RFID_PROTOCOL_MAX_FRAME_SIZE];
static size_t s_rx_length;
static char s_output[4096];
static size_t s_output_length;
static bool s_kernel_locked;
static bool s_debug_started;

uint64_t MonotonicTime_NowUs(void) { return s_time_ms * 1000ULL; }

int32_t osKernelLock(void) {
  int32_t previous = s_kernel_locked ? 1 : 0;
  s_kernel_locked = true;
  return previous;
}

int32_t osKernelRestoreLock(int32_t lock) {
  s_kernel_locked = lock != 0;
  return 0;
}

osStatus_t osDelay(uint32_t ticks) {
  assert(!s_kernel_locked);
  s_time_ms += ticks;
  if ((s_time_ms - s_start_ms) >= s_duration_ms)
    longjmp(s_task_exit, 1);
  return osOK;
}

void RfidDebugUart_Start(void) { s_debug_started = true; }

void RfidDebugUart_Write(const char *text, size_t length) {
  assert(s_debug_started && !s_kernel_locked);
  assert((text != NULL) && (length != 0U));
  assert(s_output_length + length < sizeof(s_output));
  memcpy(&s_output[s_output_length], text, length);
  s_output_length += length;
  s_output[s_output_length] = '\0';
}

uint8_t RfidUartBsp_Start(void) {
  return s_scenario == MOCK_START_FAILURE ? 0U : 1U;
}

size_t RfidUartBsp_Read(uint8_t *data, size_t capacity, uint8_t *overflowed) {
  size_t length = s_rx_length < capacity ? s_rx_length : capacity;
  *overflowed = 0U;
  memcpy(data, s_rx, length);
  s_rx_length -= length;
  memmove(s_rx, &s_rx[length], s_rx_length);
  return length;
}

static void queue_response(uint8_t index, uint16_t command, uint8_t status,
                           const uint8_t *data, uint8_t data_length) {
  size_t length = 10U + data_length;
  uint8_t checksum = 0U;
  assert(s_rx_length == 0U && length <= sizeof(s_rx));
  s_rx[0] = RFID_PROTOCOL_STX;
  s_rx[1] = index;
  s_rx[2] = 0U;
  s_rx[3] = (uint8_t)(5U + data_length);
  s_rx[4] = s_rx[5] = 0U;
  s_rx[6] = (uint8_t)(command >> 8U);
  s_rx[7] = (uint8_t)command;
  s_rx[8] = status;
  if (data_length != 0U) memcpy(&s_rx[9], data, data_length);
  for (size_t i = 1U; i + 1U < length; ++i) checksum ^= s_rx[i];
  s_rx[length - 1U] = checksum;
  s_rx_length = length;
}

uint8_t RfidUartBsp_Write(const uint8_t *data, size_t length,
                         uint32_t timeout_ms) {
  uint16_t command;
  uint8_t payload[16] = {0U};
  bool absent = s_scenario == MOCK_NO_CARD ||
      (s_scenario == MOCK_CARD_REMOVED && s_time_ms - s_start_ms >= 700U);
  assert(length >= 9U && data[0] == RFID_PROTOCOL_STX);
  assert(timeout_ms == 20U);
  command = ((uint16_t)data[6] << 8U) | data[7];
  if (command == RFID_PROTOCOL_CMD_REQUEST_TYPEA) {
    assert(length == 10U && data[8] == 0x26U);
    if (absent) {
      queue_response(data[1], command, 1U, NULL, 0U);
    } else {
      payload[0] = 0x04U;
      payload[2] = 0x08U;
      for (uint8_t i = 0U; i < s_uid_length; ++i) payload[3U + i] = i;
      queue_response(data[1], command, 0U, payload, s_uid_length + 3U);
    }
  } else if (command == RFID_PROTOCOL_CMD_AUTHEN_CLASS) {
    assert(length == 17U && data[8] == RFID_PROTOCOL_AUTH_KEY_A);
    assert(data[9] == RFID_PROTOCOL_SECTOR_0);
    queue_response(data[1], command,
                   s_scenario == MOCK_AUTH_FAILURE ? 1U : 0U, NULL, 0U);
  } else {
    assert(command == RFID_PROTOCOL_CMD_READ_CLASS);
    assert(length == 10U && data[8] == RFID_PROTOCOL_BLOCK_1);
    payload[0] = 12U;
    queue_response(data[1], command, 0U, payload, sizeof(payload));
  }
  return 1U;
}

static void run_task(MockScenario scenario, uint8_t uid_length,
                     uint64_t start_ms, uint32_t duration_ms) {
  s_scenario = scenario;
  s_uid_length = uid_length;
  s_time_ms = s_start_ms = start_ms;
  s_duration_ms = duration_ms;
  s_rx_length = s_output_length = 0U;
  s_output[0] = '\0';
  s_kernel_locked = s_debug_started = false;
  if (setjmp(s_task_exit) == 0) RfidTask(NULL);
  assert(!s_kernel_locked && s_debug_started);
}

int main(void) {
  uint8_t card_number;
  run_task(MOCK_NO_CARD, 4U, 100U, 1200U);
  assert(strcmp(s_output, "RFID READY\r\nNO CARD\r\nNO CARD\r\n") == 0);
  assert(RfidTask_GetLastCard(&card_number) == 0U && card_number == 0U);

  run_task(MOCK_CARD, 4U, 100U, 1200U);
  assert(strcmp(s_output, "RFID READY\r\n"
      "CARD UID=00:01:02:03 DATA=12\r\n"
      "CARD UID=00:01:02:03 DATA=12\r\n") == 0);
  assert(RfidTask_GetLastCard(&card_number) == 1U && card_number == 12U);

  run_task(MOCK_AUTH_FAILURE, 7U, 100U, 1200U);
  assert(strstr(s_output, "CARD UID=00:01:02:03:04:05:06 DATA=WAIT\r\n"));
  assert(strstr(s_output, "DATA=12") == NULL);

  run_task(MOCK_CARD, 10U, UINT32_MAX - 300ULL, 1200U);
  assert(strstr(s_output,
      "CARD UID=00:01:02:03:04:05:06:07:08:09 DATA=12\r\n"));

  run_task(MOCK_CARD_REMOVED, 4U, 100U, 2400U);
  assert(strstr(s_output, "DATA=12\r\n"));
  assert(strstr(s_output, "NO CARD\r\n"));
  assert(RfidTask_GetLastCard(&card_number) == 0U && card_number == 0U);

  run_task(MOCK_START_FAILURE, 4U, 100U, 1200U);
  assert(strcmp(s_output, "RFID READY\r\nNO DATA\r\n") == 0);
  puts("RFID debug: startup/no-card/UID4-7-10/data-wait/removal/timer-wrap PASS");
  return 0;
}
