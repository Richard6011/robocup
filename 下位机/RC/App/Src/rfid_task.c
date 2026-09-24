#include "rfid_task.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "monotonic_time.h"
#include "rfid_debug_uart_bsp.h"
#include "rfid_protocol.h"
#include "rfid_uart_bsp.h"

#define RFID_TASK_POLL_PERIOD_MS 200U
#define RFID_TASK_RESPONSE_TIMEOUT_MS 100U
#define RFID_TASK_RETRY_PERIOD_MS 100U
#define RFID_TASK_ERROR_RETRY_MS 1000U
#define RFID_TASK_READ_PERIOD_MS 5U
#define RFID_TASK_STATUS_PERIOD_MS 500U
#define RFID_TASK_CARD_LOST_TIMEOUT_MS 1200U
#define RFID_TASK_MAX_RETRIES 3U

static RfidCardInfo s_last_card;
static volatile RfidTaskState s_state = RFID_TASK_STATE_STARTUP;
static volatile uint32_t s_rx_error_count;
static volatile uint32_t s_frame_error_count;

static uint32_t now_ms(void) {
  return (uint32_t)(MonotonicTime_NowUs() / 1000ULL);
}

static void debug_write(const char *format, ...) {
  char text[160];
  va_list args;
  int length;

  va_start(args, format);
  length = vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  if (length <= 0) return;
  if ((size_t)length >= sizeof(text)) length = (int)sizeof(text) - 1;
  RfidDebugUart_Write(text, (size_t)length);
}

static void set_state(RfidTaskState *state, RfidTaskState next) {
  if ((state == 0) || (*state == next)) return;
  *state = next;
  s_state = next;
}

static uint8_t send_command(uint8_t index, uint16_t command,
                            const uint8_t *data, uint8_t data_length) {
  uint8_t frame[RFID_PROTOCOL_MAX_FRAME_SIZE];
  size_t frame_length;

  if (!RfidProtocol_BuildCommand(index, RFID_PROTOCOL_DEVICE, command, data,
                                 data_length, frame, sizeof(frame),
                                 &frame_length))
    return 0U;
  return RfidUartBsp_Write(frame, frame_length, 20U);
}

static uint8_t send_request(uint8_t index) {
  /* 官方连续读卡例程传入_mode=0，对应读卡器协议的0x26。 */
  const uint8_t find_mode = 0x26U;
  (void)index;
  return send_command(index, RFID_PROTOCOL_CMD_REQUEST_TYPEA, &find_mode, 1U);
}

static uint8_t send_auth(uint8_t index) {
  const uint8_t auth_data[8] = {
      RFID_PROTOCOL_AUTH_KEY_A, RFID_PROTOCOL_SECTOR_0,
      0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
  return send_command(index, RFID_PROTOCOL_CMD_AUTHEN_CLASS, auth_data,
                      sizeof(auth_data));
}

static uint8_t send_read_block(uint8_t index) {
  const uint8_t block = RFID_PROTOCOL_BLOCK_1;
  return send_command(index, RFID_PROTOCOL_CMD_READ_CLASS, &block, 1U);
}

static uint8_t send_halt(uint8_t index) {
  /* 读卡完成后主动结束当前卡片会话，下一轮寻卡才能稳定重新开始。 */
  return send_command(index, RFID_PROTOCOL_CMD_HALT, 0, 0U);
}

static void finish_halt(RfidTaskState *state, uint32_t *next_poll) {
  if ((state == 0) || (next_poll == 0)) return;
  *next_poll = now_ms() + RFID_TASK_POLL_PERIOD_MS;
  set_state(state, RFID_TASK_STATE_CARD_PRESENT);
}

static void remember_uid(const RfidTypeAUid *uid) {
  int32_t lock_state;
  uint8_t was_present;
  uint8_t changed;

  if (uid == 0) return;
  lock_state = osKernelLock();
  was_present = s_last_card.card_present;
  changed = (!was_present) || (s_last_card.uid_length != uid->uid_length) ||
            (memcmp(s_last_card.uid, uid->uid, uid->uid_length) != 0);
  memcpy(s_last_card.uid, uid->uid, uid->uid_length);
  s_last_card.uid_length = uid->uid_length;
  s_last_card.atqa[0] = uid->atqa[0];
  s_last_card.atqa[1] = uid->atqa[1];
  s_last_card.sak = uid->sak;
  s_last_card.uid_valid = 1U;
  s_last_card.card_present = 1U;
  if (changed != 0U) {
    s_last_card.block_valid = 0U;
    s_last_card.checkpoint_id = 0U;
  }
  s_last_card.timestamp_ms = now_ms();
  (void)osKernelRestoreLock(lock_state);
}

static void remember_block(const uint8_t block[16]) {
  int32_t lock_state;
  uint8_t checkpoint_id;

  if (block == 0) return;
  checkpoint_id = (block[0] <= 12U) ? block[0] : 0U;
  lock_state = osKernelLock();
  memcpy(s_last_card.block1, block, 16U);
  s_last_card.block_valid = 1U;
  s_last_card.card_present = 1U;
  s_last_card.checkpoint_id = checkpoint_id;
  s_last_card.timestamp_ms = now_ms();
  (void)osKernelRestoreLock(lock_state);
}

static void update_card_absence(void) {
  uint32_t current = now_ms();
  int32_t lock_state = osKernelLock();
  if ((s_last_card.card_present != 0U) &&
      ((uint32_t)(current - s_last_card.timestamp_ms) >=
       RFID_TASK_CARD_LOST_TIMEOUT_MS)) {
    s_last_card.card_present = 0U;
    s_last_card.block_valid = 0U;
    s_last_card.checkpoint_id = 0U;
  }
  (void)osKernelRestoreLock(lock_state);
}

static void report_card_status(void) {
  RfidCardInfo card;
  int32_t lock_state;

  lock_state = osKernelLock();
  memcpy(&card, &s_last_card, sizeof(card));
  (void)osKernelRestoreLock(lock_state);
  if ((card.card_present == 0U) || (card.uid_valid == 0U)) {
    debug_write("NO CARD\r\n");
    return;
  }

  debug_write("CARD UID=");
  for (uint8_t i = 0U; i < card.uid_length; ++i)
    debug_write("%02X%s", (unsigned)card.uid[i],
                (i + 1U == card.uid_length) ? "" : ":");
  if (card.block_valid != 0U)
    debug_write(" DATA=%u\r\n", (unsigned)card.checkpoint_id);
  else
    debug_write(" DATA=WAIT\r\n");
}

static void schedule_retry(RfidTaskState *state, uint32_t *deadline_ms,
                           uint8_t *retry_count, const char *reason) {
  if ((state == 0) || (deadline_ms == 0) || (retry_count == 0)) return;
  ++(*retry_count);
  (void)reason;
  if (*retry_count >= RFID_TASK_MAX_RETRIES) {
    *deadline_ms = now_ms() + RFID_TASK_ERROR_RETRY_MS;
    set_state(state, RFID_TASK_STATE_ERROR);
  } else {
    *deadline_ms = now_ms() + RFID_TASK_RETRY_PERIOD_MS;
    set_state(state, RFID_TASK_STATE_RETRY_WAIT);
  }
}

static void handle_request_frame(const RfidProtocolFrame *frame,
                                 RfidTaskState *state, uint8_t *pending_index,
                                 uint8_t *next_index, uint32_t *deadline_ms,
                                 uint32_t *next_poll, uint8_t *retry_count) {
  RfidTypeAUid uid;
  uint32_t now;

  if (frame->command != RFID_PROTOCOL_CMD_REQUEST_TYPEA) return;
  if (RfidProtocol_DecodeTypeAUid(frame, &uid)) {
    remember_uid(&uid);
    *retry_count = 0U;
    *pending_index = (*next_index)++;
    if (send_auth(*pending_index) != 0U) {
      *deadline_ms = now_ms() + RFID_TASK_RESPONSE_TIMEOUT_MS;
      set_state(state, RFID_TASK_STATE_WAIT_AUTH);
    } else {
      schedule_retry(state, deadline_ms, retry_count, "AUTH_SEND");
    }
    return;
  }

  now = now_ms();
  update_card_absence();
  *retry_count = 0U;
  *next_poll = now + RFID_TASK_POLL_PERIOD_MS;
  set_state(state, RFID_TASK_STATE_IDLE);
}

static void handle_frame(const RfidProtocolFrame *frame, RfidTaskState *state,
                         uint8_t *pending_index, uint8_t *next_index,
                         uint32_t *deadline_ms, uint32_t *next_poll,
                         uint8_t *retry_count) {
  uint8_t block[16];

  if ((frame == 0) || (state == 0) || (next_index == 0U) ||
      (pending_index == 0U) || (deadline_ms == 0) || (next_poll == 0) ||
      (retry_count == 0))
    return;
  if (frame->index != *pending_index) return;

  if (*state == RFID_TASK_STATE_WAIT_REQUEST) {
    handle_request_frame(frame, state, pending_index, next_index, deadline_ms,
                         next_poll, retry_count);
  } else if (*state == RFID_TASK_STATE_WAIT_AUTH) {
    if (frame->command != RFID_PROTOCOL_CMD_AUTHEN_CLASS) return;
    if (frame->status == 0U) {
      *retry_count = 0U;
      *pending_index = (*next_index)++;
      if (send_read_block(*pending_index) != 0U) {
        *deadline_ms = now_ms() + RFID_TASK_RESPONSE_TIMEOUT_MS;
        set_state(state, RFID_TASK_STATE_WAIT_READ);
      } else {
        schedule_retry(state, deadline_ms, retry_count, "READ_SEND");
      }
    } else {
      schedule_retry(state, deadline_ms, retry_count, "AUTH_RESPONSE");
    }
  } else if (*state == RFID_TASK_STATE_WAIT_READ) {
    if (frame->command != RFID_PROTOCOL_CMD_READ_CLASS) return;
    if ((frame->status == 0U) &&
        RfidProtocol_DecodeClassicBlock(frame, block)) {
      remember_block(block);
      *retry_count = 0U;
      *pending_index = (*next_index)++;
      if (send_halt(*pending_index) != 0U) {
        *deadline_ms = now_ms() + RFID_TASK_RESPONSE_TIMEOUT_MS;
        set_state(state, RFID_TASK_STATE_WAIT_HALT);
      } else {
        finish_halt(state, next_poll);
      }
    } else {
      schedule_retry(state, deadline_ms, retry_count, "READ_RESPONSE");
    }
  } else if (*state == RFID_TASK_STATE_WAIT_HALT) {
    if (frame->command == RFID_PROTOCOL_CMD_HALT)
      finish_halt(state, next_poll);
  }
}

void RfidTask(void *argument) {
  RfidProtocolParser parser;
  RfidProtocolFrame frame;
  uint8_t bytes[64];
  uint8_t next_index = 0U;
  uint8_t pending_index = 0U;
  uint8_t retry_count = 0U;
  RfidTaskState state = RFID_TASK_STATE_STARTUP;
  uint32_t next_poll = 0U;
  uint32_t next_status = 0U;
  uint32_t deadline_ms = 0U;
  (void)argument;

  memset(&s_last_card, 0, sizeof(s_last_card));
  RfidDebugUart_Start();
  debug_write("RFID READY\r\n");
  RfidProtocolParser_Init(&parser);
  if (RfidUartBsp_Start() == 0U) {
    debug_write("NO DATA\r\n");
    s_state = RFID_TASK_STATE_ERROR;
    for (;;) (void)osDelay(1000U);
  }

  set_state(&state, RFID_TASK_STATE_IDLE);
  next_status = now_ms() + RFID_TASK_STATUS_PERIOD_MS;
  for (;;) {
    size_t length;
    size_t i;
    uint8_t overflowed;
    RfidProtocolParseResult parse_result;
    uint32_t now;

    do {
      length = RfidUartBsp_Read(bytes, sizeof(bytes), &overflowed);
      if (overflowed != 0U) {
        ++s_rx_error_count;
        schedule_retry(&state, &deadline_ms, &retry_count, "RX_OVERFLOW");
      }
      for (i = 0U; i < length; ++i) {
        parse_result = RfidProtocolParser_ProcessByte(&parser, bytes[i],
                                                      &frame);
        if (parse_result == RFID_PROTOCOL_PARSE_FRAME) {
          handle_frame(&frame, &state, &pending_index, &next_index,
                       &deadline_ms, &next_poll, &retry_count);
        } else if (parse_result == RFID_PROTOCOL_PARSE_ERROR) {
          ++s_frame_error_count;
          schedule_retry(&state, &deadline_ms, &retry_count, "FRAME");
        }
      }
    } while (length != 0U);

    now = now_ms();
    if (((state == RFID_TASK_STATE_WAIT_REQUEST) ||
         (state == RFID_TASK_STATE_WAIT_AUTH) ||
         (state == RFID_TASK_STATE_WAIT_READ) ||
         (state == RFID_TASK_STATE_WAIT_HALT)) &&
        ((int32_t)(now - deadline_ms) >= 0)) {
      if (state == RFID_TASK_STATE_WAIT_REQUEST) {
        update_card_absence();
        schedule_retry(&state, &deadline_ms, &retry_count, "TIMEOUT");
      } else if (state == RFID_TASK_STATE_WAIT_HALT) {
        /* 读卡已成功，Halt无响应时也要继续轮询，避免卡状态机被卡死。 */
        finish_halt(&state, &next_poll);
      } else {
        schedule_retry(&state, &deadline_ms, &retry_count, "TIMEOUT");
      }
    }
    if (((state == RFID_TASK_STATE_RETRY_WAIT) ||
         (state == RFID_TASK_STATE_ERROR)) &&
        ((int32_t)(now - deadline_ms) >= 0)) {
      retry_count = 0U;
      next_poll = now;
      set_state(&state, RFID_TASK_STATE_IDLE);
    }
    if (((state == RFID_TASK_STATE_IDLE) ||
         (state == RFID_TASK_STATE_CARD_PRESENT)) &&
        ((int32_t)(now - next_poll) >= 0)) {
      pending_index = next_index++;
      if (send_request(pending_index) != 0U) {
        deadline_ms = now + RFID_TASK_RESPONSE_TIMEOUT_MS;
        set_state(&state, RFID_TASK_STATE_WAIT_REQUEST);
      } else {
        schedule_retry(&state, &deadline_ms, &retry_count, "REQUEST_SEND");
      }
      next_poll = now + RFID_TASK_POLL_PERIOD_MS;
    }
    if ((int32_t)(now - next_status) >= 0) {
      report_card_status();
      next_status = now + RFID_TASK_STATUS_PERIOD_MS;
    }
    (void)osDelay(RFID_TASK_READ_PERIOD_MS);
  }
}

uint8_t RfidTask_GetLastCard(RfidCardInfo *card) {
  int32_t lock_state;
  if (card == 0) return 0U;
  lock_state = osKernelLock();
  memcpy(card, &s_last_card, sizeof(*card));
  (void)osKernelRestoreLock(lock_state);
  return card->uid_valid;
}

RfidTaskState RfidTask_GetState(void) { return s_state; }

uint32_t RfidTask_RxErrorCount(void) { return s_rx_error_count; }
uint32_t RfidTask_FrameErrorCount(void) { return s_frame_error_count; }
