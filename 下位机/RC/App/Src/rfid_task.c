#include "rfid_task.h"

#include <string.h>

#include "cmsis_os2.h"
#include "monotonic_time.h"
#include "rfid_protocol.h"
#include "rfid_uart_bsp.h"

#define RFID_TASK_POLL_PERIOD_MS 200U
#define RFID_TASK_RESPONSE_TIMEOUT_MS 100U
#define RFID_TASK_READ_PERIOD_MS 5U

typedef enum {
  RFID_STATE_IDLE = 0,
  RFID_STATE_WAIT_REQUEST,
  RFID_STATE_WAIT_AUTH,
  RFID_STATE_WAIT_READ
} RfidTaskState;

static RfidCardInfo s_last_card;
static volatile uint32_t s_rx_error_count;
static volatile uint32_t s_frame_error_count;

static uint32_t now_ms(void) {
  return (uint32_t)(MonotonicTime_NowUs() / 1000ULL);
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
  const uint8_t find_mode = 0x26U;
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

static void remember_uid(const RfidTypeAUid *uid) {
  uint32_t lock_state;
  if (uid == 0) return;
  lock_state = osKernelLock();
  memcpy(s_last_card.uid, uid->uid, uid->uid_length);
  s_last_card.uid_length = uid->uid_length;
  s_last_card.atqa[0] = uid->atqa[0];
  s_last_card.atqa[1] = uid->atqa[1];
  s_last_card.sak = uid->sak;
  s_last_card.uid_valid = 1U;
  s_last_card.block_valid = 0U;
  s_last_card.checkpoint_id = 0U;
  s_last_card.timestamp_ms = now_ms();
  (void)osKernelRestoreLock(lock_state);
}

static void remember_block(const uint8_t block[16]) {
  uint32_t lock_state;
  uint8_t checkpoint_id = block[0];
  if (checkpoint_id > 12U) checkpoint_id = 0U;
  lock_state = osKernelLock();
  memcpy(s_last_card.block1, block, 16U);
  s_last_card.block_valid = 1U;
  s_last_card.checkpoint_id = checkpoint_id;
  s_last_card.timestamp_ms = now_ms();
  (void)osKernelRestoreLock(lock_state);
}

static void handle_frame(const RfidProtocolFrame *frame, RfidTaskState *state,
                         uint8_t *pending_index, uint8_t *next_index,
                         uint32_t *deadline_ms) {
  RfidTypeAUid uid;
  uint8_t block[16];

  if ((frame == 0) || (state == 0) || (next_index == 0) ||
      (pending_index == 0) || (deadline_ms == 0) ||
      (frame->index != *pending_index))
    return;

  if (*state == RFID_STATE_WAIT_REQUEST) {
    if (RfidProtocol_DecodeTypeAUid(frame, &uid)) {
      remember_uid(&uid);
      *pending_index = (*next_index)++;
      if (send_auth(*pending_index) != 0U) {
        *state = RFID_STATE_WAIT_AUTH;
        *deadline_ms = now_ms() + RFID_TASK_RESPONSE_TIMEOUT_MS;
      } else {
        *state = RFID_STATE_IDLE;
      }
    } else if (frame->command == RFID_PROTOCOL_CMD_REQUEST_TYPEA) {
      *state = RFID_STATE_IDLE;
    }
  } else if (*state == RFID_STATE_WAIT_AUTH) {
    if ((frame->command == RFID_PROTOCOL_CMD_AUTHEN_CLASS) &&
        (frame->status == 0U)) {
      *pending_index = (*next_index)++;
      if (send_read_block(*pending_index) != 0U) {
        *state = RFID_STATE_WAIT_READ;
        *deadline_ms = now_ms() + RFID_TASK_RESPONSE_TIMEOUT_MS;
      } else {
        *state = RFID_STATE_IDLE;
      }
    } else if (frame->command == RFID_PROTOCOL_CMD_AUTHEN_CLASS) {
      *state = RFID_STATE_IDLE;
    }
  } else if (*state == RFID_STATE_WAIT_READ) {
    if (RfidProtocol_DecodeClassicBlock(frame, block)) remember_block(block);
    if (frame->command == RFID_PROTOCOL_CMD_READ_CLASS)
      *state = RFID_STATE_IDLE;
  }
}

void RfidTask(void *argument) {
  RfidProtocolParser parser;
  RfidProtocolFrame frame;
  uint8_t bytes[64];
  uint8_t next_index = 0U;
  uint8_t pending_index = 0U;
  RfidTaskState state = RFID_STATE_IDLE;
  uint32_t next_poll = 0U;
  uint32_t deadline_ms = 0U;
  (void)argument;

  memset(&s_last_card, 0, sizeof(s_last_card));
  RfidProtocolParser_Init(&parser);
  if (RfidUartBsp_Start() == 0U) {
    for (;;) (void)osDelay(1000U);
  }

  for (;;) {
    size_t length;
    size_t i;
    uint8_t overflowed;
    RfidProtocolParseResult parse_result;
    uint32_t now = now_ms();

    do {
      length = RfidUartBsp_Read(bytes, sizeof(bytes), &overflowed);
      if (overflowed != 0U) ++s_rx_error_count;
      for (i = 0U; i < length; ++i) {
        parse_result = RfidProtocolParser_ProcessByte(&parser, bytes[i],
                                                      &frame);
        if (parse_result == RFID_PROTOCOL_PARSE_FRAME) {
          handle_frame(&frame, &state, &pending_index, &next_index,
                       &deadline_ms);
        } else if (parse_result == RFID_PROTOCOL_PARSE_ERROR) {
          ++s_frame_error_count;
        }
      }
    } while (length != 0U);

    now = now_ms();
    if ((state != RFID_STATE_IDLE) &&
        ((int32_t)(now - deadline_ms) >= 0))
      state = RFID_STATE_IDLE;

    if ((state == RFID_STATE_IDLE) &&
        ((int32_t)(now - next_poll) >= 0)) {
      pending_index = next_index++;
      if (send_request(pending_index) != 0U) {
        state = RFID_STATE_WAIT_REQUEST;
        deadline_ms = now + RFID_TASK_RESPONSE_TIMEOUT_MS;
      } else {
        state = RFID_STATE_IDLE;
      }
      next_poll = now + RFID_TASK_POLL_PERIOD_MS;
    }
    (void)osDelay(RFID_TASK_READ_PERIOD_MS);
  }
}

uint8_t RfidTask_GetLastCard(RfidCardInfo *card) {
  uint32_t lock_state;
  if (card == 0) return 0U;
  lock_state = osKernelLock();
  memcpy(card, &s_last_card, sizeof(*card));
  (void)osKernelRestoreLock(lock_state);
  return card->uid_valid;
}

uint32_t RfidTask_RxErrorCount(void) { return s_rx_error_count; }
uint32_t RfidTask_FrameErrorCount(void) { return s_frame_error_count; }
