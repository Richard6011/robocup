#ifndef RFID_TASK_H
#define RFID_TASK_H

#include <stdint.h>

typedef struct {
  uint8_t uid[10];
  uint8_t uid_length;
  uint8_t atqa[2];
  uint8_t sak;
  uint8_t block1[16];
  uint8_t uid_valid;
  uint8_t block_valid;
  uint8_t card_present;
  uint8_t checkpoint_id;
  uint32_t timestamp_ms;
} RfidCardInfo;

typedef enum {
  RFID_TASK_STATE_STARTUP = 0,
  RFID_TASK_STATE_IDLE,
  RFID_TASK_STATE_WAIT_REQUEST,
  RFID_TASK_STATE_WAIT_AUTH,
  RFID_TASK_STATE_WAIT_READ,
  RFID_TASK_STATE_WAIT_HALT,
  RFID_TASK_STATE_CARD_PRESENT,
  RFID_TASK_STATE_RETRY_WAIT,
  RFID_TASK_STATE_ERROR
} RfidTaskState;

void RfidTask(void *argument);
uint8_t RfidTask_GetLastCard(RfidCardInfo *card);
RfidTaskState RfidTask_GetState(void);
uint32_t RfidTask_RxErrorCount(void);
uint32_t RfidTask_FrameErrorCount(void);

#endif
