#ifndef RFID_TASK_H
#define RFID_TASK_H

#include <stdint.h>

typedef enum {
  RFID_TASK_STATE_STARTUP = 0,
  RFID_TASK_STATE_IDLE,
  RFID_TASK_STATE_WAIT_REQUEST,
  RFID_TASK_STATE_WAIT_AUTH,
  RFID_TASK_STATE_WAIT_READ,
  RFID_TASK_STATE_CARD_PRESENT,
  RFID_TASK_STATE_RETRY_WAIT,
  RFID_TASK_STATE_ERROR
} RfidTaskState;

void RfidTask(void *argument);
/* 返回1表示已读到有效卡号，card_number输出Block 1中的卡号。 */
uint8_t RfidTask_GetLastCard(uint8_t *card_number);
RfidTaskState RfidTask_GetState(void);
uint32_t RfidTask_RxErrorCount(void);
uint32_t RfidTask_FrameErrorCount(void);

#endif
