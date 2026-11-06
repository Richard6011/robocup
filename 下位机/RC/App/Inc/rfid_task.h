#ifndef RFID_TASK_H
#define RFID_TASK_H

#include <stdint.h>

void RfidTask(void *argument);
/* 返回1表示已读到有效卡号，card_number输出Block 1中的卡号。 */
uint8_t RfidTask_GetLastCard(uint8_t *card_number);

#endif
