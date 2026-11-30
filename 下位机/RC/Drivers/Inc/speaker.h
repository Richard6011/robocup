/* UART4 语音模块驱动。 */
#ifndef SPEAKER_H
#define SPEAKER_H

#include <stdbool.h>
#include <stdint.h>

/* 语音模块中预先录制的音频编号。枚举值必须与音频文件编号一致。 */
typedef enum {
  ARRIVE_1 = 1,
  ARRIVE_2 = 2,
  ARRIVE_3 = 3,
  ARRIVE_4 = 4,
  ARRIVE_5 = 5,
  ARRIVE_6 = 6,
  ARRIVE_7 = 7,
  ARRIVE_8 = 8,
  ARRIVE_9 = 9,
  ARRIVE_10 = 10,
  ARRIVE_11 = 11,
  ARRIVE_12 = 12,
  /* 13～22号音频：嫌疑人1～10。 */
  SUSPECT_1 = 13,
  SUSPECT_2 = 14,
  SUSPECT_3 = 15,
  SUSPECT_4 = 16,
  SUSPECT_5 = 17,
  SUSPECT_6 = 18,
  SUSPECT_7 = 19,
  SUSPECT_8 = 20,
  SUSPECT_9 = 21,
  SUSPECT_10 = 22,
  /* 23～32号音频：物品1～10。 */
  ITEM_1 = 23,
  ITEM_2 = 24,
  ITEM_3 = 25,
  ITEM_4 = 26,
  ITEM_5 = 27,
  ITEM_6 = 28,
  ITEM_7 = 29,
  ITEM_8 = 30,
  ITEM_9 = 31,
  ITEM_10 = 32
} Audioname_t;

/*
 * 请求语音模块播放指定音频。
 * 成功发送完整帧返回 true；参数越界、UART忙或HAL发送失败返回 false。
 * 帧格式：AA 07 02 ID_H ID_L SUM8。
 */
bool Speaker_Speak(Audioname_t audioname);

#endif /* SPEAKER_H */
