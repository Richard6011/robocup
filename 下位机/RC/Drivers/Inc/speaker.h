/* UART4 语音模块驱动。 */
#ifndef SPEAKER_H
#define SPEAKER_H

#include <stdbool.h>
#include <stdint.h>

/* 语音模块中预先录制的到达提示音编号。枚举值必须与音频文件编号一致。 */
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
  ARRIVE_12 = 12
} Audioname_t;

/*
 * 请求语音模块播放指定音频。
 * 成功发送完整帧返回 true；参数越界、UART忙或HAL发送失败返回 false。
 * 帧格式：AA 07 02 ID_H ID_L SUM8。
 */
bool Speaker_Speak(Audioname_t audioname);

#endif /* SPEAKER_H */
