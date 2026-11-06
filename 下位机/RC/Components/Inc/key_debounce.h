/* 按键消抖和短按/长按事件生成器。 */
#ifndef KEY_DEBOUNCE_H
#define KEY_DEBOUNCE_H

#include "car_types.h"

typedef struct {
  bool stable_pressed;           /* 已确认的稳定电平。 */
  bool candidate_pressed;        /* 当前正在观察的候选电平。 */
  bool long_reported;            /* 本次按下是否已发出长按事件。 */
  uint32_t candidate_since_ms;   /* 候选电平开始持续的时间。 */
  uint32_t pressed_since_ms;     /* 稳定确认按下的时间。 */
} KeyDebouncer;

/* 设置初始状态，避免启动时把已按下按键误判成新事件。 */
void KeyDebouncer_Init(KeyDebouncer *key, bool initial_pressed, uint32_t now_ms);
/* 输入原始电平；返回 true 表示 event 中生成了一次新事件。 */
bool KeyDebouncer_Update(KeyDebouncer *key, KeyId id, bool raw_pressed,
                         uint32_t now_ms, KeyEvent *event);

#endif
