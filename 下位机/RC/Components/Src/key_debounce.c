/* 按键消抖：连续稳定达到阈值后产生短按/长按事件。 */
#include "key_debounce.h"

#include "car_config.h"

void KeyDebouncer_Init(KeyDebouncer *key, bool initial_pressed, uint32_t now_ms) {
  if (key == 0) {
    return;
  }
  /* 三个电平字段从同一初值开始，避免上电瞬间产生伪边沿。 */
  key->stable_pressed = initial_pressed;
  key->candidate_pressed = initial_pressed;
  key->long_reported = false;
  key->candidate_since_ms = now_ms;
  key->pressed_since_ms = now_ms;
}

bool KeyDebouncer_Update(KeyDebouncer *key, KeyId id, bool raw_pressed,
                         uint32_t now_ms, KeyEvent *event) {
  if ((key == 0) || (event == 0)) {
    return false;
  }

  if (raw_pressed != key->candidate_pressed) {
    /* 原始电平变化只启动计时，必须持续稳定才确认。 */
    key->candidate_pressed = raw_pressed;
    key->candidate_since_ms = now_ms;
  }

  if ((key->candidate_pressed != key->stable_pressed) &&
      ((uint32_t)(now_ms - key->candidate_since_ms) >= CAR_KEY_DEBOUNCE_MS)) {
    /* 到达消抖时间后，把候选状态提交为稳定状态。 */
    key->stable_pressed = key->candidate_pressed;
    if (key->stable_pressed) {
      key->pressed_since_ms = now_ms;
      key->long_reported = false;
    } else if (!key->long_reported) {
      /* 释放时尚未报告长按，生成一次短按事件。 */
      event->key = id;
      event->type = KEY_EVENT_SHORT_PRESS;
      event->timestamp_ms = now_ms;
      return true;
    }
  }

  if (key->stable_pressed && !key->long_reported &&
      ((uint32_t)(now_ms - key->pressed_since_ms) >= CAR_KEY_LONG_PRESS_MS)) {
    /* 长按只上报一次，后续保持按下不会重复产生事件。 */
    key->long_reported = true;
    event->key = id;
    event->type = KEY_EVENT_LONG_PRESS;
    event->timestamp_ms = now_ms;
    return true;
  }

  return false;
}
