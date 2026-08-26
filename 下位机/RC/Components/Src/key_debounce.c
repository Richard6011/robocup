#include "key_debounce.h"

#include "car_config.h"

void KeyDebouncer_Init(KeyDebouncer *key, bool initial_pressed, uint32_t now_ms) {
  if (key == 0) {
    return;
  }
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
    key->candidate_pressed = raw_pressed;
    key->candidate_since_ms = now_ms;
  }

  if ((key->candidate_pressed != key->stable_pressed) &&
      ((uint32_t)(now_ms - key->candidate_since_ms) >= CAR_KEY_DEBOUNCE_MS)) {
    key->stable_pressed = key->candidate_pressed;
    if (key->stable_pressed) {
      key->pressed_since_ms = now_ms;
      key->long_reported = false;
    } else if (!key->long_reported) {
      event->key = id;
      event->type = KEY_EVENT_SHORT_PRESS;
      event->timestamp_ms = now_ms;
      return true;
    }
  }

  if (key->stable_pressed && !key->long_reported &&
      ((uint32_t)(now_ms - key->pressed_since_ms) >= CAR_KEY_LONG_PRESS_MS)) {
    key->long_reported = true;
    event->key = id;
    event->type = KEY_EVENT_LONG_PRESS;
    event->timestamp_ms = now_ms;
    return true;
  }

  return false;
}
