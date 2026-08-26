#ifndef KEY_DEBOUNCE_H
#define KEY_DEBOUNCE_H

#include "car_types.h"

typedef struct {
  bool stable_pressed;
  bool candidate_pressed;
  bool long_reported;
  uint32_t candidate_since_ms;
  uint32_t pressed_since_ms;
} KeyDebouncer;

void KeyDebouncer_Init(KeyDebouncer *key, bool initial_pressed, uint32_t now_ms);
bool KeyDebouncer_Update(KeyDebouncer *key, KeyId id, bool raw_pressed,
                         uint32_t now_ms, KeyEvent *event);

#endif
