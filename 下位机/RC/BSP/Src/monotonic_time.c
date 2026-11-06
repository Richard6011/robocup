#include "monotonic_time.h"

#include "stm32h7xx_hal.h"

extern TIM_HandleTypeDef htim6;

uint64_t MonotonicTime_NowUs(void) {
  static uint32_t previous_ms;
  static uint64_t epoch_ms;
  static uint64_t previous_us;
  uint32_t primask = __get_PRIMASK();
  uint32_t ms;
  uint32_t sub_us;
  uint64_t result;

  __disable_irq();
  ms = HAL_GetTick();
  sub_us = __HAL_TIM_GET_COUNTER(&htim6);
  if (ms < previous_ms) epoch_ms += (1ULL << 32U);
  previous_ms = ms;
  result = (epoch_ms + ms) * 1000ULL + (sub_us < 1000U ? sub_us : 999U);
  if (result < previous_us) result = previous_us;
  previous_us = result;
  if (primask == 0U) __enable_irq();
  return result;
}
