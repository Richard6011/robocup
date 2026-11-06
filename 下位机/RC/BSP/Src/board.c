/* 固定板级 GPIO 逻辑：LED 低电平有效，按键低电平表示按下。 */
#include "board.h"

#include "main.h"

void Board_LedSet(bool on) {
  HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void Board_LedToggle(void) {
  HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
}

bool Board_KeyK1Pressed(void) {
  return HAL_GPIO_ReadPin(K1_GPIO_Port, K1_Pin) == GPIO_PIN_RESET;
}

bool Board_KeyK2Pressed(void) {
  return HAL_GPIO_ReadPin(K2_GPIO_Port, K2_Pin) == GPIO_PIN_RESET;
}
