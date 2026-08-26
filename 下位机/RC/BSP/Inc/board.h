#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>

/* LED0 低电平点亮，函数参数使用逻辑“亮/灭”而不是 GPIO 电平。 */
void Board_LedSet(bool on);
/* 翻转 LED0，用于 heartbeat 活性指示。 */
void Board_LedToggle(void);
/* 读取 K1，返回 true 表示按下。 */
bool Board_KeyK1Pressed(void);
/* 读取 K2，返回 true 表示按下。 */
bool Board_KeyK2Pressed(void);

#endif
