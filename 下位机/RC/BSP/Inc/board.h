#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>

void Board_LedSet(bool on);
void Board_LedToggle(void);
bool Board_KeyK1Pressed(void);
bool Board_KeyK2Pressed(void);

#endif
