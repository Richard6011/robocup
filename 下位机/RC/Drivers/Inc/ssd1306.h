#ifndef SSD1306_H
#define SSD1306_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SSD1306_WIDTH  128U
#define SSD1306_HEIGHT 64U

typedef struct {
  /* address is the 7-bit I2C address; a HAL adapter must shift it if required. */
  bool (*write)(uint8_t address, const uint8_t *data, size_t length,
                uint32_t timeout_ms);
  uint8_t address;
} Ssd1306Bus;

bool SSD1306_Init(const Ssd1306Bus *bus);
void SSD1306_Clear(void);
void SSD1306_SetPixel(uint8_t x, uint8_t y, bool on);
void SSD1306_DrawBar(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                     uint16_t value, uint16_t maximum);
bool SSD1306_Update(void);
bool SSD1306_IsReady(void);

#endif
