#include "ssd1306.h"

#include <string.h>

static const Ssd1306Bus *s_bus;
static uint8_t s_framebuffer[SSD1306_WIDTH * SSD1306_HEIGHT / 8U];
static bool s_ready;

static bool command(uint8_t value) {
  /* 控制命令包以 0x00 为控制字节，数据包则使用 0x40。 */
  uint8_t packet[2] = {0x00U, value};
  return (s_bus != 0) && (s_bus->write != 0) &&
         s_bus->write(s_bus->address, packet, sizeof(packet), 10U);
}

bool SSD1306_Init(const Ssd1306Bus *bus) {
  static const uint8_t init_commands[] = {
      0xAEU, 0x20U, 0x00U, 0xB0U, 0xC8U, 0x00U, 0x10U, 0x40U,
      0x81U, 0x7FU, 0xA1U, 0xA6U, 0xA8U, 0x3FU, 0xA4U, 0xD3U,
      0x00U, 0xD5U, 0x80U, 0xD9U, 0xF1U, 0xDAU, 0x12U, 0xDBU,
      0x40U, 0x8DU, 0x14U, 0xAFU};
  size_t i;

  s_bus = bus;
  s_ready = false;
  if ((s_bus == 0) || (s_bus->write == 0)) {
    return false;
  }
  /* 初始化命令按控制器 page addressing 模式配置 128x64 显示。 */
  for (i = 0U; i < sizeof(init_commands); ++i) {
    if (!command(init_commands[i])) {
      return false;
    }
  }
  SSD1306_Clear();
  s_ready = SSD1306_Update();
  return s_ready;
}

void SSD1306_Clear(void) {
  memset(s_framebuffer, 0, sizeof(s_framebuffer));
}

void SSD1306_SetPixel(uint8_t x, uint8_t y, bool on) {
  uint16_t index;
  uint8_t mask;

  if ((x >= SSD1306_WIDTH) || (y >= SSD1306_HEIGHT)) {
    return;
  }
  /* SSD1306 显存按 page 存储，每个字节垂直包含 8 个像素。 */
  index = (uint16_t)x + ((uint16_t)(y / 8U) * SSD1306_WIDTH);
  mask = (uint8_t)(1U << (y & 7U));
  if (on) {
    s_framebuffer[index] |= mask;
  } else {
    s_framebuffer[index] &= (uint8_t)~mask;
  }
}

void SSD1306_DrawBar(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                     uint16_t value, uint16_t maximum) {
  uint8_t filled;
  uint8_t dx;
  uint8_t dy;

  if ((width == 0U) || (height == 0U) || (maximum == 0U)) {
    return;
  }
  if (value > maximum) {
    value = maximum;
  }
  filled = (uint8_t)(((uint32_t)value * width) / maximum);
  for (dy = 0U; dy < height; ++dy) {
    for (dx = 0U; dx < width; ++dx) {
      SSD1306_SetPixel((uint8_t)(x + dx), (uint8_t)(y + dy), dx < filled);
    }
  }
}

bool SSD1306_Update(void) {
  uint8_t packet[1U + SSD1306_WIDTH];
  uint8_t page;

  if (!s_ready && ((s_bus == 0) || (s_bus->write == 0))) {
    return false;
  }
  packet[0] = 0x40U;
  /* 每个 page 先设置页号和列地址，再发送 128 字节显存数据。 */
  for (page = 0U; page < (SSD1306_HEIGHT / 8U); ++page) {
    if (!command((uint8_t)(0xB0U + page)) || !command(0x00U) || !command(0x10U)) {
      return false;
    }
    memcpy(&packet[1], &s_framebuffer[(uint16_t)page * SSD1306_WIDTH], SSD1306_WIDTH);
    if (!s_bus->write(s_bus->address, packet, sizeof(packet), 20U)) {
      return false;
    }
  }
  return true;
}

bool SSD1306_IsReady(void) {
  return s_ready;
}
