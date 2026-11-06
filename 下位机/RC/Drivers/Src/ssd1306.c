#include "ssd1306.h"

#include <string.h>

static const Ssd1306Bus *s_bus;
static uint8_t s_framebuffer[SSD1306_WIDTH * SSD1306_HEIGHT / 8U];
static uint8_t s_page_packet[1U + SSD1306_WIDTH];
static bool s_ready;
static uint32_t s_communication_errors;

typedef struct {
  uint8_t character;
  uint8_t columns[5];
} Ssd1306Glyph;

static const Ssd1306Glyph s_font5x7[] = {
    {' ', {0x00U, 0x00U, 0x00U, 0x00U, 0x00U}},
    {'+', {0x08U, 0x08U, 0x3EU, 0x08U, 0x08U}},
    {'-', {0x08U, 0x08U, 0x08U, 0x08U, 0x08U}},
    {'.', {0x00U, 0x60U, 0x60U, 0x00U, 0x00U}},
    {'/', {0x20U, 0x10U, 0x08U, 0x04U, 0x02U}},
    {'0', {0x3EU, 0x51U, 0x49U, 0x45U, 0x3EU}},
    {'1', {0x00U, 0x42U, 0x7FU, 0x40U, 0x00U}},
    {'2', {0x42U, 0x61U, 0x51U, 0x49U, 0x46U}},
    {'3', {0x21U, 0x41U, 0x45U, 0x4BU, 0x31U}},
    {'4', {0x18U, 0x14U, 0x12U, 0x7FU, 0x10U}},
    {'5', {0x27U, 0x45U, 0x45U, 0x45U, 0x39U}},
    {'6', {0x3CU, 0x4AU, 0x49U, 0x49U, 0x30U}},
    {'7', {0x01U, 0x71U, 0x09U, 0x05U, 0x03U}},
    {'8', {0x36U, 0x49U, 0x49U, 0x49U, 0x36U}},
    {'9', {0x06U, 0x49U, 0x49U, 0x29U, 0x1EU}},
    {'?', {0x02U, 0x01U, 0x51U, 0x09U, 0x06U}},
    {'A', {0x7EU, 0x11U, 0x11U, 0x11U, 0x7EU}},
    {'D', {0x7FU, 0x41U, 0x41U, 0x22U, 0x1CU}},
    {'G', {0x3EU, 0x41U, 0x49U, 0x49U, 0x7AU}},
    {'L', {0x7FU, 0x40U, 0x40U, 0x40U, 0x40U}},
    {'M', {0x7FU, 0x02U, 0x0CU, 0x02U, 0x7FU}},
    {'R', {0x7FU, 0x09U, 0x19U, 0x29U, 0x46U}},
    {'S', {0x46U, 0x49U, 0x49U, 0x49U, 0x31U}},
    {'W', {0x7FU, 0x20U, 0x18U, 0x20U, 0x7FU}},
    {'X', {0x63U, 0x14U, 0x08U, 0x14U, 0x63U}},
    {'Y', {0x03U, 0x04U, 0x78U, 0x04U, 0x03U}},
    {'Z', {0x61U, 0x51U, 0x49U, 0x45U, 0x43U}},
};

static bool bus_write(const uint8_t *data, size_t length, uint32_t timeout_ms);
static bool write_commands(const uint8_t *commands, size_t count);
static bool command(uint8_t value);
static bool update_framebuffer(void);
static const uint8_t *find_glyph(uint8_t character);

bool SSD1306_Init(const Ssd1306Bus *bus) {
  static const uint8_t init_commands[] = {
      0xAEU, 0x20U, 0x02U, 0xB0U, 0xC8U, 0x00U, 0x10U, 0x40U,
      0x81U, 0x7FU, 0xA1U, 0xA6U, 0xA8U, 0x3FU, 0xA4U, 0xD3U,
      0x00U, 0xD5U, 0x80U, 0xD9U, 0xF1U, 0xDAU, 0x12U, 0xDBU,
      0x40U, 0x8DU, 0x14U, 0xAFU};

  s_bus = bus;
  s_ready = false;
  s_communication_errors = 0U;
  if ((s_bus == 0) || (s_bus->write == 0)) {
    return false;
  }
  /* OLED 模块的内部升压和复位电路需要在上电后留出稳定时间。 */
  if (s_bus->delay_ms != 0) {
    s_bus->delay_ms(100U);
  }
  if ((s_bus->is_ready != 0) &&
      !s_bus->is_ready(s_bus->address, 3U, 20U)) {
    ++s_communication_errors;
    return false;
  }
  /* 使用 page addressing；每页通过一条命令事务和一条数据事务刷新。 */
  if (!write_commands(init_commands, sizeof(init_commands))) return false;
  SSD1306_Clear();
  s_ready = update_framebuffer();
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

void SSD1306_DrawChar(uint8_t x, uint8_t y, char character) {
  const uint8_t *glyph = find_glyph((uint8_t)character);
  uint8_t column;
  uint8_t row;

  for (column = 0U; column < 5U; ++column) {
    for (row = 0U; row < 7U; ++row) {
      SSD1306_SetPixel((uint8_t)(x + column), (uint8_t)(y + row),
                       (glyph[column] & (uint8_t)(1U << row)) != 0U);
    }
  }
}

void SSD1306_DrawString(uint8_t x, uint8_t y, const char *text) {
  if (text == 0) return;
  while ((*text != '\0') && (x <= (SSD1306_WIDTH - 5U))) {
    SSD1306_DrawChar(x, y, *text);
    x = (uint8_t)(x + 6U);
    ++text;
  }
}

bool SSD1306_Update(void) {
  if (!s_ready) {
    return false;
  }
  if (!update_framebuffer()) {
    s_ready = false;
    return false;
  }
  return true;
}

bool SSD1306_SetContrast(uint8_t contrast) {
  const uint8_t commands[2] = {0x81U, contrast};
  if (!s_ready || !write_commands(commands, sizeof(commands))) {
    s_ready = false;
    return false;
  }
  return true;
}

bool SSD1306_SetDisplayOn(bool on) {
  if (!s_ready || !command(on ? 0xAFU : 0xAEU)) {
    s_ready = false;
    return false;
  }
  return true;
}

bool SSD1306_IsReady(void) {
  return s_ready;
}

uint32_t SSD1306_GetCommunicationErrorCount(void) {
  return s_communication_errors;
}

static bool bus_write(const uint8_t *data, size_t length, uint32_t timeout_ms) {
  if ((s_bus == 0) || (s_bus->write == 0) ||
      !s_bus->write(s_bus->address, data, length, timeout_ms)) {
    ++s_communication_errors;
    return false;
  }
  return true;
}

static bool write_commands(const uint8_t *commands, size_t count) {
  uint8_t packet[33];
  if ((commands == 0) || (count == 0U) || (count > (sizeof(packet) - 1U))) {
    return false;
  }
  /* 0x00 后的全部字节均作为命令，一次事务可发送完整初始化序列。 */
  packet[0] = 0x00U;
  memcpy(&packet[1], commands, count);
  return bus_write(packet, count + 1U, 20U);
}

static bool command(uint8_t value) {
  return write_commands(&value, 1U);
}

static bool update_framebuffer(void) {
  uint8_t page;
  s_page_packet[0] = 0x40U;
  for (page = 0U; page < (SSD1306_HEIGHT / 8U); ++page) {
    uint8_t page_commands[3] = {(uint8_t)(0xB0U + page), 0x00U, 0x10U};
    if (!write_commands(page_commands, sizeof(page_commands))) {
      return false;
    }
    memcpy(&s_page_packet[1],
           &s_framebuffer[(uint16_t)page * SSD1306_WIDTH], SSD1306_WIDTH);
    if (!bus_write(s_page_packet, sizeof(s_page_packet), 20U)) {
      return false;
    }
  }
  return true;
}

static const uint8_t *find_glyph(uint8_t character) {
  size_t index;
  for (index = 0U; index < (sizeof(s_font5x7) / sizeof(s_font5x7[0])); ++index) {
    if (s_font5x7[index].character == character) return s_font5x7[index].columns;
  }
  for (index = 0U; index < (sizeof(s_font5x7) / sizeof(s_font5x7[0])); ++index) {
    if (s_font5x7[index].character == (uint8_t)'?') return s_font5x7[index].columns;
  }
  return s_font5x7[0].columns;
}
