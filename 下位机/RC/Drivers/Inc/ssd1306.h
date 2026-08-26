/* SSD1306 I2C 显示驱动接口。 */
#ifndef SSD1306_H
#define SSD1306_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SSD1306_WIDTH  128U
#define SSD1306_HEIGHT 64U

typedef struct {
  /* address 是 7 位 I2C 地址；HAL 适配层按需要左移。 */
  bool (*write)(uint8_t address, const uint8_t *data, size_t length,
                uint32_t timeout_ms);
  uint8_t address;
} Ssd1306Bus;

/* 发送初始化命令并清屏；失败时显示驱动保持未就绪。 */
bool SSD1306_Init(const Ssd1306Bus *bus);
/* 清除 RAM 显存，不立即触发 I2C 刷新。 */
void SSD1306_Clear(void);
/* 修改一个像素，不立即触发 I2C 刷新。 */
void SSD1306_SetPixel(uint8_t x, uint8_t y, bool on);
/* 在显存中绘制水平条形图，value 会被限制到 maximum。 */
void SSD1306_DrawBar(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                     uint16_t value, uint16_t maximum);
/* 将 1024 字节显存按 8 个 page 写入 OLED。 */
bool SSD1306_Update(void);
/* 查询最近一次初始化/刷新是否成功。 */
bool SSD1306_IsReady(void);

#endif
