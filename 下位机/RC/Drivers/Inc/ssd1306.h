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
  /* 可选的 ACK 探测；为空时初始化流程直接尝试写命令。 */
  bool (*is_ready)(uint8_t address, uint32_t trials, uint32_t timeout_ms);
  void (*delay_ms)(uint32_t delay_ms);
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
/* 使用内置 5x7 字模绘制固定调试字符，不立即触发 I2C 刷新。 */
void SSD1306_DrawChar(uint8_t x, uint8_t y, char character);
void SSD1306_DrawString(uint8_t x, uint8_t y, const char *text);
/* 将 1024 字节显存按 8 个 page 写入 OLED。 */
bool SSD1306_Update(void);
/* 运行时调整亮度，contrast 范围为 0～255。 */
bool SSD1306_SetContrast(uint8_t contrast);
/* 软件控制整屏亮灭；关闭显示不会清除显存。 */
bool SSD1306_SetDisplayOn(bool on);
/* 查询最近一次初始化/刷新是否成功。 */
bool SSD1306_IsReady(void);
/* 返回自本次初始化以来的 I2C 写入或 ACK 探测失败次数。 */
uint32_t SSD1306_GetCommunicationErrorCount(void);

#endif
