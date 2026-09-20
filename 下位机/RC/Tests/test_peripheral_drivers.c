#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "icm42688.h"
#include "ssd1306.h"

static uint8_t s_imu_registers[128];
static bool s_imu_selected;
static bool s_imu_high_speed;
static bool s_imu_fail_transfer;

static bool mock_imu_select(bool active) {
  s_imu_selected = active;
  return true;
}

static bool mock_imu_transfer(const uint8_t *tx, uint8_t *rx, size_t length,
                              uint32_t timeout_ms) {
  uint8_t address;
  size_t i;
  (void)timeout_ms;
  if (s_imu_fail_transfer || !s_imu_selected || (tx == NULL) || (rx == NULL) ||
      (length < 2U)) return false;
  memset(rx, 0, length);
  address = (uint8_t)(tx[0] & 0x7FU);
  if ((tx[0] & 0x80U) != 0U) {
    for (i = 1U; i < length; ++i) rx[i] = s_imu_registers[address + i - 1U];
  } else {
    for (i = 1U; i < length; ++i) s_imu_registers[address + i - 1U] = tx[i];
    if ((address == 0x11U) && ((tx[1] & 0x01U) != 0U)) {
      memset(s_imu_registers, 0, sizeof(s_imu_registers));
      s_imu_registers[0x75U] = 0x47U;
    }
  }
  return true;
}

static bool mock_imu_set_speed(bool high_speed) {
  s_imu_high_speed = high_speed;
  return true;
}

static void mock_delay(uint32_t delay_ms) { (void)delay_ms; }

static void put_be16(uint8_t address, int16_t value) {
  s_imu_registers[address] = (uint8_t)((uint16_t)value >> 8U);
  s_imu_registers[address + 1U] = (uint8_t)value;
}

static void test_icm42688_driver(void) {
  const Icm42688Bus bus = {
      mock_imu_select, mock_imu_transfer, mock_imu_set_speed, mock_delay};
  ImuSample sample;

  memset(s_imu_registers, 0, sizeof(s_imu_registers));
  s_imu_registers[0x75U] = 0x47U;
  s_imu_fail_transfer = false;
  s_imu_high_speed = false;
  assert(ICM42688_Init(&bus));
  assert(ICM42688_IsReady());
  assert(ICM42688_GetWhoAmI() == 0x47U);
  assert(ICM42688_GetCommunicationErrorCount() == 0U);
  assert(s_imu_high_speed);
  assert(s_imu_registers[0x4FU] == 0x07U);
  assert(s_imu_registers[0x50U] == 0x47U);
  assert(s_imu_registers[0x65U] == 0x08U);

  put_be16(0x1DU, 0);       /* 25 °C */
  put_be16(0x1FU, 0);
  put_be16(0x21U, 0);
  put_be16(0x23U, 8192);    /* +1 g on Z */
  put_be16(0x25U, 164);     /* 10 dps on X */
  put_be16(0x27U, 0);
  put_be16(0x29U, 0);
  assert(ICM42688_Read(&sample, 123U));
  assert(sample.valid && sample.timestamp_ms == 123U);
  assert(fabsf(sample.temperature_c - 25.0F) < 0.01F);
  assert(fabsf(sample.accel_mps2[2] - 9.80665F) < 0.001F);
  assert(fabsf(sample.gyro_radps[0] - 0.1745329F) < 0.001F);

  s_imu_fail_transfer = true;
  sample.valid = true;
  assert(!ICM42688_Read(&sample, 124U));
  assert(!sample.valid);
  assert(ICM42688_GetCommunicationErrorCount() != 0U);
}

static uint32_t s_oled_writes;
static uint8_t s_oled_last_address;
static bool s_oled_fail_write;

static bool mock_oled_write(uint8_t address, const uint8_t *data, size_t length,
                            uint32_t timeout_ms) {
  (void)timeout_ms;
  if (s_oled_fail_write || (data == NULL) || (length == 0U)) return false;
  s_oled_last_address = address;
  ++s_oled_writes;
  return true;
}

static bool mock_oled_ready(uint8_t address, uint32_t trials,
                            uint32_t timeout_ms) {
  (void)trials;
  (void)timeout_ms;
  s_oled_last_address = address;
  return true;
}

static void test_ssd1306_driver(void) {
  const Ssd1306Bus bus = {
      mock_oled_write, mock_oled_ready, mock_delay, 0x3CU};

  s_oled_writes = 0U;
  s_oled_fail_write = false;
  assert(SSD1306_Init(&bus));
  assert(SSD1306_IsReady());
  assert(s_oled_last_address == 0x3CU);
  /* 1 次初始化命令，加上 8 页的地址命令和数据，共 17 次写事务。 */
  assert(s_oled_writes == 17U);
  SSD1306_SetPixel(0U, 0U, true);
  SSD1306_DrawBar(0U, 8U, 32U, 4U, 1U, 2U);
  SSD1306_DrawString(0U, 16U, "L +12.34 M/S");
  assert(SSD1306_Update());
  assert(SSD1306_SetContrast(0x80U));
  assert(SSD1306_SetDisplayOn(false));
  assert(SSD1306_SetDisplayOn(true));
  assert(SSD1306_GetCommunicationErrorCount() == 0U);

  s_oled_fail_write = true;
  assert(!SSD1306_Update());
  assert(!SSD1306_IsReady());
  assert(SSD1306_GetCommunicationErrorCount() == 1U);
}

int main(void) {
  test_icm42688_driver();
  test_ssd1306_driver();
  puts("Peripheral driver tests passed.");
  return 0;
}
