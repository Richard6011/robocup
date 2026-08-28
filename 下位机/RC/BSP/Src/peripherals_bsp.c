#include "peripherals_bsp.h"

#include <limits.h>

#include "i2c.h"
#include "main.h"
#include "spi.h"

/*
 * 所有 HAL 句柄和 GPIO 极性都集中在本文件。上层驱动只看到抽象总线，
 * 后续更换 SPI/I2C 实例时不需要修改 ICM42688 或 SSD1306 驱动。
 */
const MotorBackend *PeripheralsBsp_MotorBackend(void) {
  return 0;
}

const EncoderBackend *PeripheralsBsp_EncoderBackend(void) {
  return 0;
}

static bool imu_select(bool active) {
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin,
                    active ? GPIO_PIN_RESET : GPIO_PIN_SET);
  return true;
}

static bool imu_transfer(const uint8_t *tx, uint8_t *rx, size_t length,
                         uint32_t timeout_ms) {
  if ((tx == 0) || (rx == 0) || (length == 0U) || (length > UINT16_MAX)) {
    return false;
  }
  return HAL_SPI_TransmitReceive(&hspi4, (uint8_t *)tx, rx,
                                 (uint16_t)length, timeout_ms) == HAL_OK;
}

static bool imu_set_high_speed(bool high_speed) {
  /* SPI4=120 MHz：/128=937.5 kHz，/16=7.5 MHz。 */
  if (HAL_SPI_GetState(&hspi4) == HAL_SPI_STATE_BUSY) return false;
  hspi4.Init.BaudRatePrescaler = high_speed ? SPI_BAUDRATEPRESCALER_16
                                            : SPI_BAUDRATEPRESCALER_128;
  return HAL_SPI_Init(&hspi4) == HAL_OK;
}

static void peripheral_delay_ms(uint32_t delay_ms) {
  HAL_Delay(delay_ms);
}

const Icm42688Bus *PeripheralsBsp_ImuBus(void) {
  static const Icm42688Bus bus = {
      imu_select,
      imu_transfer,
      imu_set_high_speed,
      peripheral_delay_ms};
  return &bus;
}

static bool display_write(uint8_t address, const uint8_t *data, size_t length,
                          uint32_t timeout_ms) {
  if ((data == 0) || (length == 0U) || (length > UINT16_MAX)) return false;
  /* HAL 使用左移一位后的 8 位地址，驱动层始终保留 7 位地址语义。 */
  return HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)address << 1U,
                                 (uint8_t *)data, (uint16_t)length,
                                 timeout_ms) == HAL_OK;
}

static bool display_is_ready(uint8_t address, uint32_t trials,
                             uint32_t timeout_ms) {
  return HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)address << 1U,
                               trials, timeout_ms) == HAL_OK;
}

const Ssd1306Bus *PeripheralsBsp_DisplayBus(void) {
  static const Ssd1306Bus bus = {
      display_write,
      display_is_ready,
      peripheral_delay_ms,
      0x3CU};
  return &bus;
}
