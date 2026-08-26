#include "icm42688.h"

#include <string.h>

#define ICM42688_REG_DEVICE_CONFIG  0x11U
#define ICM42688_REG_TEMP_DATA1     0x1DU
#define ICM42688_REG_PWR_MGMT0      0x4EU
#define ICM42688_REG_GYRO_CONFIG0   0x4FU
#define ICM42688_REG_ACCEL_CONFIG0  0x50U
#define ICM42688_REG_WHO_AM_I       0x75U
#define ICM42688_WHO_AM_I_VALUE     0x47U
#define ICM42688_SPI_READ           0x80U

static const Icm42688Bus *s_bus;
static ImuCalibration s_calibration;
static bool s_ready;

static bool transfer_register(uint8_t reg, const uint8_t *write_data,
                              uint8_t *read_data, size_t length, bool read) {
  /* SPI 读操作首字节为寄存器地址 | 0x80，返回数据从 rx[1] 开始。 */
  uint8_t tx[16] = {0U};
  uint8_t rx[16] = {0U};
  size_t i;

  if ((s_bus == 0) || (s_bus->select == 0) || (s_bus->transfer == 0) ||
      (length > (sizeof(tx) - 1U))) {
    return false;
  }
  tx[0] = read ? (uint8_t)(reg | ICM42688_SPI_READ) : reg;
  if (!read && (write_data != 0)) {
    for (i = 0U; i < length; ++i) {
      tx[i + 1U] = write_data[i];
    }
  }
  if (!s_bus->select(true)) {
    return false;
  }
  if (!s_bus->transfer(tx, rx, length + 1U, 10U)) {
    (void)s_bus->select(false);
    return false;
  }
  (void)s_bus->select(false);
  if (read && (read_data != 0)) {
    for (i = 0U; i < length; ++i) {
      read_data[i] = rx[i + 1U];
    }
  }
  return true;
}

static bool write_register(uint8_t reg, uint8_t value) {
  return transfer_register(reg, &value, 0, 1U, false);
}

static int16_t signed_be16(const uint8_t *data) {
  return (int16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

bool ICM42688_Init(const Icm42688Bus *bus) {
  uint8_t who_am_i = 0U;

  s_bus = bus;
  s_ready = false;
  memset(&s_calibration, 0, sizeof(s_calibration));
  if ((s_bus == 0) || (s_bus->delay_ms == 0)) {
    return false;
  }
  (void)s_bus->select(false);
  if (!write_register(ICM42688_REG_DEVICE_CONFIG, 0x01U)) {
    return false;
  }
  s_bus->delay_ms(2U);
  if (!transfer_register(ICM42688_REG_WHO_AM_I, 0, &who_am_i, 1U, true) ||
      (who_am_i != ICM42688_WHO_AM_I_VALUE)) {
    return false;
  }

  /* 配置 200 Hz ODR、陀螺仪 ±2000 dps、加速度计 ±4 g。 */
  if (!write_register(ICM42688_REG_GYRO_CONFIG0, 0x07U) ||
      !write_register(ICM42688_REG_ACCEL_CONFIG0, 0x47U) ||
      !write_register(ICM42688_REG_PWR_MGMT0, 0x0FU)) {
    return false;
  }
  s_bus->delay_ms(50U);
  s_ready = true;
  return true;
}

bool ICM42688_Read(ImuSample *sample, uint32_t now_ms) {
  uint8_t data[14];
  size_t i;

  if (!s_ready || (sample == 0) ||
      !transfer_register(ICM42688_REG_TEMP_DATA1, 0, data, sizeof(data), true)) {
    return false;
  }

  sample->temperature_c = ((float)signed_be16(&data[0]) / 132.48F) + 25.0F;
  for (i = 0U; i < 3U; ++i) {
    sample->accel_mps2[i] = ((float)signed_be16(&data[2U + (i * 2U)]) / 8192.0F) *
                            9.80665F - s_calibration.accel_bias_mps2[i];
    sample->gyro_radps[i] =
        (((float)signed_be16(&data[8U + (i * 2U)]) / 16.4F) *
         0.01745329252F) - s_calibration.gyro_bias_radps[i];
  }
  sample->timestamp_ms = now_ms;
  sample->valid = true;
  return true;
}

bool ICM42688_Calibrate(const ImuSample *samples, size_t count,
                        ImuCalibration *calibration) {
  size_t i;
  size_t axis;

  if ((samples == 0) || (calibration == 0) || (count == 0U)) {
    return false;
  }
  memset(calibration, 0, sizeof(*calibration));
  for (i = 0U; i < count; ++i) {
    if (!samples[i].valid) {
      return false;
    }
    for (axis = 0U; axis < 3U; ++axis) {
      calibration->accel_bias_mps2[axis] += samples[i].accel_mps2[axis];
      calibration->gyro_bias_radps[axis] += samples[i].gyro_radps[axis];
    }
  }
  for (axis = 0U; axis < 3U; ++axis) {
    calibration->accel_bias_mps2[axis] /= (float)count;
    calibration->gyro_bias_radps[axis] /= (float)count;
  }
  /* 水平静止时 Z 轴应保留 +1 g，因此只扣除额外线性偏置。 */
  calibration->accel_bias_mps2[2] -= 9.80665F;
  return true;
}

void ICM42688_SetCalibration(const ImuCalibration *calibration) {
  if (calibration != 0) {
    s_calibration = *calibration;
  }
}

bool ICM42688_IsReady(void) {
  return s_ready;
}
