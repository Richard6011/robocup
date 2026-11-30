#include "icm42688.h"

#include <limits.h>
#include <string.h>

#define ICM42688_REG_DEVICE_CONFIG  0x11U
#define ICM42688_REG_INT_CONFIG     0x14U
#define ICM42688_REG_TEMP_DATA1     0x1DU
#define ICM42688_REG_PWR_MGMT0      0x4EU
#define ICM42688_REG_GYRO_CONFIG0   0x4FU
#define ICM42688_REG_ACCEL_CONFIG0  0x50U
#define ICM42688_REG_INT_CONFIG1    0x64U
#define ICM42688_REG_INT_SOURCE0    0x65U
#define ICM42688_REG_WHO_AM_I       0x75U
#define ICM42688_REG_BANK_SEL       0x76U
#define ICM42688_WHO_AM_I_VALUE     0x47U
#define ICM42688_SPI_READ           0x80U

#define ICM42688_SOFT_RESET         0x01U
#define ICM42688_INT1_PUSH_PULL_HIGH 0x03U
#define ICM42688_INT1_DATA_READY     0x08U
#define ICM42688_GYRO_200HZ_2000DPS  0x07U
#define ICM42688_ACCEL_200HZ_4G      0x47U
#define ICM42688_SIX_AXIS_LOW_NOISE  0x0FU

static const Icm42688Bus *s_bus;
static ImuCalibration s_calibration;
static bool s_ready;
static uint8_t s_who_am_i;
static uint32_t s_communication_errors;

static bool communication_failed(void) {
  ++s_communication_errors;
  return false;
}

static bool transfer_register(uint8_t reg, const uint8_t *write_data,
                              uint8_t *read_data, size_t length, bool read) {
  /* SPI 读操作首字节为寄存器地址 | 0x80，返回数据从 rx[1] 开始。 */
  uint8_t tx[16] = {0U};
  uint8_t rx[16] = {0U};
  size_t i;

  if ((s_bus == 0) || (s_bus->select == 0) || (s_bus->transfer == 0) ||
      (length > (sizeof(tx) - 1U))) {
    return communication_failed();
  }
  tx[0] = read ? (uint8_t)(reg | ICM42688_SPI_READ) : reg;
  if (!read && (write_data != 0)) {
    for (i = 0U; i < length; ++i) {
      tx[i + 1U] = write_data[i];
    }
  }
  if (!s_bus->select(true)) {
    return communication_failed();
  }
  if (!s_bus->transfer(tx, rx, length + 1U, 10U)) {
    (void)s_bus->select(false);
    return communication_failed();
  }
  if (!s_bus->select(false)) {
    return communication_failed();
  }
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

static bool read_register(uint8_t reg, uint8_t *value) {
  return transfer_register(reg, 0, value, 1U, true);
}

static int16_t signed_be16(const uint8_t *data) {
  return (int16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

bool ICM42688_Init(const Icm42688Bus *bus) {
  uint8_t value = 0U;

  s_bus = bus;
  s_ready = false;
  s_who_am_i = 0U;
  s_communication_errors = 0U;
  memset(&s_calibration, 0, sizeof(s_calibration));
  if ((s_bus == 0) || (s_bus->select == 0) || (s_bus->transfer == 0) ||
      (s_bus->set_high_speed == 0) || (s_bus->delay_ms == 0)) {
    return false;
  }
  /* 复位与身份识别阶段限制在约 1 MHz，避免刚上电时边沿质量影响建链。 */
  if (!s_bus->set_high_speed(false) || !s_bus->select(false)) {
    return communication_failed();
  }
  s_bus->delay_ms(2U);
  if (!write_register(ICM42688_REG_DEVICE_CONFIG, ICM42688_SOFT_RESET)) {
    return false;
  }
  s_bus->delay_ms(2U);
  /* 显式回到 USER BANK 0，防止异常复位前遗留的银行选择影响访问。 */
  if (!write_register(ICM42688_REG_BANK_SEL, 0U) ||
      !read_register(ICM42688_REG_WHO_AM_I, &s_who_am_i) ||
      (s_who_am_i != ICM42688_WHO_AM_I_VALUE)) {
    return false;
  }

  /*
   * INT1 采用 100 us 脉冲、推挽、高电平有效，并把 UI data-ready
   * 路由到 INT1。INT_CONFIG1 必须清除默认的异步复位位，保证引脚工作。
   */
  if (!write_register(ICM42688_REG_INT_CONFIG1, 0x00U) ||
      !write_register(ICM42688_REG_INT_CONFIG, ICM42688_INT1_PUSH_PULL_HIGH) ||
      !write_register(ICM42688_REG_GYRO_CONFIG0, ICM42688_GYRO_200HZ_2000DPS) ||
      !write_register(ICM42688_REG_ACCEL_CONFIG0, ICM42688_ACCEL_200HZ_4G) ||
      !write_register(ICM42688_REG_PWR_MGMT0, ICM42688_SIX_AXIS_LOW_NOISE)) {
    return false;
  }
  /* 陀螺仪从关闭进入低噪声模式需要稳定时间。 */
  s_bus->delay_ms(50U);

  if (!write_register(ICM42688_REG_INT_SOURCE0, ICM42688_INT1_DATA_READY) ||
      !read_register(ICM42688_REG_GYRO_CONFIG0, &value) ||
      (value != ICM42688_GYRO_200HZ_2000DPS) ||
      !read_register(ICM42688_REG_ACCEL_CONFIG0, &value) ||
      (value != ICM42688_ACCEL_200HZ_4G) ||
      !read_register(ICM42688_REG_PWR_MGMT0, &value) ||
      ((value & 0x0FU) != ICM42688_SIX_AXIS_LOW_NOISE) ||
      !read_register(ICM42688_REG_INT_SOURCE0, &value) ||
      ((value & ICM42688_INT1_DATA_READY) == 0U)) {
    return false;
  }

  /* 完成配置后切换为约 7.5 MHz，低于芯片 24 MHz SPI 上限。 */
  if (!s_bus->set_high_speed(true)) {
    return communication_failed();
  }
  s_ready = true;
  return true;
}

bool ICM42688_Read(ImuSample *sample, uint32_t now_ms) {
  uint8_t data[14];
  int16_t raw_accel[3];
  int16_t raw_gyro[3];
  size_t i;

  if (sample == 0) {
    return false;
  }
  memset(sample, 0, sizeof(*sample));
  if (!s_ready ||
      !transfer_register(ICM42688_REG_TEMP_DATA1, 0, data, sizeof(data), true)) {
    return false;
  }

  sample->temperature_c = ((float)signed_be16(&data[0]) / 132.48F) + 25.0F;
  for (i = 0U; i < 3U; ++i) {
    raw_accel[i] = signed_be16(&data[2U + (i * 2U)]);
    raw_gyro[i] = signed_be16(&data[8U + (i * 2U)]);
    /* -32768 是传感器规定的无效样本标记，不能进入姿态积分。 */
    if ((raw_accel[i] == INT16_MIN) || (raw_gyro[i] == INT16_MIN)) {
      return false;
    }
    sample->accel_mps2[i] = ((float)raw_accel[i] / 8192.0F) *
                            9.80665F - s_calibration.accel_bias_mps2[i];
    sample->gyro_radps[i] =
        (((float)raw_gyro[i] / 16.4F) *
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

uint8_t ICM42688_GetWhoAmI(void) {
  return s_who_am_i;
}

uint32_t ICM42688_GetCommunicationErrorCount(void) {
  return s_communication_errors;
}
