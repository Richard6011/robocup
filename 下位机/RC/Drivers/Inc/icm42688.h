/* ICM42688 SPI 设备接口。 */
#ifndef ICM42688_H
#define ICM42688_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
  bool (*select)(bool active);  /* CS：active=true 拉低片选。 */
  bool (*transfer)(const uint8_t *tx, uint8_t *rx, size_t length,
                   uint32_t timeout_ms); /* 全双工 SPI 传输。 */
  /* false 使用约 1 MHz 初始化速度，true 切换到约 8 MHz 运行速度。 */
  bool (*set_high_speed)(bool high_speed);
  void (*delay_ms)(uint32_t delay_ms);    /* 复位/上电等待。 */
} Icm42688Bus;

typedef struct {
  float accel_mps2[3];    /* 去偏后的加速度，m/s²。 */
  float gyro_radps[3];    /* 去偏后的角速度，rad/s。 */
  float temperature_c;    /* 芯片温度，°C。 */
  uint32_t timestamp_ms;  /* 样本时间。 */
  bool valid;             /* 本次 SPI 读取和数值转换有效。 */
} ImuSample;

typedef struct {
  float accel_bias_mps2[3];  /* 加速度零偏，m/s²。 */
  float gyro_bias_radps[3];  /* 陀螺仪零偏，rad/s。 */
} ImuCalibration;

/* 复位芯片、检查 WHO_AM_I 并配置量程/ODR。 */
bool ICM42688_Init(const Icm42688Bus *bus);
/* 读取一帧温度、三轴加速度和三轴陀螺仪数据。 */
bool ICM42688_Read(ImuSample *sample, uint32_t now_ms);
/* 根据一段静止样本计算平均零偏。 */
bool ICM42688_Calibrate(const ImuSample *samples, size_t count,
                        ImuCalibration *calibration);
/* 设置后续读取时使用的零偏。 */
void ICM42688_SetCalibration(const ImuCalibration *calibration);
/* 查询 WHO_AM_I 和初始化流程是否成功。 */
bool ICM42688_IsReady(void);
/* 返回最近一次成功读取的 WHO_AM_I；正常应为 0x47。 */
uint8_t ICM42688_GetWhoAmI(void);
/* 返回自本次初始化以来的 SPI/片选失败次数。 */
uint32_t ICM42688_GetCommunicationErrorCount(void);

#endif
