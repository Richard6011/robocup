#ifndef ICM42688_H
#define ICM42688_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
  bool (*select)(bool active);
  bool (*transfer)(const uint8_t *tx, uint8_t *rx, size_t length, uint32_t timeout_ms);
  void (*delay_ms)(uint32_t delay_ms);
} Icm42688Bus;

typedef struct {
  float accel_mps2[3];
  float gyro_radps[3];
  float temperature_c;
  uint32_t timestamp_ms;
  bool valid;
} ImuSample;

typedef struct {
  float accel_bias_mps2[3];
  float gyro_bias_radps[3];
} ImuCalibration;

bool ICM42688_Init(const Icm42688Bus *bus);
bool ICM42688_Read(ImuSample *sample, uint32_t now_ms);
bool ICM42688_Calibrate(const ImuSample *samples, size_t count,
                        ImuCalibration *calibration);
void ICM42688_SetCalibration(const ImuCalibration *calibration);
bool ICM42688_IsReady(void);

#endif
