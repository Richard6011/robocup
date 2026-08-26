/* ICM42688 姿态估算和调试积分；权威平面里程计仍以编码器为主。 */
#include "imu_estimator.h"

#include <math.h>
#include <string.h>

#include "car_config.h"

#define GRAVITY_MPS2 9.80665F
#define ATTITUDE_GYRO_WEIGHT 0.98F
#define MIN_CALIBRATION_SAMPLES 200U

/* 采用“陀螺仪短期稳定 + 加速度计长期校正”的互补滤波。 */

typedef struct {
  uint64_t calibration_started_us;
  uint64_t previous_us;
  uint64_t stationary_started_us;
  uint32_t calibration_count;
  float gyro_sum[3];
  float gyro_sq_sum[3];
  float accel_sum[3];
  float accel_sq_sum[3];
  float gyro_bias[3];
  float accel_bias[3];
  bool calibrated;
  ImuState state;
  ImuDebugState debug;
} ImuEstimatorContext;

static ImuEstimatorContext s_estimator;

static float wrap_pi(float angle) {
  while (angle > 3.14159265359F) angle -= 6.28318530718F;
  while (angle < -3.14159265359F) angle += 6.28318530718F;
  return angle;
}

void ImuEstimator_Init(uint64_t now_us) {
  /* 校准窗口从初始化时刻开始；窗口内不输出可用于导航的姿态。 */
  memset(&s_estimator, 0, sizeof(s_estimator));
  s_estimator.calibration_started_us = now_us;
  s_estimator.previous_us = now_us;
  s_estimator.state.status_flags = IMU_STATUS_CALIBRATING;
  s_estimator.debug.status_flags = IMU_STATUS_NOT_FOR_NAVIGATION;
}

static void collect_calibration(const ImuSample *sample) {
  /* 用 sum 和 sum-of-squares 在线计算均值/方差，避免保存整段样本。 */
  size_t axis;
  for (axis = 0U; axis < 3U; ++axis) {
    float gyro = sample->gyro_radps[axis];
    float accel = sample->accel_mps2[axis];
    s_estimator.gyro_sum[axis] += gyro;
    s_estimator.gyro_sq_sum[axis] += gyro * gyro;
    s_estimator.accel_sum[axis] += accel;
    s_estimator.accel_sq_sum[axis] += accel * accel;
  }
  ++s_estimator.calibration_count;
}

static bool finish_calibration(void) {
  /* 静止校准同时检查均值和方差，避免把运动数据当成零偏。 */
  size_t axis;
  float count = (float)s_estimator.calibration_count;
  float accel_mean[3];
  float accel_norm;
  if (s_estimator.calibration_count < MIN_CALIBRATION_SAMPLES) return false;
  for (axis = 0U; axis < 3U; ++axis) {
    float gyro_mean = s_estimator.gyro_sum[axis] / count;
    accel_mean[axis] = s_estimator.accel_sum[axis] / count;
    float gyro_variance = (s_estimator.gyro_sq_sum[axis] / count) - gyro_mean * gyro_mean;
    float accel_variance = (s_estimator.accel_sq_sum[axis] / count) -
                           accel_mean[axis] * accel_mean[axis];
    if ((fabsf(gyro_mean) > 0.35F) || (gyro_variance > 0.0025F) ||
        (accel_variance > 0.25F)) return false;
    s_estimator.gyro_bias[axis] = gyro_mean;
    s_estimator.accel_bias[axis] = accel_mean[axis];
  }
  accel_norm = sqrtf(accel_mean[0] * accel_mean[0] +
                     accel_mean[1] * accel_mean[1] +
                     accel_mean[2] * accel_mean[2]);
  if (fabsf(accel_norm - GRAVITY_MPS2) > 1.5F) return false;
  /* 静止时 Z 轴包含重力，校准后只保留线性加速度偏置。 */
  s_estimator.accel_bias[2] -= GRAVITY_MPS2;
  s_estimator.calibrated = true;
  s_estimator.state.status_flags = IMU_STATUS_VALID | IMU_STATUS_CALIBRATED;
  return true;
}

static void integrate_debug(float ax, float ay, float az, float dt) {
  /* 该积分只用于观察漂移，结果带 NOT_FOR_NAVIGATION 标志。 */
  float cr = cosf(s_estimator.state.roll_rad), sr = sinf(s_estimator.state.roll_rad);
  float cp = cosf(s_estimator.state.pitch_rad), sp = sinf(s_estimator.state.pitch_rad);
  float cy = cosf(s_estimator.state.relative_yaw_rad), sy = sinf(s_estimator.state.relative_yaw_rad);
  float world_ax = (cy * cp * ax) + ((cy * sp * sr - sy * cr) * ay) +
                   ((cy * sp * cr + sy * sr) * az);
  float world_ay = (sy * cp * ax) + ((sy * sp * sr + cy * cr) * ay) +
                   ((sy * sp * cr - cy * sr) * az);
  s_estimator.debug.position_x_m += s_estimator.debug.velocity_x_mps * dt +
                                    0.5F * world_ax * dt * dt;
  s_estimator.debug.position_y_m += s_estimator.debug.velocity_y_mps * dt +
                                    0.5F * world_ay * dt * dt;
  s_estimator.debug.velocity_x_mps += world_ax * dt;
  s_estimator.debug.velocity_y_mps += world_ay * dt;
  s_estimator.debug.relative_yaw_rad = s_estimator.state.relative_yaw_rad;
  s_estimator.debug.status_flags = IMU_STATUS_VALID | IMU_STATUS_NOT_FOR_NAVIGATION;
}

void ImuEstimator_Feed(const ImuSample *sample, uint64_t now_us) {
  float dt, gx, gy, gz, ax, ay, az, accel_roll, accel_pitch;
  if ((sample == 0) || !sample->valid) return;
  if (!s_estimator.calibrated) {
    /* 校准失败会重新开启窗口，而不是使用不可信的零偏继续运行。 */
    collect_calibration(sample);
    if ((now_us - s_estimator.calibration_started_us) >=
        (uint64_t)CAR_IMU_STATIONARY_CAL_MS * 1000ULL) {
      (void)finish_calibration();
      if (!s_estimator.calibrated) {
        memset(s_estimator.gyro_sum, 0, sizeof(s_estimator.gyro_sum));
        memset(s_estimator.gyro_sq_sum, 0, sizeof(s_estimator.gyro_sq_sum));
        memset(s_estimator.accel_sum, 0, sizeof(s_estimator.accel_sum));
        memset(s_estimator.accel_sq_sum, 0, sizeof(s_estimator.accel_sq_sum));
        s_estimator.calibration_count = 0U;
        s_estimator.calibration_started_us = now_us;
      }
    }
    s_estimator.previous_us = now_us;
    return;
  }
  /* 使用单调微秒时间，限制异常时间间隔避免一次积分跨越过大。 */
  dt = (float)(now_us - s_estimator.previous_us) / 1000000.0F;
  s_estimator.previous_us = now_us;
  if ((dt <= 0.0F) || (dt > 0.1F)) return;
  ax = sample->accel_mps2[0] - s_estimator.accel_bias[0];
  ay = sample->accel_mps2[1] - s_estimator.accel_bias[1];
  az = sample->accel_mps2[2] - s_estimator.accel_bias[2];
  gx = sample->gyro_radps[0] - s_estimator.gyro_bias[0];
  gy = sample->gyro_radps[1] - s_estimator.gyro_bias[1];
  gz = sample->gyro_radps[2] - s_estimator.gyro_bias[2];
  accel_roll = atan2f(ay, az);
  accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  /* roll/pitch 用加速度计校正，yaw 没有磁力计，只能保持相对航向。 */
  s_estimator.state.roll_rad = ATTITUDE_GYRO_WEIGHT *
      (s_estimator.state.roll_rad + gx * dt) + (1.0F - ATTITUDE_GYRO_WEIGHT) * accel_roll;
  s_estimator.state.pitch_rad = ATTITUDE_GYRO_WEIGHT *
      (s_estimator.state.pitch_rad + gy * dt) + (1.0F - ATTITUDE_GYRO_WEIGHT) * accel_pitch;
  s_estimator.state.relative_yaw_rad = wrap_pi(s_estimator.state.relative_yaw_rad + gz * dt);
  s_estimator.state.accel_mps2[0] = ax;
  s_estimator.state.accel_mps2[1] = ay;
  s_estimator.state.accel_mps2[2] = az;
  s_estimator.state.gyro_radps[0] = gx;
  s_estimator.state.gyro_radps[1] = gy;
  s_estimator.state.gyro_radps[2] = gz;
  s_estimator.state.temperature_c = sample->temperature_c;
  s_estimator.state.timestamp_us = now_us;
  integrate_debug(ax, ay, az, dt);
}

void ImuEstimator_SetAvailable(bool available) {
  /* 失联只清除有效标志，不清零姿态；里程计可安全退化为编码器模式。 */
  if (!available) {
    s_estimator.state.status_flags &= ~IMU_STATUS_VALID;
    s_estimator.debug.status_flags &= ~IMU_STATUS_VALID;
  } else if (s_estimator.calibrated) {
    s_estimator.state.status_flags |= IMU_STATUS_VALID | IMU_STATUS_CALIBRATED;
    s_estimator.debug.status_flags |= IMU_STATUS_VALID | IMU_STATUS_NOT_FOR_NAVIGATION;
  }
}

void ImuEstimator_SetWheelStationary(bool stationary, uint64_t now_us) {
  if (!stationary) {
    s_estimator.stationary_started_us = 0U;
  } else if (s_estimator.stationary_started_us == 0U) {
    s_estimator.stationary_started_us = now_us;
  } else if ((now_us - s_estimator.stationary_started_us) >=
             (uint64_t)CAR_IMU_ZERO_VELOCITY_MS * 1000ULL) {
    /* 轮速静止达到阈值后，把调试积分速度拉回零。 */
    s_estimator.debug.velocity_x_mps = 0.0F;
    s_estimator.debug.velocity_y_mps = 0.0F;
  }
}

void ImuEstimator_ResetIntegration(void) {
  s_estimator.state.relative_yaw_rad = 0.0F;
  memset(&s_estimator.debug, 0, sizeof(s_estimator.debug));
  s_estimator.debug.status_flags = IMU_STATUS_NOT_FOR_NAVIGATION;
}

ImuState ImuEstimator_GetState(void) { return s_estimator.state; }
ImuDebugState ImuEstimator_GetDebug(void) { return s_estimator.debug; }
bool ImuEstimator_IsCalibrated(void) { return s_estimator.calibrated; }
