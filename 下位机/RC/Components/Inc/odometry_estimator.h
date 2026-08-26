#ifndef ODOMETRY_ESTIMATOR_H
#define ODOMETRY_ESTIMATOR_H

#include <stdbool.h>

#include "car_types.h"

void OdometryEstimator_Init(const ChassisConfig *config, float gyro_weight);
void OdometryEstimator_Reset(void);
void OdometryEstimator_Update(float left_distance_m, float right_distance_m,
                              WheelSpeed wheel_speed, int64_t left_ticks,
                              int64_t right_ticks, bool imu_valid,
                              float gyro_z_radps, float dt_s);
OdometryState OdometryEstimator_Get(void);

#endif
