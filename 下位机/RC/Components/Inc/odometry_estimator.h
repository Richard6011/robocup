/* 差速底盘里程计接口。 */
#ifndef ODOMETRY_ESTIMATOR_H
#define ODOMETRY_ESTIMATOR_H

#include <stdbool.h>

#include "car_types.h"

/* gyro_weight 为陀螺仪角增量的融合权重，范围通常为 0~1。 */
void OdometryEstimator_Init(const ChassisConfig *config, float gyro_weight);
/* 清零累计位置、航向、路径长度和状态标志。 */
void OdometryEstimator_Reset(void);
/* 使用左右轮距离和可选陀螺仪角速度更新一次里程计。 */
void OdometryEstimator_Update(float left_distance_m, float right_distance_m,
                              WheelSpeed wheel_speed, int64_t left_ticks,
                              int64_t right_ticks, bool imu_valid,
                              float gyro_z_radps, float dt_s);
/* 返回当前快照，所有单位遵循 ROS SI 约定。 */
OdometryState OdometryEstimator_Get(void);

#endif
