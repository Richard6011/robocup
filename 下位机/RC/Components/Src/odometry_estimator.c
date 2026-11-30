/* 差速底盘里程计：编码器提供平移，陀螺仪按配置权重辅助角速度。 */
#include "odometry_estimator.h"

#include <math.h>
#include <string.h>

static const ChassisConfig *s_config;
static float s_gyro_weight;
static float s_previous_left_m;
static float s_previous_right_m;
static bool s_has_previous;
static OdometryState s_state;

static float wrap_pi(float angle) {
  /* 将航向限制在 [-pi, pi]，避免长时间运行浮点数不断增大。 */
  while (angle > 3.14159265359F) angle -= 6.28318530718F;
  while (angle < -3.14159265359F) angle += 6.28318530718F;
  return angle;
}

void OdometryEstimator_Init(const ChassisConfig *config, float gyro_weight) {
  s_config = config;
  s_gyro_weight = gyro_weight;
  if (s_gyro_weight < 0.0F) s_gyro_weight = 0.0F;
  if (s_gyro_weight > 1.0F) s_gyro_weight = 1.0F;
  OdometryEstimator_Reset();
}

void OdometryEstimator_Reset(void) {
  memset(&s_state, 0, sizeof(s_state));
  s_previous_left_m = 0.0F;
  s_previous_right_m = 0.0F;
  s_has_previous = false;
}

void OdometryEstimator_Update(float left_distance_m, float right_distance_m,
                              WheelSpeed wheel_speed, int64_t left_ticks,
                              int64_t right_ticks, bool imu_valid,
                              float gyro_z_radps, float dt_s) {
  float dl, dr, ds, encoder_dtheta, dtheta, midpoint;
  s_state.left_ticks = left_ticks;
  s_state.right_ticks = right_ticks;
  s_state.left_speed_mps = wheel_speed.left_mps;
  s_state.right_speed_mps = wheel_speed.right_mps;
  if (!s_has_previous) {
    /* 第一次采样只建立基准，不把上电前的累计距离当作本次位移。 */
    s_previous_left_m = left_distance_m;
    s_previous_right_m = right_distance_m;
    s_has_previous = true;
    return;
  }
  dl = left_distance_m - s_previous_left_m;
  dr = right_distance_m - s_previous_right_m;
  s_previous_left_m = left_distance_m;
  s_previous_right_m = right_distance_m;
  if ((s_config == 0) || (s_config->wheel_base_m <= 0.0F) || (dt_s <= 0.0F)) {
    s_state.status_flags = 0U;
    return;
  }
  ds = (dl + dr) * 0.5F;
  /* 差速模型：两轮平均距离是车体平移，差值除以轮距是编码器角增量。 */
  encoder_dtheta = (dr - dl) / s_config->wheel_base_m;
  if (imu_valid && isfinite(gyro_z_radps)) {
    dtheta = (s_gyro_weight * gyro_z_radps * dt_s) +
             ((1.0F - s_gyro_weight) * encoder_dtheta);
    s_state.status_flags = ODOM_STATUS_VALID | ODOM_STATUS_IMU_FUSED;
  } else {
    /* IMU 不可用时仍保持编码器里程计运行，并向上位机标记降级。 */
    dtheta = encoder_dtheta;
    s_state.status_flags = ODOM_STATUS_VALID | ODOM_STATUS_DEGRADED_IMU;
  }
  /* 使用本次转角中点航向积分 x/y，减小转弯时的离散化误差。 */
  midpoint = s_state.yaw_rad + (dtheta * 0.5F);
  s_state.x_m += ds * cosf(midpoint);
  s_state.y_m += ds * sinf(midpoint);
  s_state.yaw_rad = wrap_pi(s_state.yaw_rad + dtheta);
  s_state.path_length_m += fabsf(ds);
  s_state.linear_mps = (wheel_speed.left_mps + wheel_speed.right_mps) * 0.5F;
  s_state.angular_radps = dtheta / dt_s;
}

OdometryState OdometryEstimator_Get(void) { return s_state; }
