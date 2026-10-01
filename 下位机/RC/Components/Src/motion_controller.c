/* 离散动作控制：角度外环输出角速度，差速逻辑生成左右轮目标。 */
#include "motion_controller.h"

#include <math.h>
#include <string.h>

#include "car_config.h"
#include "pid.h"

static float s_wheel_base;
static PidController s_angle_pid;
static MotionControllerState s_state;
static MotionControllerTelemetry s_telemetry;
static uint8_t s_settle_count;
static float s_previous_heading;
static float s_turn_remaining;
/*
 * IMU relative_yaw 以上电静止校准完成时的朝向为 0。这里保存已经完成的
 * 90° 动作所对应的全局方向档位，禁止把视觉循迹结束瞬间的偏角带进目标。
 */
static float s_commanded_heading;
static MotionResult s_results[8];
static uint8_t s_result_read;
static uint8_t s_result_write;
static uint8_t s_result_count;

static float wrap_pi(float angle);
static uint8_t imu_ready(const ImuState *imu);
static uint8_t valid_action(uint8_t action);
static float clamp_speed(float speed_mps);
static void finish_action(uint8_t result);
static void make_wheel_target(float linear_mps, float angular_radps,
                              WheelSpeed *target);

void MotionController_Init(const ChassisConfig *chassis) {
  memset(&s_state, 0, sizeof(s_state));
  memset(&s_telemetry, 0, sizeof(s_telemetry));
  s_settle_count = 0U;
  s_result_read = s_result_write = s_result_count = 0U;
  s_previous_heading = s_turn_remaining = 0.0F;
  s_commanded_heading = 0.0F;
  s_wheel_base = (chassis != 0) ? chassis->wheel_base_m : 0.0F;
  PID_Init(&s_angle_pid, CAR_ANGLE_KP, CAR_ANGLE_KI, CAR_ANGLE_KD,
           CAR_ANGLE_INTEGRAL_LIMIT, CAR_ANGLE_OUTPUT_LIMIT_RADPS);
}

uint8_t MotionController_Start(const MotionActionCommand *command,
                               const ImuState *imu, float path_length_m) {
  float speed_mps;
  float turn_rad;

  if (command == 0) return 0U;
  if (command->action == MOTION_ACTION_STOP) {
    MotionController_Stop();
    return 1U;
  }
  if ((imu == 0) || !imu_ready(imu)) return 0U;
  if (!valid_action(command->action) || !isfinite(s_wheel_base) ||
      (s_wheel_base <= 0.0F) || !isfinite(path_length_m)) return 0U;

  speed_mps = (command->speed_mmps == 0U)
                  ? CAR_ACTION_DEFAULT_SPEED_MPS
                  : (float)command->speed_mmps / 1000.0F;
  speed_mps = clamp_speed(speed_mps);
  /* 预留一个终态槽给当前动作；上位机慢时拒绝新命令而非丢完成事件。 */
  if (s_result_count >= 7U) return 0U;
  if ((s_state.active != 0U) && (s_state.action == command->action) &&
      (command->distance_mm == 0U) && (s_state.distance_target_m == 0.0F) &&
      ((command->action <= MOTION_ACTION_BACKWARD) ||
       (command->action >= MOTION_ACTION_ROTATE_LEFT)) &&
      (fabsf(s_state.speed_mps) == speed_mps)) return 2U;
  s_telemetry.current_heading_rad = imu->relative_yaw_rad;
  finish_action(MOTION_RESULT_INTERRUPTED);
  s_state.action = command->action;
  s_state.quarter_turns = 0U;
  s_state.speed_mps = speed_mps;
  s_state.distance_start_m = path_length_m;
  s_state.distance_target_m = 0.0F;
  s_state.target_heading_rad = imu->relative_yaw_rad;
  s_previous_heading = imu->relative_yaw_rad;
  s_turn_remaining = 0.0F;
  s_state.settling = 0U;
  s_settle_count = 0U;
  if ((command->action == MOTION_ACTION_TURN_LEFT) ||
      (command->action == MOTION_ACTION_TURN_RIGHT)) {
    uint8_t turns = command->quarter_turns;
    float start_error;
    if (turns == 0U) turns = 1U;
    s_state.quarter_turns = turns;
    turn_rad = (float)turns * 1.57079632679F;
    if (command->action == MOTION_ACTION_TURN_RIGHT) turn_rad = -turn_rad;
    /*
     * 目标来自上电方向档位，而不是动作开始时的当前 yaw。例如初始方向为
     * 0°，视觉结束时实际为 +8°，右转仍以 -90° 为目标，需要转 -98°。
     */
    start_error = wrap_pi(imu->relative_yaw_rad - s_commanded_heading);
    s_turn_remaining = turn_rad - start_error;
    /* 极端偏差下仍保持调用方指定的左/右旋转方向。 */
    if (turn_rad > 0.0F) {
      while (s_turn_remaining <= 0.0F) s_turn_remaining += 6.28318530718F;
    } else {
      while (s_turn_remaining >= 0.0F) s_turn_remaining -= 6.28318530718F;
    }
    s_state.target_heading_rad = wrap_pi(s_commanded_heading + turn_rad);
    s_state.speed_mps = 0.0F;
  } else if (command->action == MOTION_ACTION_BACKWARD) {
    s_state.speed_mps = -speed_mps;
  }
  if (((command->action == MOTION_ACTION_FORWARD) ||
       (command->action == MOTION_ACTION_BACKWARD)) &&
      (command->distance_mm != 0U)) {
    s_state.distance_target_m = (float)command->distance_mm / 1000.0F;
    if (command->action == MOTION_ACTION_FORWARD) {
      /*
       * 15/20 cm 等有限前进锁定当前规划方向档位。实时 IMU 只反馈误差，
       * 不再把视觉循迹结束瞬间的 yaw 重新定义为本次动作目标。
       */
      s_state.target_heading_rad = s_commanded_heading;
    }
  }
  s_state.active = 1U;
  s_telemetry.current_heading_rad = imu->relative_yaw_rad;
  PID_Reset(&s_angle_pid);
  return 1U;
}

void MotionController_Stop(void) {
  finish_action(MOTION_RESULT_INTERRUPTED);
}

uint8_t MotionController_TakeResult(MotionResult *result) {
  if ((result == 0) || (s_result_count == 0U)) return 0U;
  *result = s_results[s_result_read];
  s_result_read = (uint8_t)((s_result_read + 1U) % 8U);
  --s_result_count;
  return 1U;
}

uint8_t MotionController_Update(float dt_s, const ImuState *imu,
                                float path_length_m, WheelSpeed *target) {
  float error;
  float angular_radps;
  float linear_mps;
  float turn_rate = 0.0F;

  if ((target == 0) || !isfinite(dt_s) || (dt_s <= 0.0F)) return 0U;
  target->left_mps = 0.0F;
  target->right_mps = 0.0F;
  if (s_state.active == 0U) return 1U;
  if (!imu_ready(imu)) {
    finish_action(MOTION_RESULT_IMU_UNAVAILABLE);
    return 0U;
  }
  s_telemetry.current_heading_rad = imu->relative_yaw_rad;

  if ((s_state.distance_target_m > 0.0F) &&
      ((path_length_m - s_state.distance_start_m) >= s_state.distance_target_m)) {
    finish_action(MOTION_RESULT_DONE);
    return 1U;
  }

  linear_mps = s_state.speed_mps;
  error = wrap_pi(s_state.target_heading_rad - imu->relative_yaw_rad);
  if ((s_state.action == MOTION_ACTION_ROTATE_LEFT) ||
      (s_state.action == MOTION_ACTION_ROTATE_RIGHT)) {
    linear_mps = 0.0F;
    turn_rate = fminf(2.0F * s_state.speed_mps / s_wheel_base,
                     CAR_ANGLE_OUTPUT_LIMIT_RADPS);
    if (s_state.action == MOTION_ACTION_ROTATE_RIGHT) turn_rate = -turn_rate;
    /* 连续推进参考航向，陀螺仪纠偏；限制参考领先量防止滞后时积累整圈误差。 */
    error = fmaxf(-0.35F, fminf(0.35F, error + turn_rate * dt_s));
    s_state.target_heading_rad = wrap_pi(imu->relative_yaw_rad + error);
  } else if ((s_state.action == MOTION_ACTION_TURN_LEFT) ||
             (s_state.action == MOTION_ACTION_TURN_RIGHT)) {
    /* 用相邻yaw增量累计，N×90°保持指定方向，不被±pi折叠成最短路径。 */
    s_turn_remaining -= wrap_pi(imu->relative_yaw_rad - s_previous_heading);
    s_previous_heading = imu->relative_yaw_rad;
    error = s_turn_remaining;
    if ((fabsf(error) <= CAR_ANGLE_TOLERANCE_RAD) &&
        (fabsf(imu->gyro_radps[2]) <= CAR_ANGLE_SETTLE_GYRO_RADPS)) {
      if (s_settle_count < CAR_ANGLE_SETTLE_CYCLES) ++s_settle_count;
    } else {
      s_settle_count = 0U;
    }
    s_state.settling = (s_settle_count != 0U) ? 1U : 0U;
    if (s_settle_count >= CAR_ANGLE_SETTLE_CYCLES) {
      finish_action(MOTION_RESULT_DONE);
      return 1U;
    }
  }

  angular_radps = turn_rate + PID_Update(&s_angle_pid, error, 0.0F, dt_s);
  angular_radps = fmaxf(-CAR_ANGLE_OUTPUT_LIMIT_RADPS,
                       fminf(CAR_ANGLE_OUTPUT_LIMIT_RADPS, angular_radps));
  s_telemetry.active = s_state.active;
  s_telemetry.action = s_state.action;
  s_telemetry.target_heading_rad = s_state.target_heading_rad;
  s_telemetry.current_heading_rad = imu->relative_yaw_rad;
  s_telemetry.heading_error_rad = error;
  s_telemetry.angular_output_radps = angular_radps;
  make_wheel_target(linear_mps, angular_radps, target);
  return 1U;
}


uint8_t MotionController_IsActive(void) { return s_state.active; }

MotionControllerState MotionController_GetState(void) { return s_state; }

MotionControllerTelemetry MotionController_GetTelemetry(void) {
  return s_telemetry;
}

void MotionController_SetAnglePidGains(float kp, float ki, float kd) {
  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
      (kp < 0.0F) || (ki < 0.0F) || (kd < 0.0F)) return;
  PID_Init(&s_angle_pid, kp, ki, kd, CAR_ANGLE_INTEGRAL_LIMIT,
           CAR_ANGLE_OUTPUT_LIMIT_RADPS);
}

static float wrap_pi(float angle) {
  while (angle > 3.14159265359F) angle -= 6.28318530718F;
  while (angle < -3.14159265359F) angle += 6.28318530718F;
  return angle;
}

static uint8_t imu_ready(const ImuState *imu) {
  uint32_t required = IMU_STATUS_VALID | IMU_STATUS_CALIBRATED;
  return (imu != 0) && ((imu->status_flags & required) == required) &&
         isfinite(imu->relative_yaw_rad) && isfinite(imu->gyro_radps[2]);
}

static uint8_t valid_action(uint8_t action) {
  return (action >= MOTION_ACTION_FORWARD) &&
         (action <= MOTION_ACTION_ROTATE_RIGHT);
}

static void finish_action(uint8_t result) {
  if ((result == MOTION_RESULT_DONE) &&
      ((s_state.action == MOTION_ACTION_TURN_LEFT) ||
       (s_state.action == MOTION_ACTION_TURN_RIGHT))) {
    /* 只有确实完成的动作才推进方向档位；中断或 IMU 故障不能提交。 */
    s_commanded_heading = s_state.target_heading_rad;
  }
  if ((s_state.active != 0U) &&
      ((s_state.distance_target_m > 0.0F) ||
       (s_state.action == MOTION_ACTION_TURN_LEFT) ||
       (s_state.action == MOTION_ACTION_TURN_RIGHT))) {
    MotionResult *event = &s_results[s_result_write];
    event->action = s_state.action;
    event->quarter_turns = s_state.quarter_turns;
    event->result = result;
    event->final_heading_rad = s_telemetry.current_heading_rad;
    event->target_heading_rad = s_state.target_heading_rad;
    s_result_write = (uint8_t)((s_result_write + 1U) % 8U);
    ++s_result_count;
  }
  memset(&s_state, 0, sizeof(s_state));
  memset(&s_telemetry, 0, sizeof(s_telemetry));
  s_settle_count = 0U;
  PID_Reset(&s_angle_pid);
}

static float clamp_speed(float speed_mps) {
  if (speed_mps < 0.0F) return 0.0F;
  if (speed_mps > CAR_ACTION_MAX_SPEED_MPS) return CAR_ACTION_MAX_SPEED_MPS;
  return speed_mps;
}

static void make_wheel_target(float linear_mps, float angular_radps,
                              WheelSpeed *target) {
  float largest;
  float scale;

  target->left_mps = linear_mps - (angular_radps * s_wheel_base * 0.5F);
  target->right_mps = linear_mps + (angular_radps * s_wheel_base * 0.5F);
  largest = fmaxf(fabsf(target->left_mps), fabsf(target->right_mps));
  if (largest > CAR_ACTION_MAX_SPEED_MPS) {
    scale = CAR_ACTION_MAX_SPEED_MPS / largest;
    target->left_mps *= scale;
    target->right_mps *= scale;
  }
}
