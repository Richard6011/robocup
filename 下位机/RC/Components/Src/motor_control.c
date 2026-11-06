/* 双轮速度控制：总速度 PID 与左右差速 PID 组合输出。 */
#include "motor_control.h"

#include <math.h>
#include <string.h>

#include "encoder.h"
#include "motor.h"
#include "pid.h"

static MotorControlConfig s_config;
static PidController s_speed_pid;
static PidController s_diff_pid;
static WheelSpeed s_requested;
static WheelSpeed s_ramped;
static WheelSpeed s_measured;
static MotorControlLoopState s_loop_state;

static float ramp(float current, float target, float maximum_step) {
  /* 每个控制周期最多改变 maximum_step，避免突然施加大扭矩。 */
  float delta = target - current;
  if (delta > maximum_step) {
    delta = maximum_step;
  } else if (delta < -maximum_step) {
    delta = -maximum_step;
  }
  return current + delta;
}

static int16_t output_to_pwm(float output, float target, int16_t minimum_start_pwm,
                             float feedforward_pwm,
                             float feedforward_pwm_per_mps) {
  float command = output;
  int16_t pwm;

  if (target == 0.0F) {
    /* 目标为零时直接输出零，不让启动死区逻辑残留制动力。 */
    return 0;
  }
  if (feedforward_pwm > 0.0F) {
    command += (target > 0.0F ? 1.0F : -1.0F) *
               (feedforward_pwm + feedforward_pwm_per_mps * fabsf(target));
  }
  pwm = (int16_t)command;
  if ((pwm > 0) && (pwm < minimum_start_pwm)) {
    pwm = minimum_start_pwm;
  } else if ((pwm < 0) && (pwm > -minimum_start_pwm)) {
    pwm = (int16_t)-minimum_start_pwm;
  }
  if (pwm > 1000) {
    pwm = 1000;
  } else if (pwm < -1000) {
    pwm = -1000;
  }
  return pwm;
}

void MotorControl_Init(const MotorControlConfig *config) {
  if (config != 0) {
    s_config = *config;
  }
  PID_Init(&s_speed_pid, s_config.kp, s_config.ki, s_config.kd,
           s_config.integral_limit, s_config.output_limit);
  PID_Init(&s_diff_pid, s_config.diff_kp, s_config.diff_ki, s_config.diff_kd,
           s_config.integral_limit, s_config.diff_output_limit);
  MotorControl_Stop();
}

void MotorControl_SetPidGains(float kp, float ki, float kd) {
  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
      (kp < 0.0F) || (ki < 0.0F) || (kd < 0.0F)) return;
  s_config.kp = kp;
  s_config.ki = ki;
  s_config.kd = kd;
  PID_Init(&s_speed_pid, s_config.kp, s_config.ki, s_config.kd,
           s_config.integral_limit, s_config.output_limit);
}

void MotorControl_SetDifferentialPidGains(float kp, float ki, float kd) {
  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
      (kp < 0.0F) || (ki < 0.0F) || (kd < 0.0F)) return;
  s_config.diff_kp = kp;
  s_config.diff_ki = ki;
  s_config.diff_kd = kd;
  PID_Init(&s_diff_pid, s_config.diff_kp, s_config.diff_ki, s_config.diff_kd,
           s_config.integral_limit, s_config.diff_output_limit);
}

void MotorControl_SetFeedforward(float base_pwm, float pwm_per_mps) {
  if (!isfinite(base_pwm) || !isfinite(pwm_per_mps) ||
      (base_pwm < 0.0F) || (pwm_per_mps < 0.0F)) return;
  s_config.feedforward_pwm = base_pwm;
  s_config.feedforward_pwm_per_mps = pwm_per_mps;
}

void MotorControl_SetTarget(WheelSpeed target) {
  /* 这里只保存请求值，斜坡和 PID 统一在固定周期中处理。 */
  s_requested = target;
}

WheelSpeed MotorControl_GetTarget(void) {
  return s_requested;
}

WheelSpeed MotorControl_GetMeasured(void) {
  return s_measured;
}

MotorControlLoopState MotorControl_GetLoopState(void) { return s_loop_state; }

bool MotorControl_Step(float dt_s) {
  WheelPwm pwm;
  float maximum_step;
  float speed_target;
  float diff_target;
  float speed_measured;
  float diff_measured;
  float speed_output;
  float diff_output;

  if (dt_s <= 0.0F) {
    return false;
  }
  /* 单次编码器采样失败时保留上一周期PWM和反馈，不更新PID。
   * 上层按连续失败次数决定是否故障，避免接触抖动直接锁死整车。 */
  if (!Encoder_Update(dt_s) && Encoder_IsBound()) {
    return false;
  }
  s_measured = Encoder_GetSpeed();
  maximum_step = s_config.acceleration_limit_mps2 * dt_s;
  s_ramped.left_mps = ramp(s_ramped.left_mps, s_requested.left_mps, maximum_step);
  s_ramped.right_mps = ramp(s_ramped.right_mps, s_requested.right_mps, maximum_step);

  /* 先调平均速度，再调左右差速；角度外环只改变差速目标。 */
  speed_target = (s_ramped.left_mps + s_ramped.right_mps) * 0.5F;
  diff_target = s_ramped.left_mps - s_ramped.right_mps;
  speed_measured = (s_measured.left_mps + s_measured.right_mps) * 0.5F;
  diff_measured = s_measured.left_mps - s_measured.right_mps;
  speed_output = PID_Update(&s_speed_pid, speed_target, speed_measured, dt_s);
  diff_output = PID_Update(&s_diff_pid, diff_target, diff_measured, dt_s);
  s_loop_state.speed_target_mps = speed_target;
  s_loop_state.speed_measured_mps = speed_measured;
  s_loop_state.diff_target_mps = diff_target;
  s_loop_state.diff_measured_mps = diff_measured;
  s_loop_state.speed_output_pwm = speed_output;
  s_loop_state.diff_output_pwm = diff_output;
  pwm.left = output_to_pwm(speed_output + (diff_output * 0.5F), s_ramped.left_mps,
                           s_config.minimum_start_pwm,
                           s_config.feedforward_pwm,
                           s_config.feedforward_pwm_per_mps);
  pwm.right = output_to_pwm(speed_output - (diff_output * 0.5F), s_ramped.right_mps,
                            s_config.minimum_start_pwm,
                            s_config.feedforward_pwm,
                            s_config.feedforward_pwm_per_mps);
  return Motor_SetOutput(pwm) || !Motor_IsBound();
}

void MotorControl_Stop(void) {
  s_requested.left_mps = 0.0F;
  s_requested.right_mps = 0.0F;
  s_ramped = s_requested;
  memset(&s_loop_state, 0, sizeof(s_loop_state));
  PID_Reset(&s_speed_pid);
  PID_Reset(&s_diff_pid);
  Motor_StopSafe();
}
