#include "motor_control.h"

#include <math.h>

#include "encoder.h"
#include "motor.h"
#include "pid.h"

static MotorControlConfig s_config;
static PidController s_left_pid;
static PidController s_right_pid;
static WheelSpeed s_requested;
static WheelSpeed s_ramped;
static WheelSpeed s_measured;

static float ramp(float current, float target, float maximum_step) {
  float delta = target - current;
  if (delta > maximum_step) {
    delta = maximum_step;
  } else if (delta < -maximum_step) {
    delta = -maximum_step;
  }
  return current + delta;
}

static int16_t output_to_pwm(float output, float target, int16_t minimum_start_pwm) {
  int16_t pwm = (int16_t)output;

  if (target == 0.0F) {
    return 0;
  }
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
  PID_Init(&s_left_pid, s_config.kp, s_config.ki, s_config.kd,
           s_config.integral_limit, s_config.output_limit);
  PID_Init(&s_right_pid, s_config.kp, s_config.ki, s_config.kd,
           s_config.integral_limit, s_config.output_limit);
  MotorControl_Stop();
}

void MotorControl_SetTarget(WheelSpeed target) {
  s_requested = target;
}

WheelSpeed MotorControl_GetTarget(void) {
  return s_requested;
}

WheelSpeed MotorControl_GetMeasured(void) {
  return s_measured;
}

bool MotorControl_Step(float dt_s) {
  WheelPwm pwm;
  float maximum_step;
  float left_output;
  float right_output;

  if (dt_s <= 0.0F) {
    return false;
  }
  if (!Encoder_Update(dt_s) && Encoder_IsBound()) {
    MotorControl_Stop();
    return false;
  }
  s_measured = Encoder_GetSpeed();
  maximum_step = s_config.acceleration_limit_mps2 * dt_s;
  s_ramped.left_mps = ramp(s_ramped.left_mps, s_requested.left_mps, maximum_step);
  s_ramped.right_mps = ramp(s_ramped.right_mps, s_requested.right_mps, maximum_step);

  left_output = PID_Update(&s_left_pid, s_ramped.left_mps, s_measured.left_mps, dt_s);
  right_output = PID_Update(&s_right_pid, s_ramped.right_mps, s_measured.right_mps, dt_s);
  pwm.left = output_to_pwm(left_output, s_ramped.left_mps, s_config.minimum_start_pwm);
  pwm.right = output_to_pwm(right_output, s_ramped.right_mps, s_config.minimum_start_pwm);
  return Motor_SetOutput(pwm) || !Motor_IsBound();
}

void MotorControl_Stop(void) {
  s_requested.left_mps = 0.0F;
  s_requested.right_mps = 0.0F;
  s_ramped = s_requested;
  PID_Reset(&s_left_pid);
  PID_Reset(&s_right_pid);
  Motor_StopSafe();
}
