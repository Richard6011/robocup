#include "pid.h"

static float clampf(float value, float limit) {
  if (value > limit) {
    return limit;
  }
  if (value < -limit) {
    return -limit;
  }
  return value;
}

void PID_Init(PidController *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit) {
  if (pid == 0) {
    return;
  }
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->integral_limit = integral_limit;
  pid->output_limit = output_limit;
  PID_Reset(pid);
}

void PID_Reset(PidController *pid) {
  if (pid == 0) {
    return;
  }
  pid->integral = 0.0F;
  pid->previous_error = 0.0F;
  pid->initialized = 0;
}

float PID_Update(PidController *pid, float setpoint, float measurement, float dt_s) {
  float error;
  float derivative = 0.0F;
  float output;

  if ((pid == 0) || (dt_s <= 0.0F)) {
    return 0.0F;
  }

  error = setpoint - measurement;
  pid->integral = clampf(pid->integral + (error * dt_s), pid->integral_limit);
  if (pid->initialized != 0) {
    derivative = (error - pid->previous_error) / dt_s;
  }
  pid->previous_error = error;
  pid->initialized = 1;

  output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);
  return clampf(output, pid->output_limit);
}
