/* 通用位置式 PID：积分和输出均限幅，适合电机速度闭环。 */
#include "pid.h"

static float clampf(float value, float limit) {
  /* limit 为绝对值上限，正负输出保持对称。 */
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
  /* 参数集中复制到实例，运行时不再依赖调用者的临时配置结构。 */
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
  /* 停车时必须清除积分，否则下一次启动可能产生瞬时大输出。 */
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

  /* 误差定义为目标减反馈；正误差对应正向控制输出。 */
  error = setpoint - measurement;
  /* 先限制积分累计，再参与输出，避免长时间饱和后的积分冲击。 */
  pid->integral = clampf(pid->integral + (error * dt_s), pid->integral_limit);
  if (pid->initialized != 0) {
    derivative = (error - pid->previous_error) / dt_s;
  }
  pid->previous_error = error;
  pid->initialized = 1;

  /* 首个周期没有历史误差，微分项保持为零以避免启动尖峰。 */
  output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);
  return clampf(output, pid->output_limit);
}
