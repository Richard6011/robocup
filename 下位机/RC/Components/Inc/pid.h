#ifndef PID_H
#define PID_H

typedef struct {
  float kp;
  float ki;
  float kd;
  float integral;
  float previous_error;
  float integral_limit;
  float output_limit;
  int initialized;
} PidController;

void PID_Init(PidController *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit);
void PID_Reset(PidController *pid);
float PID_Update(PidController *pid, float setpoint, float measurement, float dt_s);

#endif
