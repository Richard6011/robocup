#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "car_types.h"

typedef struct {
  float kp;
  float ki;
  float kd;
  float integral_limit;
  float output_limit;
  float acceleration_limit_mps2;
  int16_t minimum_start_pwm;
} MotorControlConfig;

void MotorControl_Init(const MotorControlConfig *config);
void MotorControl_SetTarget(WheelSpeed target);
WheelSpeed MotorControl_GetTarget(void);
WheelSpeed MotorControl_GetMeasured(void);
bool MotorControl_Step(float dt_s);
void MotorControl_Stop(void);

#endif
