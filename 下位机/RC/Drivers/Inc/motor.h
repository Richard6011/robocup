#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>

#include "car_types.h"

typedef struct {
  bool (*apply)(WheelPwm output);
  void (*stop)(void);
} MotorBackend;

void Motor_Init(const MotorBackend *backend);
bool Motor_IsBound(void);
bool Motor_SetOutput(WheelPwm output);
void Motor_StopSafe(void);
void Motor_EmergencyStop(void);
void Motor_ClearEmergencyStop(void);
bool Motor_IsEmergencyStopped(void);
WheelPwm Motor_GetLastOutput(void);

#endif
