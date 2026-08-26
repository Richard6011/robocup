#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>

#include "car_types.h"

typedef struct {
  bool (*apply)(WheelPwm output);  /* 下发有符号 PWM。 */
  void (*stop)(void);              /* 硬件安全停止。 */
} MotorBackend;

/* 绑定电机后端，并立即执行安全停止。 */
void Motor_Init(const MotorBackend *backend);
/* 后端是否同时提供 apply 和 stop 回调。 */
bool Motor_IsBound(void);
/* 设置输出；如果急停锁存则拒绝非零输出。 */
bool Motor_SetOutput(WheelPwm output);
/* 可重复调用的正常/故障安全停止。 */
void Motor_StopSafe(void);
/* 锁存急停并立即停止；只有明确清除后才允许输出。 */
void Motor_EmergencyStop(void);
/* 清除急停锁存，但不会自动设置非零目标。 */
void Motor_ClearEmergencyStop(void);
bool Motor_IsEmergencyStopped(void);
WheelPwm Motor_GetLastOutput(void);

#endif
