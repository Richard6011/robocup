/* 双轮电机控制接口及 PID 参数。 */
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "car_types.h"

typedef struct {
  float kp;                         /* 比例系数。 */
  float ki;                         /* 积分系数。 */
  float kd;                         /* 微分系数。 */
  float integral_limit;             /* 积分项绝对值上限。 */
  float output_limit;               /* PWM 输出绝对值上限。 */
  float acceleration_limit_mps2;    /* 目标速度斜坡限制。 */
  int16_t minimum_start_pwm;        /* 克服静摩擦的最小启动 PWM。 */
} MotorControlConfig;

/* 初始化 PID 和电机驱动，默认目标速度为零。 */
void MotorControl_Init(const MotorControlConfig *config);
/* 设置左右轮目标速度；实际输出会在 MotorControl_Step 中更新。 */
void MotorControl_SetTarget(WheelSpeed target);
WheelSpeed MotorControl_GetTarget(void);
WheelSpeed MotorControl_GetMeasured(void);
/* 以固定控制周期执行编码器采样、PID 和 PWM 输出。 */
bool MotorControl_Step(float dt_s);
/* 立即清零目标、PID 积分并调用驱动层安全停止。 */
void MotorControl_Stop(void);

#endif
