/* 双轮电机控制接口及 PID 参数。 */
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "car_types.h"

typedef struct {
  float kp;                         /* 比例系数。 */
  float ki;                         /* 积分系数。 */
  float kd;                         /* 微分系数。 */
  float diff_kp;                    /* 左右差速比例系数。 */
  float diff_ki;                    /* 左右差速积分系数。 */
  float diff_kd;                    /* 左右差速微分系数。 */
  float integral_limit;             /* 积分项绝对值上限。 */
  float diff_output_limit;          /* 差速 PWM 输出绝对值上限。 */
  float output_limit;               /* PWM 输出绝对值上限。 */
  float acceleration_limit_mps2;    /* 目标速度斜坡限制。 */
  int16_t minimum_start_pwm;        /* 克服静摩擦的最小启动 PWM。 */
  float feedforward_pwm;            /* 非零速度的静摩擦前馈基值。 */
  float feedforward_pwm_per_mps;    /* 随目标速度增加的前馈斜率。 */
} MotorControlConfig;

typedef struct {
  float speed_target_mps;
  float speed_measured_mps;
  float diff_target_mps;
  float diff_measured_mps;
  float speed_output_pwm;
  float diff_output_pwm;
} MotorControlLoopState;

/* 初始化 PID 和电机驱动，默认目标速度为零。 */
void MotorControl_Init(const MotorControlConfig *config);
/* 运行时更新PID增益并清除积分历史，供受控调参接口使用。 */
void MotorControl_SetPidGains(float kp, float ki, float kd);
void MotorControl_SetDifferentialPidGains(float kp, float ki, float kd);
void MotorControl_SetFeedforward(float base_pwm, float pwm_per_mps);
/* 设置左右轮目标速度；实际输出会在 MotorControl_Step 中更新。 */
void MotorControl_SetTarget(WheelSpeed target);
WheelSpeed MotorControl_GetTarget(void);
WheelSpeed MotorControl_GetMeasured(void);
MotorControlLoopState MotorControl_GetLoopState(void);
/* 以固定控制周期执行编码器采样、PID和PWM输出；瞬态采样失败保留旧输出并返回false。 */
bool MotorControl_Step(float dt_s);
/* 立即清零目标、PID 积分并调用驱动层安全停止。 */
void MotorControl_Stop(void);

#endif
