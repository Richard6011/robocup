/* 浮点 PID 控制器，适用于固定周期的轮速闭环。 */
#ifndef PID_H
#define PID_H

typedef struct {
  float kp;                 /* 比例增益。 */
  float ki;                 /* 积分增益。 */
  float kd;                 /* 微分增益。 */
  float integral;           /* 当前积分累计值。 */
  float previous_error;     /* 上一个周期误差。 */
  float integral_limit;     /* 防止积分饱和的限幅。 */
  float output_limit;       /* 最终输出限幅。 */
  int initialized;          /* 是否已有上一个误差可用于微分。 */
} PidController;

/* 设置增益和限幅，并清零运行时状态。 */
void PID_Init(PidController *pid, float kp, float ki, float kd,
              float integral_limit, float output_limit);
/* 清除积分和微分历史，适用于停车或动作切换。 */
void PID_Reset(PidController *pid);
/* 计算一次输出；dt_s 非正时返回零。 */
float PID_Update(PidController *pid, float setpoint, float measurement, float dt_s);

#endif
