#include "motor.h"

static const MotorBackend *s_backend;
static WheelPwm s_last_output;
static volatile bool s_emergency_stopped;

static int16_t clamp_pwm(int16_t value) {
  /* 通用层再次限幅，防止上层配置或通信异常越过驱动范围。 */
  if (value > 1000) {
    return 1000;
  }
  if (value < -1000) {
    return -1000;
  }
  return value;
}

void Motor_Init(const MotorBackend *backend) {
  s_backend = backend;
  s_last_output.left = 0;
  s_last_output.right = 0;
  s_emergency_stopped = false;
  Motor_StopSafe();
}

bool Motor_IsBound(void) {
  return (s_backend != 0) && (s_backend->apply != 0) && (s_backend->stop != 0);
}

bool Motor_SetOutput(WheelPwm output) {
  bool applied;
  if (s_emergency_stopped) {
    Motor_StopSafe();
    return false;
  }
  /* 急停锁存检查必须先于后端调用。 */
  output.left = clamp_pwm(output.left);
  output.right = clamp_pwm(output.right);
  if (!Motor_IsBound()) {
    return false;
  }
  applied = s_backend->apply(output);
  /*
   * FaultTask可能在首次检查后抢占本任务并锁存急停。再次检查可保证
   * 被抢占的旧控制周期不会在故障处理返回后重新留下非零PWM。
   */
  if (s_emergency_stopped) {
    s_backend->stop();
    s_last_output.left = 0;
    s_last_output.right = 0;
    return false;
  }
  if (applied) {
    s_last_output = output;
  } else {
    /* 后端失败时其契约要求安全停止，软件快照也必须同步归零。 */
    s_last_output.left = 0;
    s_last_output.right = 0;
  }
  return applied;
}

void Motor_StopSafe(void) {
  /* 无论后端是否绑定，都先清除软件保存的输出快照。 */
  s_last_output.left = 0;
  s_last_output.right = 0;
  if ((s_backend != 0) && (s_backend->stop != 0)) {
    s_backend->stop();
  }
}

void Motor_EmergencyStop(void) {
  /* 急停是锁存状态，避免下一次控制周期又重新输出 PWM。 */
  s_emergency_stopped = true;
  Motor_StopSafe();
}

void Motor_ClearEmergencyStop(void) {
  Motor_StopSafe();
  s_emergency_stopped = false;
}

bool Motor_IsEmergencyStopped(void) {
  return s_emergency_stopped;
}

WheelPwm Motor_GetLastOutput(void) {
  return s_last_output;
}
