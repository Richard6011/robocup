/*
 * 远程控制安全状态机。
 * 状态按 DISABLED -> READY -> ARMED 开放，故障或通信超时进入 FAULT。
 * 速度命令采用最新值覆盖策略，不在状态机中排队历史命令。
 */
#include "remote_control.h"

#include <math.h>
#include <string.h>

#include "car_config.h"

static RemoteControlSnapshot s_remote;

static float absolute(float value) { return value < 0.0F ? -value : value; }

void RemoteControl_Init(uint32_t boot_id, bool config_valid, uint64_t now_us) {
  /* 清空旧会话，确保复位后不会继承上一次的目标速度或故障上下文。 */
  memset(&s_remote, 0, sizeof(s_remote));
  s_remote.state = REMOTE_DISABLED;
  s_remote.boot_id = boot_id;
  s_remote.config_valid = config_valid;
  s_remote.last_rx_us = now_us;
}

void RemoteControl_OnHello(uint64_t now_us) {
  s_remote.last_rx_us = now_us;
}

void RemoteControl_Enable(uint64_t now_us) {
  /* K2 短按只完成物理使能，不直接启动电机。 */
  if (s_remote.state == REMOTE_DISABLED) {
    s_remote.state = REMOTE_READY;
    s_remote.last_rx_us = now_us;
  }
}

void RemoteControl_Disable(uint64_t now_us) {
  /* DISABLED 是不上电机的安全状态；清零命令时间可避免误触发旧超时。 */
  s_remote.state = REMOTE_DISABLED;
  s_remote.last_rx_us = now_us;
  /* 先记录收到命令，再逐项判断原因，便于状态页显示通信仍然活跃。 */
  s_remote.last_command_us = 0U;
  s_remote.command_saturated = false;
}

UartAckResult RemoteControl_RequestArm(uint32_t boot_id, uint64_t now_us) {
  /* boot_id 只用于确认当前启动会话，CMD_VEL 不携带认证字段。 */
  s_remote.last_rx_us = now_us;
  if (boot_id != s_remote.boot_id) return UART_ACK_DENIED_STATE;
  if (!s_remote.config_valid) return UART_ACK_DENIED_CONFIG;
  if (s_remote.state != REMOTE_READY) return UART_ACK_DENIED_STATE;
  s_remote.state = REMOTE_ARMED;
  s_remote.last_command_us = now_us;
  return UART_ACK_OK;
}

void RemoteControl_Disarm(uint64_t now_us) {
  if ((s_remote.state != REMOTE_DISABLED) && (s_remote.state != REMOTE_FAULT))
    s_remote.state = REMOTE_READY;
  s_remote.last_rx_us = now_us;
  s_remote.last_command_us = 0U;
  s_remote.command_saturated = false;
}

UartAckResult RemoteControl_AcceptCommand(const RemoteVelocityCommand *command,
                                         const ChassisConfig *chassis,
                                         WheelSpeed *wheel_target) {
  float linear, angular, largest, scale = 1.0F;
  if ((command == 0) || (chassis == 0) || (wheel_target == 0)) return UART_ACK_BAD_PAYLOAD;
  s_remote.last_rx_us = command->received_us;
  if (s_remote.state != REMOTE_ARMED) return UART_ACK_DENIED_STATE;
  if (!isfinite(command->linear_x_mps) || !isfinite(command->angular_z_radps))
    return UART_ACK_BAD_PAYLOAD;
  linear = command->linear_x_mps;
  angular = command->angular_z_radps;
  s_remote.command_saturated = false;
  /* v 和 w 使用同一缩放因子，保证限幅后仍保持原有曲率。 */
  if (absolute(linear) > CAR_MAX_LINEAR_MPS)
    scale = CAR_MAX_LINEAR_MPS / absolute(linear);
  if ((absolute(angular) > CAR_MAX_ANGULAR_RADPS) &&
      ((CAR_MAX_ANGULAR_RADPS / absolute(angular)) < scale))
    scale = CAR_MAX_ANGULAR_RADPS / absolute(angular);
  if (scale < 1.0F) {
    linear *= scale;
    angular *= scale;
    s_remote.command_saturated = true;
  }
  /* ROS 约定正 angular.z 左转：左轮减速，右轮加速。 */
  wheel_target->left_mps = linear - angular * chassis->wheel_base_m * 0.5F;
  wheel_target->right_mps = linear + angular * chassis->wheel_base_m * 0.5F;
  largest = absolute(wheel_target->left_mps);
  if (absolute(wheel_target->right_mps) > largest) largest = absolute(wheel_target->right_mps);
  /* 角速度与轮距组合后还可能使单轮超限，再做一次整体缩放。 */
  if (largest > CAR_MAX_LINEAR_MPS) {
    scale = CAR_MAX_LINEAR_MPS / largest;
    wheel_target->left_mps *= scale;
    wheel_target->right_mps *= scale;
    s_remote.command_saturated = true;
  }
  s_remote.last_command_us = command->received_us;
  return UART_ACK_OK;
}

bool RemoteControl_Service(uint64_t now_us) {
  /* 只对 ARMED 启用看门狗；READY/DISABLED 不会因无命令进入故障。 */
  if ((s_remote.state == REMOTE_ARMED) &&
      ((now_us - s_remote.last_command_us) > (uint64_t)CAR_COMMAND_TIMEOUT_MS * 1000ULL)) {
    s_remote.state = REMOTE_FAULT;
    return true;
  }
  return false;
}

void RemoteControl_EnterFault(void) {
  s_remote.state = REMOTE_FAULT;
}

void RemoteControl_ClearFault(uint64_t now_us) {
  s_remote.state = REMOTE_DISABLED;
  s_remote.last_rx_us = now_us;
}

void RemoteControl_SetConfigValid(bool valid) { s_remote.config_valid = valid; }
RemoteControlSnapshot RemoteControl_GetSnapshot(void) { return s_remote; }
