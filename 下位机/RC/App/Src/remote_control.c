/*
 * 远程控制安全状态机。
 * 配置有效时上电直接进入 ARMED，目标速度仍为零；显式故障进入 FAULT。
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
  /* 配置有效时上电直接开放速度命令，但目标速度为零，不会自动启动电机。 */
  s_remote.state = config_valid ? REMOTE_ARMED : REMOTE_READY;
  /* boot_id 标识本次启动会话，供 HELLO/ARM_REQUEST 配对使用。 */
  s_remote.boot_id = boot_id;
  /* 配置无效时仍允许通信和显示，但拒绝进入 ARMED。 */
  s_remote.config_valid = config_valid;
  /* 记录初始化时间，便于诊断链路活动。 */
  s_remote.last_rx_us = now_us;
}

void RemoteControl_OnHello(uint64_t now_us) {
  /* HELLO 只刷新链路活动时间，不直接产生运动输出。 */
  s_remote.last_rx_us = now_us;
}

void RemoteControl_Enable(uint64_t now_us) {
  /* 保留旧接口兼容性；当前有效配置上电已经是 ARMED，调用不会启动电机。 */
  if (s_remote.state == REMOTE_DISABLED) {
    s_remote.state = REMOTE_READY;
    s_remote.last_rx_us = now_us;
  }
}

void RemoteControl_Disable(uint64_t now_us) {
  /* DISABLED 是不上电机的安全状态。 */
  s_remote.state = REMOTE_DISABLED;
  s_remote.last_rx_us = now_us;
  /* 清除运行时信息，但保留 boot_id 和配置有效标志。 */
  s_remote.command_saturated = false;
}

UartAckResult RemoteControl_RequestArm(uint32_t boot_id, uint64_t now_us) {
  /* boot_id 只用于确认当前启动会话，CMD_VEL 不携带认证字段。 */
  s_remote.last_rx_us = now_us;
  if (boot_id != s_remote.boot_id) {
    /* 错误 boot_id 通常表示上位机仍使用旧 MCU 会话。 */
    return UART_ACK_DENIED_STATE;
  }
  if (!s_remote.config_valid) {
    /* 机械参数或电机/编码器后端未绑定时禁止 ARM。 */
    return UART_ACK_DENIED_CONFIG;
  }
  if (s_remote.state == REMOTE_ARMED) {
    /* 上电已是 ARMED 时，ARM_REQUEST 保持幂等，便于 ROS 正常建链。 */
    return UART_ACK_OK;
  }
  if (s_remote.state != REMOTE_READY) {
    /* 只允许从 READY 进入 ARMED，避免故障状态误放行。 */
    return UART_ACK_DENIED_STATE;
  }
  /* 通过全部检查后才开放 CMD_VEL 控制路径。 */
  s_remote.state = REMOTE_ARMED;
  return UART_ACK_OK;
}

void RemoteControl_Disarm(uint64_t now_us) {
  /* FAULT 不允许被普通 DISARM 清除，防止掩盖故障根因。 */
  if ((s_remote.state != REMOTE_DISABLED) && (s_remote.state != REMOTE_FAULT))
    s_remote.state = REMOTE_READY;
  s_remote.last_rx_us = now_us;
  s_remote.command_saturated = false;
}

UartAckResult RemoteControl_AcceptCommand(const RemoteVelocityCommand *command,
                                         const ChassisConfig *chassis,
                                         WheelSpeed *wheel_target) {
  float linear, angular, largest, scale = 1.0F;
  if ((command == 0) || (chassis == 0) || (wheel_target == 0)) {
    /* 指针非法时不能继续读取外部输入。 */
    return UART_ACK_BAD_PAYLOAD;
  }
  s_remote.last_rx_us = command->received_us;
  if (s_remote.state != REMOTE_ARMED) {
    /* READY 只能等待 ARM，DISABLED/FAULT 均不接收速度命令。 */
    return UART_ACK_DENIED_STATE;
  }
  if (!isfinite(command->linear_x_mps) || !isfinite(command->angular_z_radps)) {
    /* NaN/Inf 会污染 PID 和 PWM，必须在控制环入口拒绝。 */
    return UART_ACK_BAD_PAYLOAD;
  }
  linear = command->linear_x_mps;
  angular = command->angular_z_radps;
  s_remote.command_saturated = false;
  /* v 和 w 使用同一缩放因子，保证限幅后仍保持原有曲率。 */
  if (absolute(linear) > CAR_MAX_LINEAR_MPS) {
    /* 记录线速度限幅比例。 */
    scale = CAR_MAX_LINEAR_MPS / absolute(linear);
  }
  if ((absolute(angular) > CAR_MAX_ANGULAR_RADPS) &&
      ((CAR_MAX_ANGULAR_RADPS / absolute(angular)) < scale)) {
    /* 角速度同样使用整体缩放，保持车辆曲率。 */
    scale = CAR_MAX_ANGULAR_RADPS / absolute(angular);
  }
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
    /* 轮距引起单轮超限时，两侧同步缩放，避免突然偏转。 */
    scale = CAR_MAX_LINEAR_MPS / largest;
    wheel_target->left_mps *= scale;
    wheel_target->right_mps *= scale;
    s_remote.command_saturated = true;
  }
  return UART_ACK_OK;
}

void RemoteControl_EnterFault(void) {
  s_remote.state = REMOTE_FAULT;
}

void RemoteControl_ClearFault(uint64_t now_us) {
  s_remote.state = REMOTE_READY;
  s_remote.last_rx_us = now_us;
}

void RemoteControl_SetConfigValid(bool valid) { s_remote.config_valid = valid; }
RemoteControlSnapshot RemoteControl_GetSnapshot(void) { return s_remote; }
