#include "remote_control.h"

#include <math.h>
#include <string.h>

#include "car_config.h"

static RemoteControlSnapshot s_remote;
static bool s_has_command_sequence;
static uint32_t s_arm_generation;

static float absolute(float value) { return value < 0.0F ? -value : value; }

void RemoteControl_Init(uint32_t boot_id, bool config_valid, uint64_t now_us) {
  memset(&s_remote, 0, sizeof(s_remote));
  s_remote.state = REMOTE_DISCONNECTED;
  s_remote.boot_id = boot_id;
  s_remote.config_valid = config_valid;
  s_remote.last_rx_us = now_us;
  s_has_command_sequence = false;
  s_arm_generation = 0U;
}

void RemoteControl_OnHello(uint64_t now_us) {
  s_remote.last_rx_us = now_us;
  if (s_remote.state == REMOTE_DISCONNECTED) s_remote.state = REMOTE_DISARMED;
}

UartAckResult RemoteControl_RequestArm(uint32_t boot_id, uint64_t now_us) {
  s_remote.last_rx_us = now_us;
  if (boot_id != s_remote.boot_id) return UART_ACK_BAD_TOKEN;
  if (!s_remote.config_valid) return UART_ACK_DENIED_CONFIG;
  if (s_remote.state != REMOTE_DISARMED) return UART_ACK_DENIED_STATE;
  s_remote.state = REMOTE_ARM_PENDING;
  s_remote.arm_deadline_us = now_us + (uint64_t)CAR_ARM_CONFIRM_WINDOW_MS * 1000ULL;
  return UART_ACK_PENDING;
}

bool RemoteControl_ConfirmArm(uint64_t now_us) {
  uint32_t mixed;
  if ((s_remote.state != REMOTE_ARM_PENDING) || (now_us > s_remote.arm_deadline_us)) return false;
  mixed = s_remote.boot_id ^ (uint32_t)now_us ^ (uint32_t)(now_us >> 32U) ^ (++s_arm_generation * 0x9E3779B9UL);
  mixed ^= mixed << 13U;
  mixed ^= mixed >> 17U;
  mixed ^= mixed << 5U;
  s_remote.arm_token = mixed != 0U ? mixed : 1U;
  s_remote.state = REMOTE_ARMED;
  s_remote.last_command_us = now_us;
  s_has_command_sequence = false;
  return true;
}

void RemoteControl_Disarm(uint64_t now_us) {
  s_remote.state = REMOTE_DISARMED;
  s_remote.arm_token = 0U;
  s_remote.last_rx_us = now_us;
  s_remote.last_command_us = 0U;
  s_remote.command_saturated = false;
  s_has_command_sequence = false;
}

UartAckResult RemoteControl_AcceptCommand(const RemoteVelocityCommand *command,
                                         const ChassisConfig *chassis,
                                         WheelSpeed *wheel_target) {
  float linear, angular, largest, scale = 1.0F;
  if ((command == 0) || (chassis == 0) || (wheel_target == 0)) return UART_ACK_BAD_PAYLOAD;
  s_remote.last_rx_us = command->received_us;
  if (s_remote.state != REMOTE_ARMED) return UART_ACK_DENIED_STATE;
  if (command->arm_token != s_remote.arm_token) return UART_ACK_BAD_TOKEN;
  if (!isfinite(command->linear_x_mps) || !isfinite(command->angular_z_radps))
    return UART_ACK_BAD_PAYLOAD;
  if (s_has_command_sequence && ((int16_t)(command->sequence - s_remote.last_command_sequence) <= 0))
    return UART_ACK_BUSY;
  linear = command->linear_x_mps;
  angular = command->angular_z_radps;
  s_remote.command_saturated = false;
  /* Scale v and w together so finite out-of-range commands retain curvature. */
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
  wheel_target->left_mps = linear - angular * chassis->wheel_base_m * 0.5F;
  wheel_target->right_mps = linear + angular * chassis->wheel_base_m * 0.5F;
  largest = absolute(wheel_target->left_mps);
  if (absolute(wheel_target->right_mps) > largest) largest = absolute(wheel_target->right_mps);
  if (largest > CAR_MAX_LINEAR_MPS) {
    scale = CAR_MAX_LINEAR_MPS / largest;
    wheel_target->left_mps *= scale;
    wheel_target->right_mps *= scale;
    s_remote.command_saturated = true;
  }
  s_remote.last_command_us = command->received_us;
  s_remote.last_command_sequence = command->sequence;
  s_has_command_sequence = true;
  return UART_ACK_OK;
}

bool RemoteControl_Service(uint64_t now_us) {
  if ((s_remote.state == REMOTE_ARM_PENDING) && (now_us > s_remote.arm_deadline_us)) {
    RemoteControl_Disarm(now_us);
  }
  if ((s_remote.state == REMOTE_ARMED) &&
      ((now_us - s_remote.last_command_us) > (uint64_t)CAR_COMMAND_TIMEOUT_MS * 1000ULL)) {
    s_remote.arm_token = 0U;
    s_remote.state = REMOTE_FAULT;
    return true;
  }
  if ((s_remote.state == REMOTE_DISARMED) &&
      ((now_us - s_remote.last_rx_us) > (uint64_t)CAR_LINK_TIMEOUT_MS * 1000ULL)) {
    s_remote.state = REMOTE_DISCONNECTED;
  }
  return false;
}

void RemoteControl_EnterFault(void) {
  s_remote.state = REMOTE_FAULT;
  s_remote.arm_token = 0U;
}

void RemoteControl_ClearFault(uint64_t now_us) {
  s_remote.state = REMOTE_DISARMED;
  s_remote.last_rx_us = now_us;
  s_remote.arm_token = 0U;
  s_has_command_sequence = false;
}

void RemoteControl_SetConfigValid(bool valid) { s_remote.config_valid = valid; }
RemoteControlSnapshot RemoteControl_GetSnapshot(void) { return s_remote; }
