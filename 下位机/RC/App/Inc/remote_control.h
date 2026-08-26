#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"
#include "uart_protocol.h"

typedef struct {
  RemoteControlState state;
  uint32_t boot_id;
  uint32_t arm_token;
  uint64_t last_rx_us;
  uint64_t last_command_us;
  uint64_t arm_deadline_us;
  uint16_t last_command_sequence;
  bool command_saturated;
  bool config_valid;
} RemoteControlSnapshot;

void RemoteControl_Init(uint32_t boot_id, bool config_valid, uint64_t now_us);
void RemoteControl_OnHello(uint64_t now_us);
UartAckResult RemoteControl_RequestArm(uint32_t boot_id, uint64_t now_us);
bool RemoteControl_ConfirmArm(uint64_t now_us);
void RemoteControl_Disarm(uint64_t now_us);
UartAckResult RemoteControl_AcceptCommand(const RemoteVelocityCommand *command,
                                         const ChassisConfig *chassis,
                                         WheelSpeed *wheel_target);
bool RemoteControl_Service(uint64_t now_us);
void RemoteControl_EnterFault(void);
void RemoteControl_ClearFault(uint64_t now_us);
void RemoteControl_SetConfigValid(bool valid);
RemoteControlSnapshot RemoteControl_GetSnapshot(void);

#endif
