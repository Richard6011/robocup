/* 远程安全状态机的公开接口。 */
#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"
#include "uart_protocol.h"

typedef struct {
  RemoteControlState state;       /* 当前安全状态。 */
  uint32_t boot_id;               /* 本次 MCU 启动标识，仅用于 ARM_REQUEST。 */
  uint64_t last_rx_us;            /* 最近一次有效协议活动时间，单位 us。 */
  uint64_t last_command_us;       /* 最近一次有效 CMD_VEL 时间，单位 us。 */
  bool command_saturated;         /* 最近命令是否因限幅被缩放。 */
  bool config_valid;              /* 电机、编码器和底盘参数是否允许 ARM。 */
} RemoteControlSnapshot;

/* 初始化为 DISABLED，初始化过程不会使能电机。 */
void RemoteControl_Init(uint32_t boot_id, bool config_valid, uint64_t now_us);
/* 记录 HELLO 活动；不会绕过 K2 直接进入 READY。 */
void RemoteControl_OnHello(uint64_t now_us);
/* K2 短按入口：DISABLED -> READY。 */
void RemoteControl_Enable(uint64_t now_us);
/* 主动撤销物理使能并清除当前速度上下文。 */
void RemoteControl_Disable(uint64_t now_us);
/* 只有 READY、配置有效且 boot_id 匹配时才允许进入 ARMED。 */
UartAckResult RemoteControl_RequestArm(uint32_t boot_id, uint64_t now_us);
/* 停车并从 ARMED 回到 READY；FAULT 不被普通 DISARM 清除。 */
void RemoteControl_Disarm(uint64_t now_us);
/* 校验速度命令、执行限幅和差速解算。 */
UartAckResult RemoteControl_AcceptCommand(const RemoteVelocityCommand *command,
                                         const ChassisConfig *chassis,
                                         WheelSpeed *wheel_target);
/* 周期检查 ARMED 状态的命令看门狗；返回 true 表示刚刚触发故障。 */
bool RemoteControl_Service(uint64_t now_us);
/* 锁存远程故障状态，不负责替代电机层急停。 */
void RemoteControl_EnterFault(void);
/* K2 长按后的恢复入口，恢复后必须重新物理使能和 ARM。 */
void RemoteControl_ClearFault(uint64_t now_us);
/* 更新配置有效标志；典型调用点是 ARM 前的最后一次检查。 */
void RemoteControl_SetConfigValid(bool valid);
/* 返回状态快照，调用者可安全复制后用于 OLED 或遥测。 */
RemoteControlSnapshot RemoteControl_GetSnapshot(void);

#endif
