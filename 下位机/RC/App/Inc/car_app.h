#ifndef CAR_APP_H
#define CAR_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"
#include "fault_manager.h"
#include "motion_controller.h"
#include "remote_control.h"

typedef void (*CarFaultReporter)(FaultCode code, uint32_t detail);

typedef struct {
  RemoteControlSnapshot remote;
  WheelSpeed target_speed;
  WheelSpeed measured_speed;
  OdometryState odometry;
  ImuState imu;
  ImuDebugState imu_debug;
  FaultRecord fault;
  uint32_t uptime_ms;
} CarAppSnapshot;

void CarApp_Init(CarFaultReporter reporter, uint32_t boot_id, uint64_t now_us);
void CarApp_HandleKey(const KeyEvent *event, uint64_t now_us);
void CarApp_OnHello(uint64_t now_us);
UartAckResult CarApp_RequestArm(uint32_t boot_id, uint64_t now_us);
void CarApp_Disarm(uint64_t now_us);
UartAckResult CarApp_AcceptCommand(const RemoteVelocityCommand *command);
UartAckResult CarApp_AcceptMotion(const MotionActionCommand *command);
UartAckResult CarApp_ResetOdometry(uint64_t now_us);
/* 周期处理速度命令保持超时；超时只停车，不进入锁存故障。 */
void CarApp_Service(uint64_t now_us);
/* 通信持续异常时清除当前运动，但保留会话供链路恢复。 */
void CarApp_StopMotion(void);
void CarApp_EnterFault(FaultCode code, uint32_t timestamp_ms, uint32_t detail);
RemoteControlState CarApp_GetState(void);
void CarApp_GetSnapshot(CarAppSnapshot *snapshot, uint64_t now_us);

#endif
