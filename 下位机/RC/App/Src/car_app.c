/* 整车应用入口：串联按键、故障、远程命令和电机安全停止。 */
#include "car_app.h"

#include <string.h>

#include "car_config.h"
#include "encoder.h"
#include "imu_estimator.h"
#include "motor.h"
#include "motor_control.h"
#include "odometry_estimator.h"

typedef struct {
  uint64_t boot_us;
  uint64_t last_velocity_command_us;
  CarFaultReporter report_fault;
  uint8_t velocity_command_active;
} CarAppContext;

static CarAppContext s_app;

static uint8_t chassis_config_valid(void);

void CarApp_Init(CarFaultReporter reporter, uint32_t boot_id, uint64_t now_us) {
  memset(&s_app, 0, sizeof(s_app));
  s_app.boot_us = now_us;
  s_app.report_fault = reporter;
  FaultManager_Init();
  MotorControl_Stop();
  MotionController_Init(&g_chassis_config);
  RemoteControl_Init(boot_id, chassis_config_valid(), now_us);
  OdometryEstimator_Init(&g_chassis_config, CAR_ODOM_GYRO_WEIGHT);
  ImuEstimator_Init(now_us);
}

void CarApp_HandleKey(const KeyEvent *event, uint64_t now_us) {
  RemoteControlState state;
  if ((event == 0) || (event->key != KEY_ID_K2)) return;
  state = CarApp_GetState();
  /* K2 不再负责上电解锁；运行中短按仍保留为立即停车入口。 */
  if ((event->type == KEY_EVENT_SHORT_PRESS) && (state == REMOTE_ARMED)) {
    CarApp_StopMotion();
    RemoteControl_Disarm(now_us);
  } else if ((event->type == KEY_EVENT_LONG_PRESS) && (state == REMOTE_FAULT)) {
    FaultManager_Clear();
    MotorControl_Stop();
    RemoteControl_ClearFault(now_us);
  }
}

void CarApp_OnHello(uint64_t now_us) { RemoteControl_OnHello(now_us); }

UartAckResult CarApp_RequestArm(uint32_t boot_id, uint64_t now_us) {
  RemoteControl_SetConfigValid(chassis_config_valid());
  if (FaultManager_IsActive()) return UART_ACK_DENIED_STATE;
  return RemoteControl_RequestArm(boot_id, now_us);
}

void CarApp_Disarm(uint64_t now_us) {
  CarApp_StopMotion();
  RemoteControl_Disarm(now_us);
}

UartAckResult CarApp_AcceptCommand(const RemoteVelocityCommand *command) {
  WheelSpeed target = {0.0F, 0.0F};
  UartAckResult result = RemoteControl_AcceptCommand(command, &g_chassis_config, &target);
  if (result == UART_ACK_OK) {
    s_app.last_velocity_command_us = command->received_us;
    s_app.velocity_command_active = 1U;
    MotionController_Stop();
    MotorControl_SetTarget(target);
  }
  return result;
}

UartAckResult CarApp_AcceptMotion(const MotionActionCommand *command) {
  ImuState imu;
  uint8_t accepted;

  if (command == 0) return UART_ACK_BAD_PAYLOAD;
  if (command->action == MOTION_ACTION_STOP) {
    CarApp_StopMotion();
    return UART_ACK_OK;
  }
  if (command->action > MOTION_ACTION_ROTATE_RIGHT)
    return UART_ACK_BAD_PAYLOAD;
  if ((CarApp_GetState() != REMOTE_ARMED) || FaultManager_IsActive())
    return UART_ACK_DENIED_STATE;
  imu = ImuEstimator_GetState();
  accepted = MotionController_Start(command, &imu,
                                   OdometryEstimator_Get().path_length_m);
  if (accepted == 0U) return UART_ACK_BUSY;
  s_app.velocity_command_active = 0U;
  if (accepted == 1U) MotorControl_Stop();
  return UART_ACK_OK;
}

UartAckResult CarApp_ResetOdometry(uint64_t now_us) {
  RemoteControlSnapshot remote = RemoteControl_GetSnapshot();
  (void)now_us;
  if ((remote.state != REMOTE_DISABLED) && (remote.state != REMOTE_READY))
    return UART_ACK_DENIED_STATE;
  Encoder_ResetDistance();
  OdometryEstimator_Reset();
  ImuEstimator_ResetIntegration();
  return UART_ACK_OK;
}

void CarApp_Service(uint64_t now_us) {
  if ((s_app.velocity_command_active != 0U) &&
      ((now_us - s_app.last_velocity_command_us) >=
       ((uint64_t)CAR_COMMAND_HOLD_TIMEOUT_MS * 1000ULL))) {
    /* 允许短暂丢失若干速度帧；持续断流后只清零运动，不锁存FAULT。
     * 下一条合法CMD_VEL到达后可直接恢复。 */
    CarApp_StopMotion();
  }
}

void CarApp_StopMotion(void) {
  s_app.velocity_command_active = 0U;
  MotionController_Stop();
  MotorControl_Stop();
}

void CarApp_EnterFault(FaultCode code, uint32_t timestamp_ms, uint32_t detail) {
  CarApp_StopMotion();
  RemoteControl_EnterFault();
  (void)FaultManager_Latch(code, timestamp_ms, detail);
}

RemoteControlState CarApp_GetState(void) {
  return RemoteControl_GetSnapshot().state;
}

void CarApp_GetSnapshot(CarAppSnapshot *snapshot, uint64_t now_us) {
  if (snapshot == 0) return;
  memset(snapshot, 0, sizeof(*snapshot));
  snapshot->remote = RemoteControl_GetSnapshot();
  snapshot->target_speed = MotorControl_GetTarget();
  snapshot->measured_speed = MotorControl_GetMeasured();
  snapshot->odometry = OdometryEstimator_Get();
  snapshot->imu = ImuEstimator_GetState();
  snapshot->imu_debug = ImuEstimator_GetDebug();
  snapshot->fault = FaultManager_Get();
  snapshot->uptime_ms = (uint32_t)((now_us - s_app.boot_us) / 1000ULL);
}

static uint8_t chassis_config_valid(void) {
  /* 参数未补齐时仍允许通信和显示，但禁止 ARM。 */
  return (CAR_HW_MOTOR_BOUND != 0) && (CAR_HW_ENCODER_BOUND != 0) &&
         Motor_IsBound() && Encoder_IsBound() &&
         (g_chassis_config.encoder_ppr > 0U) &&
         (g_chassis_config.gear_ratio > 0.0F) &&
         (g_chassis_config.wheel_diameter_m > 0.0F) &&
         (g_chassis_config.wheel_base_m > 0.0F) &&
         ((g_chassis_config.left_direction == 1) ||
          (g_chassis_config.left_direction == -1)) &&
         ((g_chassis_config.right_direction == 1) ||
          (g_chassis_config.right_direction == -1));
}
