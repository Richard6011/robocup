/* 整车公共数据类型：状态、底盘参数、远程速度和传感器快照。 */
#ifndef CAR_TYPES_H
#define CAR_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
  REMOTE_DISABLED = 0, /* 保留的禁用状态；有效配置正常上电直接进入 ARMED。 */
  REMOTE_READY,        /* 配置无效或主动停车后的待命状态。 */
  REMOTE_ARMED,        /* 接受 CMD_VEL 并允许进入速度控制环。 */
  REMOTE_FAULT         /* 锁存故障，必须按规定流程人工恢复。 */
} RemoteControlState;

typedef struct { float left_mps; float right_mps; } WheelSpeed;
typedef struct { int16_t left; int16_t right; } WheelPwm;

typedef struct {
  float wheel_diameter_m;
  float wheel_base_m;
  /* TIM编码器模式使用x4计数；这里填写电机轴每圈的有效x4计数。 */
  uint32_t encoder_ppr;
  float gear_ratio;
  int8_t left_direction;
  int8_t right_direction;
} ChassisConfig;

typedef struct {
  /* 线速度和角速度均采用 ROS SI 单位。 */
  float linear_x_mps;
  float angular_z_radps;
  uint64_t received_us;
} RemoteVelocityCommand;

enum {
  ODOM_STATUS_VALID = 1UL << 0,             /* 本次里程计更新有效。 */
  ODOM_STATUS_IMU_FUSED = 1UL << 1,         /* 融合了陀螺仪角速度。 */
  ODOM_STATUS_DEGRADED_IMU = 1UL << 2,     /* IMU 不可用，退化为编码器。 */
  ODOM_STATUS_COMMAND_SATURATED = 1UL << 3 /* 命令曾被限幅。 */
};

typedef struct {
  int64_t left_ticks;
  int64_t right_ticks;
  float left_speed_mps;
  float right_speed_mps;
  float x_m;
  float y_m;
  float yaw_rad;
  float linear_mps;
  float angular_radps;
  float path_length_m;
  uint32_t status_flags;
} OdometryState;

enum {
  IMU_STATUS_VALID = 1UL << 0,              /* 最近一次采样有效。 */
  IMU_STATUS_CALIBRATING = 1UL << 1,       /* 正在静止校准。 */
  IMU_STATUS_CALIBRATED = 1UL << 2,        /* 零偏校准完成。 */
  IMU_STATUS_NOT_FOR_NAVIGATION = 1UL << 3 /* 仅调试，禁止用于导航。 */
};

typedef struct {
  float accel_mps2[3];
  float gyro_radps[3];
  float temperature_c;
  float roll_rad;
  float pitch_rad;
  float relative_yaw_rad;
  uint64_t timestamp_us;
  uint32_t status_flags;
} ImuState;

typedef struct {
  float velocity_x_mps;
  float velocity_y_mps;
  float position_x_m;
  float position_y_m;
  float relative_yaw_rad;
  uint32_t status_flags;
} ImuDebugState;

typedef enum {
  FAULT_NONE = 0,
  FAULT_IMU_INIT,
  FAULT_IMU_TIMEOUT,
  FAULT_LINE_NOT_CALIBRATED,
  FAULT_LINE_LOST,
  FAULT_LINE_ADC,
  FAULT_ENCODER_LEFT,
  FAULT_ENCODER_RIGHT,
  FAULT_MOTOR_STALL,
  FAULT_CONTROL_OVERRUN,
  FAULT_QUEUE_OVERFLOW,
  FAULT_STACK_LOW,
  FAULT_INVALID_CONFIG,
  FAULT_COMM_TIMEOUT,
  FAULT_PROTOCOL,
  FAULT_INVALID_COMMAND,
  FAULT_UART_RX_OVERFLOW
} FaultCode;

typedef enum { KEY_ID_K1 = 0, KEY_ID_K2 } KeyId;
typedef enum { KEY_EVENT_SHORT_PRESS = 0, KEY_EVENT_LONG_PRESS } KeyEventType;

typedef struct {
  KeyId key;
  KeyEventType type;
  uint32_t timestamp_ms;
} KeyEvent;

#endif
