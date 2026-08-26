#ifndef CAR_TYPES_H
#define CAR_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
  REMOTE_DISCONNECTED = 0,
  REMOTE_DISARMED,
  REMOTE_ARM_PENDING,
  REMOTE_ARMED,
  REMOTE_FAULT
} RemoteControlState;

typedef struct { float left_mps; float right_mps; } WheelSpeed;
typedef struct { int16_t left; int16_t right; } WheelPwm;

typedef struct {
  float wheel_diameter_m;
  float wheel_base_m;
  uint32_t encoder_ppr;
  float gear_ratio;
  int8_t left_direction;
  int8_t right_direction;
} ChassisConfig;

typedef struct {
  uint32_t arm_token;
  float linear_x_mps;
  float angular_z_radps;
  uint64_t received_us;
  uint16_t sequence;
} RemoteVelocityCommand;

enum {
  ODOM_STATUS_VALID = 1UL << 0,
  ODOM_STATUS_IMU_FUSED = 1UL << 1,
  ODOM_STATUS_DEGRADED_IMU = 1UL << 2,
  ODOM_STATUS_COMMAND_SATURATED = 1UL << 3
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
  IMU_STATUS_VALID = 1UL << 0,
  IMU_STATUS_CALIBRATING = 1UL << 1,
  IMU_STATUS_CALIBRATED = 1UL << 2,
  IMU_STATUS_NOT_FOR_NAVIGATION = 1UL << 3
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
