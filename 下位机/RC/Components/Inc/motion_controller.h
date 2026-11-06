/* 离散动作控制：速度内环配合陀螺仪角度外环。
 * 90° 动作以 IMU 上电相对航向零点为基准，完成后推进全局方向档位。 */
#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include <stdint.h>

#include "car_types.h"

typedef enum {
  MOTION_ACTION_STOP = 0U,
  MOTION_ACTION_FORWARD = 1U,
  MOTION_ACTION_BACKWARD = 2U,
  MOTION_ACTION_TURN_LEFT = 3U,
  MOTION_ACTION_TURN_RIGHT = 4U,
  MOTION_ACTION_ROTATE_LEFT = 5U,
  MOTION_ACTION_ROTATE_RIGHT = 6U
} MotionAction;

typedef struct {
  uint8_t action;
  uint8_t quarter_turns;
  uint16_t speed_mmps;
  uint32_t distance_mm;
} MotionActionCommand;

typedef struct {
  uint8_t active;
  uint8_t action;
  uint8_t settling;
  uint8_t quarter_turns;
  float target_heading_rad;
  float speed_mps;
  float distance_target_m;
  float distance_start_m;
} MotionControllerState;

typedef struct {
  uint8_t active;
  uint8_t action;
  float target_heading_rad;
  float current_heading_rad;
  float heading_error_rad;
  float angular_output_radps;
} MotionControllerTelemetry;

typedef enum {
  MOTION_RESULT_DONE = 0U,
  MOTION_RESULT_INTERRUPTED = 1U,
  MOTION_RESULT_IMU_UNAVAILABLE = 2U
} MotionResultCode;

typedef struct {
  uint8_t action;
  uint8_t quarter_turns;
  uint8_t result;
  float final_heading_rad;
  float target_heading_rad;
} MotionResult;

void MotionController_Init(const ChassisConfig *chassis);
uint8_t MotionController_Start(const MotionActionCommand *command,
                               const ImuState *imu, float path_length_m);
/* Start: 0拒绝，1新动作，2同一无限动作刷新（不重置PID/航向）。 */
uint8_t MotionController_TakeResult(MotionResult *result);
void MotionController_Stop(void);
uint8_t MotionController_Update(float dt_s, const ImuState *imu,
                                float path_length_m, WheelSpeed *target);
uint8_t MotionController_IsActive(void);
MotionControllerState MotionController_GetState(void);
MotionControllerTelemetry MotionController_GetTelemetry(void);
void MotionController_SetAnglePidGains(float kp, float ki, float kd);

#endif
