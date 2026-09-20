/* 离散动作控制：速度内环配合陀螺仪角度外环。 */
#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include <stdint.h>

#include "car_types.h"

typedef enum {
  MOTION_ACTION_STOP = 0U,
  MOTION_ACTION_FORWARD = 1U,
  MOTION_ACTION_BACKWARD = 2U,
  MOTION_ACTION_TURN_LEFT = 3U,
  MOTION_ACTION_TURN_RIGHT = 4U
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

void MotionController_Init(const ChassisConfig *chassis);
uint8_t MotionController_Start(const MotionActionCommand *command,
                               const ImuState *imu, float path_length_m);
void MotionController_Stop(void);
uint8_t MotionController_Update(float dt_s, const ImuState *imu,
                                float path_length_m, WheelSpeed *target);
uint8_t MotionController_IsActive(void);
MotionControllerState MotionController_GetState(void);
MotionControllerTelemetry MotionController_GetTelemetry(void);
void MotionController_SetAnglePidGains(float kp, float ki, float kd);

#endif
