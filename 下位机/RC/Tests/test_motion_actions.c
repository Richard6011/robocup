/* Host-only tests: simulated IMU, no hardware or motor output. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motion_controller.h"
#include "ros_link.h"

static ImuState s_imu;
static ChassisConfig s_chassis;
static float wrapped(float yaw);
static void init_test(void);
static void test_continuous(void);
static void test_turn(uint8_t action, uint8_t quarters);
static void test_interruption(void);
static void test_result_queue(void);
static void test_wire(void);
static void push_action(uint8_t action);
static UartProtocolFrame next_frame(void);

int main(void) {
  test_continuous();
  test_turn(MOTION_ACTION_TURN_LEFT, 1U);
  test_turn(MOTION_ACTION_TURN_RIGHT, 1U);
  test_turn(MOTION_ACTION_TURN_LEFT, 2U);
  test_turn(MOTION_ACTION_TURN_RIGHT, 2U);
  test_turn(MOTION_ACTION_TURN_LEFT, 3U);
  test_turn(MOTION_ACTION_TURN_RIGHT, 4U);
  test_turn(MOTION_ACTION_TURN_LEFT, 8U);
  test_interruption();
  test_result_queue();
  test_wire();
  puts("motion actions: continuous/refresh/STOP/heading/90-720deg/results/wire PASS");
  return 0;
}

/* ros_link host seams; firmware continues to use the real CarApp. */
RemoteControlSnapshot RemoteControl_GetSnapshot(void) {
  RemoteControlSnapshot snapshot = {0};
  return snapshot;
}
void CarApp_OnHello(uint64_t now_us) { (void)now_us; }
UartAckResult CarApp_RequestArm(uint32_t boot_id, uint64_t now_us) {
  (void)boot_id; (void)now_us; return UART_ACK_OK;
}
void CarApp_Disarm(uint64_t now_us) {
  (void)now_us; MotionController_Stop();
}
UartAckResult CarApp_AcceptMotion(const MotionActionCommand *command) {
  return MotionController_Start(command, &s_imu, 0.0F) ?
      UART_ACK_OK : UART_ACK_BUSY;
}
UartAckResult CarApp_AcceptCommand(const RemoteVelocityCommand *command) {
  (void)command; MotionController_Stop(); return UART_ACK_OK;
}
void CarApp_EnterFault(FaultCode code, uint32_t ms, uint32_t detail) {
  (void)code; (void)ms; (void)detail; MotionController_Stop();
}

static float wrapped(float yaw) {
  while (yaw > 3.14159265359F) yaw -= 6.28318530718F;
  while (yaw < -3.14159265359F) yaw += 6.28318530718F;
  return yaw;
}

static void init_test(void) {
  memset(&s_imu, 0, sizeof(s_imu));
  memset(&s_chassis, 0, sizeof(s_chassis));
  s_imu.status_flags = IMU_STATUS_VALID | IMU_STATUS_CALIBRATED;
  s_chassis.wheel_base_m = 0.11F;
  MotionController_Init(&s_chassis);
  RosLink_Init(123U);
}

static void test_continuous(void) {
  MotionActionCommand command = {MOTION_ACTION_ROTATE_LEFT, 0U, 0U, 0U};
  MotionResult result;
  WheelSpeed target;
  unsigned direction, i;
  for (direction = 0U; direction < 2U; ++direction) {
    float sign = direction == 0U ? 1.0F : -1.0F;
    init_test();
    command.action = direction == 0U ? MOTION_ACTION_ROTATE_LEFT : MOTION_ACTION_ROTATE_RIGHT;
    assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
    for (i = 0U; i < 1000U; ++i) {
      if (i < 400U && (i % 5U) == 0U) {
        MotionControllerState before = MotionController_GetState();
        assert(MotionController_Start(&command, &s_imu, 0.0F) == 2U);
        assert(MotionController_GetState().target_heading_rad == before.target_heading_rad);
      }
      assert(MotionController_Update(0.01F, &s_imu, 0.0F, &target) == 1U);
      assert(target.left_mps * sign < 0.0F && target.right_mps * sign > 0.0F);
      assert(fabsf(target.left_mps + target.right_mps) < 0.00001F);
      s_imu.relative_yaw_rad = wrapped(s_imu.relative_yaw_rad +
          (target.right_mps - target.left_mps) / 0.11F * 0.01F);
    }
    assert(MotionController_IsActive() == 1U); /* No packets for last six seconds. */
    assert(MotionController_TakeResult(&result) == 0U);
    MotionController_Stop();
    assert(MotionController_Update(0.01F, &s_imu, 0.0F, &target) == 1U);
    assert(target.left_mps == 0.0F && target.right_mps == 0.0F);
  }
  command.action = MOTION_ACTION_FORWARD;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  {
    float heading = MotionController_GetState().target_heading_rad;
    s_imu.relative_yaw_rad += 0.1F;
    assert(MotionController_Start(&command, &s_imu, 0.0F) == 2U);
    assert(MotionController_GetState().target_heading_rad == heading);
  }
}

static void test_turn(uint8_t action, uint8_t quarters) {
  MotionActionCommand command = {0};
  MotionResult result;
  WheelSpeed target;
  unsigned i;
  float start = 3.0F;
  float sign = action == MOTION_ACTION_TURN_LEFT ? 1.0F : -1.0F;
  init_test();
  s_imu.relative_yaw_rad = start;
  command.action = action;
  command.quarter_turns = quarters;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  assert(MotionController_Update(0.01F, &s_imu, 0.0F, &target) == 1U);
  assert(target.right_mps * sign > 0.0F);
  for (i = 1U; i <= 100U * quarters; ++i) {
    s_imu.relative_yaw_rad = wrapped(start + sign * (float)i * 1.57079632679F / 100.0F);
    s_imu.gyro_radps[2] = sign;
    assert(MotionController_Update(0.01F, &s_imu, 0.0F, &target) == 1U);
    assert(MotionController_IsActive() == 1U);
  }
  s_imu.gyro_radps[2] = 0.0F;
  for (i = 0U; i < 9U; ++i) {
    MotionController_Update(0.01F, &s_imu, 0.0F, &target);
    assert(MotionController_IsActive() == 1U);
  }
  MotionController_Update(0.01F, &s_imu, 0.0F, &target);
  assert(MotionController_IsActive() == 0U);
  assert(target.left_mps == 0.0F && target.right_mps == 0.0F);
  assert(MotionController_TakeResult(&result) == 1U);
  assert(result.result == MOTION_RESULT_DONE && result.action == action);
  assert(result.quarter_turns == quarters);
  assert(fabsf(wrapped(result.final_heading_rad - result.target_heading_rad)) < 0.001F);
  assert(MotionController_TakeResult(&result) == 0U);
}

static void test_interruption(void) {
  MotionActionCommand command = {MOTION_ACTION_TURN_RIGHT, 1U, 0U, 0U};
  MotionResult result;
  WheelSpeed target;
  init_test();
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  s_imu.relative_yaw_rad = -0.3F;
  command.action = MOTION_ACTION_FORWARD;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  assert(MotionController_GetState().target_heading_rad == -0.3F);
  assert(MotionController_TakeResult(&result) == 1U);
  assert(result.result == MOTION_RESULT_INTERRUPTED);
  assert(result.final_heading_rad == -0.3F);
  command.action = MOTION_ACTION_TURN_LEFT;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  s_imu.status_flags = 0U;
  assert(MotionController_Update(0.01F, &s_imu, 0.0F, &target) == 0U);
  assert(MotionController_TakeResult(&result) == 1U);
  assert(result.result == MOTION_RESULT_IMU_UNAVAILABLE);
  assert(MotionController_IsActive() == 0U);
  init_test();
  command.action = MOTION_ACTION_BACKWARD;
  command.distance_mm = 1000U;
  assert(MotionController_Start(&command, &s_imu, 2.0F) == 1U);
  MotionController_Update(0.01F, &s_imu, 3.0F, &target);
  assert(MotionController_TakeResult(&result) == 1U && result.result == MOTION_RESULT_DONE);
}

static void test_result_queue(void) {
  MotionActionCommand command = {MOTION_ACTION_TURN_LEFT, 1U, 0U, 0U};
  MotionResult result;
  unsigned i;
  init_test();
  for (i = 0U; i < 8U; ++i)
    assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 0U);
  MotionController_Stop();
  for (i = 0U; i < 8U; ++i) {
    assert(MotionController_TakeResult(&result) == 1U);
    assert(result.result == MOTION_RESULT_INTERRUPTED);
  }
  assert(MotionController_TakeResult(&result) == 0U);
}

static void push_action(uint8_t action) {
  UartProtocolFrame frame = {0};
  uint8_t encoded[32];
  size_t length, i;
  frame.message_type = UART_MSG_MOTION_ACTION;
  frame.payload_length = 8U;
  frame.payload[0] = action;
  frame.payload[1] = 1U;
  length = UartProtocol_Encode(&frame, encoded, sizeof(encoded));
  for (i = 0U; i < length; ++i) RosLink_ProcessByte(encoded[i], 1000U);
}

static UartProtocolFrame next_frame(void) {
  UartProtocolDecoder decoder;
  UartProtocolFrame frame = {0};
  uint8_t encoded[133];
  size_t length, i;
  UartDecodeResult result = UART_DECODE_NONE;
  assert(RosLink_BuildPending(1000U, encoded, sizeof(encoded), &length));
  UartProtocolDecoder_Init(&decoder);
  for (i = 0U; i < length; ++i)
    result = UartProtocolDecoder_Push(&decoder, encoded[i], &frame);
  assert(result == UART_DECODE_FRAME);
  return frame;
}

static void test_wire(void) {
  UartProtocolFrame frame;
  WheelSpeed target;
  uint8_t encoded[133];
  size_t length;
  unsigned i;
  init_test();
  push_action(MOTION_ACTION_TURN_LEFT);
  frame = next_frame();
  assert(frame.message_type == UART_MSG_ACK && frame.payload[1] == UART_ACK_OK);
  s_imu.relative_yaw_rad = 1.57079632679F;
  for (i = 0U; i < 10U; ++i) MotionController_Update(0.01F, &s_imu, 0.0F, &target);
  frame = next_frame();
  assert(frame.message_type == UART_MSG_MOTION_RESULT && frame.payload_length == 11U);
  assert(frame.payload[0] == MOTION_ACTION_TURN_LEFT && frame.payload[1] == 1U);
  assert(frame.payload[2] == MOTION_RESULT_DONE);
  assert(UartProtocol_ReadFloat(&frame.payload[3]) == s_imu.relative_yaw_rad);
  assert(!RosLink_BuildPending(1000U, encoded, sizeof(encoded), &length));
  push_action(MOTION_ACTION_TURN_RIGHT);
  (void)next_frame();
  push_action(MOTION_ACTION_STOP);
  frame = next_frame();
  assert(frame.message_type == UART_MSG_ACK);
  frame = next_frame();
  assert(frame.message_type == UART_MSG_MOTION_RESULT);
  assert(frame.payload[2] == MOTION_RESULT_INTERRUPTED);
}
