/* Host-only tests: simulated IMU, no hardware or motor output. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motion_controller.h"
#include "ros_link.h"
#include "speaker.h"

static ImuState s_imu;
static ChassisConfig s_chassis;
static Audioname_t s_spoken_audio;
static unsigned s_speaker_calls;
static bool s_speaker_success;
static float wrapped(float yaw);
static void init_test(void);
static void test_continuous(void);
static void test_turn(uint8_t action, uint8_t quarters);
static void test_turns_keep_boot_heading_grid(void);
static void test_finite_forward_uses_commanded_heading(void);
static void test_interruption(void);
static void test_result_queue(void);
static void test_wire(void);
static void test_speech_wire(void);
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
  test_turns_keep_boot_heading_grid();
  test_finite_forward_uses_commanded_heading();
  test_interruption();
  test_result_queue();
  test_wire();
  test_speech_wire();
  puts("motion actions: continuous/refresh/STOP/heading/90-720deg/results/wire PASS");
  puts("speech wire: IDs 1-32/bounds/HELLO/payload/UART failure PASS");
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
uint8_t RfidTask_GetLastCard(uint8_t *card_number) {
  if (card_number != 0) *card_number = 0U;
  return 0U;
}
bool Speaker_Speak(Audioname_t audioname) {
  s_spoken_audio = audioname;
  ++s_speaker_calls;
  return s_speaker_success;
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
  s_spoken_audio = (Audioname_t)0;
  s_speaker_calls = 0U;
  s_speaker_success = true;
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
  float sign = action == MOTION_ACTION_TURN_LEFT ? 1.0F : -1.0F;
  float start = sign * 0.12F;
  float commanded_turn = sign * (float)quarters * 1.57079632679F;
  float travel = commanded_turn - start;
  float expected_target = wrapped(commanded_turn);
  init_test();
  s_imu.relative_yaw_rad = start;
  command.action = action;
  command.quarter_turns = quarters;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  assert(fabsf(wrapped(MotionController_GetState().target_heading_rad -
                       expected_target)) < 0.00001F);
  assert(MotionController_Update(0.01F, &s_imu, 0.0F, &target) == 1U);
  assert(target.right_mps * sign > 0.0F);
  for (i = 1U; i <= 100U * quarters; ++i) {
    s_imu.relative_yaw_rad = wrapped(
        start + travel * (float)i / (100.0F * (float)quarters));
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

static void test_turns_keep_boot_heading_grid(void) {
  MotionActionCommand command = {MOTION_ACTION_TURN_RIGHT, 1U, 0U, 0U};
  WheelSpeed target;
  unsigned i;
  init_test();

  /* 视觉结束时偏左约 7°，第一次右转目标仍必须是上电方向 - 90°。 */
  s_imu.relative_yaw_rad = 0.12F;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  assert(fabsf(MotionController_GetState().target_heading_rad +
               1.57079632679F) < 0.00001F);
  s_imu.relative_yaw_rad = -1.57079632679F;
  s_imu.gyro_radps[2] = 0.0F;
  for (i = 0U; i < 10U; ++i)
    assert(MotionController_Update(0.01F, &s_imu, 0.0F, &target) == 1U);
  assert(MotionController_IsActive() == 0U);

  /* 下一段视觉又偏了约 7°，第二次右转目标固定为上电方向 - 180°。 */
  s_imu.relative_yaw_rad = -1.45F;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  assert(fabsf(MotionController_GetState().target_heading_rad +
               3.14159265359F) < 0.00001F);
  MotionController_Stop();
}

static void test_finite_forward_uses_commanded_heading(void) {
  MotionActionCommand command = {MOTION_ACTION_FORWARD, 0U, 50U, 200U};
  WheelSpeed target;
  unsigned i;
  init_test();

  /* 上电后第一次有限前进锁 0°，不锁动作开始时偏移的 +7°。 */
  s_imu.relative_yaw_rad = 0.12F;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  assert(fabsf(MotionController_GetState().target_heading_rad) < 0.00001F);
  MotionController_Stop();

  /* 完成一次右转，把规划方向档位推进到 -90°。 */
  command.action = MOTION_ACTION_TURN_RIGHT;
  command.quarter_turns = 1U;
  command.speed_mmps = 0U;
  command.distance_mm = 0U;
  s_imu.relative_yaw_rad = 0.08F;
  assert(MotionController_Start(&command, &s_imu, 0.0F) == 1U);
  s_imu.relative_yaw_rad = -1.57079632679F;
  s_imu.gyro_radps[2] = 0.0F;
  for (i = 0U; i < 10U; ++i)
    assert(MotionController_Update(0.01F, &s_imu, 0.0F, &target) == 1U);
  assert(MotionController_IsActive() == 0U);

  /* 视觉结束时即使偏到 -82°，最后 20 cm 仍锁规划方向 -90°。 */
  command.action = MOTION_ACTION_FORWARD;
  command.quarter_turns = 0U;
  command.speed_mmps = 50U;
  command.distance_mm = 200U;
  s_imu.relative_yaw_rad = -1.43116998664F;
  assert(MotionController_Start(&command, &s_imu, 1.0F) == 1U);
  assert(fabsf(MotionController_GetState().target_heading_rad +
               1.57079632679F) < 0.00001F);
  assert(MotionController_Update(0.01F, &s_imu, 1.0F, &target) == 1U);
  assert(target.left_mps > target.right_mps); /* 向右纠偏回 -90°。 */
  MotionController_Stop();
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
  /* 前一次右转被打断，方向档位仍是上电 0°，所以左转目标是 +90°。 */
  assert(fabsf(MotionController_GetState().target_heading_rad -
               1.57079632679F) < 0.00001F);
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

static void push_speech_frame(uint8_t type, uint8_t payload_length, uint8_t value) {
  UartProtocolFrame frame = {0};
  uint8_t encoded[32];
  size_t length, i;
  frame.message_type = type;
  frame.payload_length = payload_length;
  frame.payload[0] = value;
  length = UartProtocol_Encode(&frame, encoded, sizeof(encoded));
  assert(length != 0U);
  for (i = 0U; i < length; ++i) RosLink_ProcessByte(encoded[i], 1000U);
}

static void check_speech_ack(UartAckResult result) {
  UartProtocolFrame frame = next_frame();
  assert(frame.message_type == UART_MSG_ACK && frame.payload_length == 2U);
  assert(frame.payload[0] == UART_MSG_SPEAK_AUDIO && frame.payload[1] == result);
}

static void test_speech_wire(void) {
  const uint8_t invalid_ids[] = {0U, 33U, 255U};
  UartProtocolFrame frame;
  unsigned id, i;
  init_test();
  push_speech_frame(UART_MSG_SPEAK_AUDIO, 1U, 13U);
  check_speech_ack(UART_ACK_VERSION_MISMATCH);
  assert(s_speaker_calls == 0U);

  push_speech_frame(UART_MSG_HELLO_REQ, 1U, UART_PROTOCOL_VERSION);
  frame = next_frame();
  assert(frame.message_type == UART_MSG_HELLO_INFO);
  for (id = 1U; id <= 32U; ++id) {
    push_speech_frame(UART_MSG_SPEAK_AUDIO, 1U, (uint8_t)id);
    check_speech_ack(UART_ACK_OK);
    assert((unsigned)s_spoken_audio == id && s_speaker_calls == id);
  }
  for (i = 0U; i < sizeof(invalid_ids) / sizeof(invalid_ids[0]); ++i) {
    push_speech_frame(UART_MSG_SPEAK_AUDIO, 1U, invalid_ids[i]);
    check_speech_ack(UART_ACK_BAD_PAYLOAD);
  }
  push_speech_frame(UART_MSG_SPEAK_AUDIO, 0U, 13U);
  check_speech_ack(UART_ACK_BAD_PAYLOAD);
  push_speech_frame(UART_MSG_SPEAK_AUDIO, 2U, 23U);
  check_speech_ack(UART_ACK_BAD_PAYLOAD);
  assert(s_speaker_calls == 32U);

  s_speaker_success = false;
  push_speech_frame(UART_MSG_SPEAK_AUDIO, 1U, 32U);
  check_speech_ack(UART_ACK_BUSY);
  assert(s_spoken_audio == ITEM_10 && s_speaker_calls == 33U);
}
