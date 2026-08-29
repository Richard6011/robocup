#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "at8236.h"
#include "encoder.h"
#include "imu_estimator.h"
#include "key_debounce.h"
#include "line_sensor.h"
#include "odometry_estimator.h"
#include "pid.h"
#include "remote_control.h"
#include "uart_protocol.h"

static uint16_t s_bridge_inputs[2][2];
static bool s_bridge_enabled;
static unsigned s_bridge_begin_count;
static unsigned s_bridge_end_count;
static int32_t s_encoder_left;
static int32_t s_encoder_right;

static bool encoder_read_counts(int32_t *left, int32_t *right) {
  *left = s_encoder_left;
  *right = s_encoder_right;
  return true;
}

static bool bridge_set_inputs(At8236Channel channel, uint16_t in1, uint16_t in2) {
  s_bridge_inputs[channel][0] = in1;
  s_bridge_inputs[channel][1] = in2;
  return true;
}

static void bridge_set_enabled(bool enabled) {
  s_bridge_enabled = enabled;
}

static void bridge_begin_update(void) { ++s_bridge_begin_count; }
static void bridge_end_update(void) { ++s_bridge_end_count; }

static void test_at8236(void) {
  const At8236Io io = {
      .set_inputs = bridge_set_inputs,
      .set_enabled = bridge_set_enabled,
      .begin_update = bridge_begin_update,
      .end_update = bridge_end_update,
  };
  const MotorBackend *backend;
  WheelPwm output = {500, -700};

  memset(s_bridge_inputs, 0, sizeof(s_bridge_inputs));
  s_bridge_begin_count = 0U;
  s_bridge_end_count = 0U;
  assert(!AT8236_Init(NULL, AT8236_STOP_COAST));
  assert(!AT8236_IsReady());
  assert(AT8236_GetMotorBackend() == NULL);
  assert(AT8236_Init(&io, AT8236_STOP_COAST));
  assert(AT8236_IsReady());
  backend = AT8236_GetMotorBackend();
  assert(backend != NULL);
  assert(backend->apply(output));
  assert(s_bridge_enabled);
  assert(s_bridge_inputs[0][0] == 500U && s_bridge_inputs[0][1] == 0U);
  assert(s_bridge_inputs[1][0] == 0U && s_bridge_inputs[1][1] == 700U);
  assert(s_bridge_begin_count == s_bridge_end_count);
  Motor_Init(backend);
  Motor_EmergencyStop();
  assert(!Motor_SetOutput(output));
  assert(Motor_IsEmergencyStopped());
  Motor_ClearEmergencyStop();
  assert(Motor_SetOutput(output));
  assert(backend->apply((WheelPwm){0, 0}));
  assert(!s_bridge_enabled);
  backend->stop();
  assert(!s_bridge_enabled);
}

static void test_pid(void) {
  PidController pid;

  PID_Init(&pid, 2.0F, 1.0F, 0.0F, 0.5F, 10.0F);
  assert(PID_Update(&pid, 1.0F, 0.0F, 0.1F) > 2.0F);
  assert(PID_Update(&pid, 100.0F, 0.0F, 0.1F) == 10.0F);
  PID_Reset(&pid);
  assert(pid.integral == 0.0F);
}

static void test_key_debounce(void) {
  KeyDebouncer key;
  KeyEvent event;

  KeyDebouncer_Init(&key, false, 0U);
  assert(!KeyDebouncer_Update(&key, KEY_ID_K1, true, 10U, &event));
  assert(!KeyDebouncer_Update(&key, KEY_ID_K1, true, 40U, &event));
  assert(KeyDebouncer_Update(&key, KEY_ID_K1, true, 1240U, &event));
  assert(event.type == KEY_EVENT_LONG_PRESS);
  assert(!KeyDebouncer_Update(&key, KEY_ID_K1, false, 1300U, &event));
  assert(!KeyDebouncer_Update(&key, KEY_ID_K1, false, 1330U, &event));

  assert(!KeyDebouncer_Update(&key, KEY_ID_K1, true, 2000U, &event));
  assert(!KeyDebouncer_Update(&key, KEY_ID_K1, true, 2030U, &event));
  assert(!KeyDebouncer_Update(&key, KEY_ID_K1, false, 2100U, &event));
  assert(KeyDebouncer_Update(&key, KEY_ID_K1, false, 2130U, &event));
  assert(event.type == KEY_EVENT_SHORT_PRESS);
}

static LineCalibration full_range_calibration(bool dark_is_high) {
  LineCalibration calibration;
  size_t i;

  memset(&calibration, 0, sizeof(calibration));
  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    calibration.minimum[i] = 0U;
    calibration.maximum[i] = 4095U;
  }
  calibration.dark_is_high = dark_is_high;
  calibration.valid = true;
  return calibration;
}

static void test_line_calculation(void) {
  LineCalibration calibration = full_range_calibration(true);
  LineSensorSample sample;
  LineTrackingData tracking;
  uint16_t raw[CAR_LINE_CHANNEL_COUNT] = {0U};

  raw[3] = 4095U;
  raw[4] = 4095U;
  assert(LineSensor_Compute(raw, &calibration, 10U, &sample, &tracking));
  assert(tracking.state == LINE_STATE_NORMAL);
  assert(tracking.position == 0);

  memset(raw, 0, sizeof(raw));
  raw[0] = 4095U;
  assert(LineSensor_Compute(raw, &calibration, 20U, &sample, &tracking));
  assert(tracking.position == -3500);
  assert(tracking.error == 3500);

  memset(raw, 0, sizeof(raw));
  assert(LineSensor_Compute(raw, &calibration, 30U, &sample, &tracking));
  assert(tracking.state == LINE_STATE_LOST);

  memset(raw, 0xFF, sizeof(raw));
  assert(LineSensor_Compute(raw, &calibration, 40U, &sample, &tracking));
  assert(tracking.state == LINE_STATE_INTERSECTION);

  calibration.dark_is_high = false;
  memset(raw, 0xFF, sizeof(raw));
  raw[7] = 0U;
  assert(LineSensor_Compute(raw, &calibration, 50U, &sample, &tracking));
  assert(tracking.position == 3500);
}

static void test_runtime_calibration(void) {
  uint16_t low[CAR_LINE_CHANNEL_COUNT] = {0U};
  uint16_t high[CAR_LINE_CHANNEL_COUNT];
  size_t i;

  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    high[i] = 4095U;
  }
  LineSensor_Init(true);
  LineSensor_StartCalibration(0U);
  LineSensor_FeedRaw(low, 10U);
  LineSensor_FeedRaw(high, 100U);
  LineSensor_Service(CAR_LINE_CALIBRATION_MS);
  assert(LineSensor_GetCalibrationState() == LINE_CAL_SUCCEEDED);
  assert(LineSensor_IsCalibrated());
}

static void test_uart_protocol(void) {
  static const uint8_t check[] = "123456789";
  uint8_t decoded[16];
  uint8_t encoded[UART_PROTOCOL_MAX_FRAME_SIZE];
  UartProtocolFrame frame = {0};
  UartProtocolFrame received;
  UartProtocolDecoder decoder;
  size_t length, i;

  assert(UartProtocol_Crc8(check, sizeof(check) - 1U) == 0xF4U);
  UartProtocol_WriteU32(decoded, 0x78563412UL);
  assert(decoded[0] == 0x12U && decoded[1] == 0x34U &&
         decoded[2] == 0x56U && decoded[3] == 0x78U);

  frame.message_type = UART_MSG_CMD_VEL;
  frame.payload_length = 8U;
  UartProtocol_WriteFloat(&frame.payload[0], 0.5F);
  UartProtocol_WriteFloat(&frame.payload[4], -1.0F);
  length = UartProtocol_Encode(&frame, encoded, sizeof(encoded));
  assert(length == 13U);
  assert(encoded[0] == 0x55U && encoded[1] == 0xAAU);
  assert(encoded[2] == UART_MSG_CMD_VEL && encoded[3] == 8U);
  UartProtocolDecoder_Init(&decoder);
  for (i = 0U; i < length - 1U; ++i)
    assert(UartProtocolDecoder_Push(&decoder, encoded[i], &received) == UART_DECODE_NONE);
  assert(UartProtocolDecoder_Push(&decoder, encoded[length - 1U], &received) ==
         UART_DECODE_FRAME);
  assert(received.payload_length == 8U);
  assert(UartProtocol_ReadFloat(&received.payload[0]) == 0.5F);
  assert(UartProtocol_ReadFloat(&received.payload[4]) == -1.0F);

  encoded[length - 1U] ^= 0x55U;
  UartProtocolDecoder_Init(&decoder);
  for (i = 0U; i < length; ++i) (void)UartProtocolDecoder_Push(&decoder, encoded[i], &received);
  assert(decoder.crc_errors == 1U);

  /* Invalid length is rejected, then scanning resumes at the next 55 AA. */
  UartProtocolDecoder_Init(&decoder);
  assert(UartProtocolDecoder_Push(&decoder, 0x55U, &received) == UART_DECODE_NONE);
  assert(UartProtocolDecoder_Push(&decoder, 0xAAU, &received) == UART_DECODE_NONE);
  assert(UartProtocolDecoder_Push(&decoder, UART_MSG_CMD_VEL, &received) == UART_DECODE_NONE);
  assert(UartProtocolDecoder_Push(&decoder, 200U, &received) == UART_DECODE_OVERFLOW);
  assert(decoder.overflow_errors == 1U);
  frame.message_type = UART_MSG_HELLO_REQ;
  frame.payload_length = 1U;
  frame.payload[0] = UART_PROTOCOL_VERSION;
  length = UartProtocol_Encode(&frame, encoded, sizeof(encoded));
  for (i = 0U; i + 1U < length; ++i)
    assert(UartProtocolDecoder_Push(&decoder, encoded[i], &received) == UART_DECODE_NONE);
  assert(UartProtocolDecoder_Push(&decoder, encoded[length - 1U], &received) ==
         UART_DECODE_FRAME);
  assert(received.message_type == UART_MSG_HELLO_REQ);

  /* Two frames can be received back-to-back in one DMA chunk. */
  for (i = 0U; i < length; ++i) {
    UartDecodeResult result = UartProtocolDecoder_Push(&decoder, encoded[i], &received);
    assert(result == (i + 1U == length ? UART_DECODE_FRAME : UART_DECODE_NONE));
  }
  for (i = 0U; i < length; ++i) {
    UartDecodeResult result = UartProtocolDecoder_Push(&decoder, encoded[i], &received);
    assert(result == (i + 1U == length ? UART_DECODE_FRAME : UART_DECODE_NONE));
  }
}

static void test_remote_control(void) {
  ChassisConfig chassis = {0.10F, 0.40F, 1000U, 1.0F, 1, 1};
  RemoteVelocityCommand command = {0};
  RemoteControlSnapshot snapshot;
  WheelSpeed target;

  RemoteControl_Init(0x11223344UL, true, 0U);
  RemoteControl_OnHello(1000U);
  assert(RemoteControl_GetSnapshot().state == REMOTE_DISABLED);
  assert(RemoteControl_RequestArm(0x11223344UL, 2000U) == UART_ACK_DENIED_STATE);
  RemoteControl_Enable(3000U);
  assert(RemoteControl_GetSnapshot().state == REMOTE_READY);
  assert(RemoteControl_RequestArm(0x11223344UL, 4000U) == UART_ACK_OK);
  snapshot = RemoteControl_GetSnapshot();
  assert(snapshot.state == REMOTE_ARMED);
  RemoteControl_Disarm(4500U);
  assert(RemoteControl_GetSnapshot().state == REMOTE_READY);
  assert(RemoteControl_RequestArm(0x11223344UL, 5000U) == UART_ACK_OK);
  snapshot = RemoteControl_GetSnapshot();
  command.linear_x_mps = 0.5F;
  command.angular_z_radps = 1.0F;
  command.received_us = 6000U;
  assert(RemoteControl_AcceptCommand(&command, &chassis, &target) == UART_ACK_OK);
  assert(target.left_mps < target.right_mps);
  command.linear_x_mps = 2.0F;
  command.angular_z_radps = 2.0F;
  command.received_us = 7000U;
  assert(RemoteControl_AcceptCommand(&command, &chassis, &target) == UART_ACK_OK);
  assert(target.left_mps > 0.0F && target.right_mps <= 1.0F);
  /* v/w was scaled by one common factor, so wheel ratio is unchanged. */
  assert(fabsf((target.left_mps / target.right_mps) - (1.6F / 2.4F)) < 0.001F);
  command.linear_x_mps = NAN;
  assert(RemoteControl_AcceptCommand(&command, &chassis, &target) == UART_ACK_BAD_PAYLOAD);
  command.linear_x_mps = 0.0F;
  assert(!RemoteControl_Service(256999U));
  assert(RemoteControl_Service(257001U));
  assert(RemoteControl_GetSnapshot().state == REMOTE_FAULT);
}

static void test_encoder_wrap_and_accumulation(void) {
  const EncoderBackend backend = {encoder_read_counts};
  ChassisConfig chassis = {0.10F, 0.40F, 1000U, 1.0F, 1, -1};
  EncoderCounter16 counter16;
  int64_t left, right;

  /* 验证TIM3硬件16位计数器的正向和反向回绕扩展。 */
  EncoderCounter16_Reset(&counter16);
  assert(EncoderCounter16_Update(&counter16, 65534U) == 0);
  assert(EncoderCounter16_Update(&counter16, 65535U) == 1);
  assert(EncoderCounter16_Update(&counter16, 0U) == 2);
  assert(EncoderCounter16_Update(&counter16, 65535U) == 1);
  assert(EncoderCounter16_Update(&counter16, 65534U) == 0);

  s_encoder_left = INT32_MAX;
  s_encoder_right = INT32_MIN;
  Encoder_Init(&backend, &chassis);
  assert(Encoder_Update(0.01F));
  s_encoder_left = INT32_MIN;
  s_encoder_right = INT32_MAX;
  assert(Encoder_Update(0.01F));
  Encoder_GetCounts(&left, &right);
  assert(left == 1);
  assert(right == 1);
}

static void test_odometry(void) {
  ChassisConfig chassis = {0.10F, 0.40F, 1000U, 1.0F, 1, 1};
  WheelSpeed speed = {1.0F, 1.0F};
  OdometryState state;
  OdometryEstimator_Init(&chassis, 0.98F);
  OdometryEstimator_Update(0.0F, 0.0F, speed, 0, 0, true, 0.0F, 0.01F);
  OdometryEstimator_Update(0.1F, 0.1F, speed, 100, 100, true, 0.0F, 0.1F);
  state = OdometryEstimator_Get();
  assert(state.x_m > 0.099F && state.x_m < 0.101F);
  assert(state.y_m == 0.0F && state.path_length_m > 0.099F);
  OdometryEstimator_Update(0.0F, 0.0F, speed, 0, 0, false, 0.0F, 0.1F);
  assert((OdometryEstimator_Get().status_flags & ODOM_STATUS_DEGRADED_IMU) != 0U);
  OdometryEstimator_Reset();
  state = OdometryEstimator_Get();
  assert(state.x_m == 0.0F && state.y_m == 0.0F && state.yaw_rad == 0.0F);
  OdometryEstimator_Update(0.0F, 0.0F, speed, 0, 0, false, 0.0F, 0.1F);
  OdometryEstimator_Update(-0.1F, 0.1F, speed, -100, 100, false, 0.0F, 0.1F);
  state = OdometryEstimator_Get();
  assert(state.yaw_rad > 0.49F && state.yaw_rad < 0.51F);
}

static void test_imu_estimator(void) {
  ImuSample sample = {{0.0F, 0.0F, 9.80665F}, {0.0F, 0.0F, 0.0F}, 25.0F, 0U, true};
  ImuState state;
  uint64_t time_us;
  ImuEstimator_Init(0U);
  for (time_us = 5000U; time_us <= 2005000U; time_us += 5000U)
    ImuEstimator_Feed(&sample, time_us);
  assert(ImuEstimator_IsCalibrated());
  sample.gyro_radps[2] = 1.0F;
  for (; time_us <= 3005000U; time_us += 5000U) ImuEstimator_Feed(&sample, time_us);
  state = ImuEstimator_GetState();
  assert(state.relative_yaw_rad > 0.9F && state.relative_yaw_rad < 1.1F);
  assert((ImuEstimator_GetDebug().status_flags & IMU_STATUS_NOT_FOR_NAVIGATION) != 0U);
  assert((state.status_flags & IMU_STATUS_NOT_FOR_NAVIGATION) == 0U);
}

int main(void) {
  test_at8236();
  test_pid();
  test_key_debounce();
  test_line_calculation();
  test_runtime_calibration();
  test_uart_protocol();
  test_remote_control();
  test_encoder_wrap_and_accumulation();
  test_odometry();
  test_imu_estimator();
  puts("all algorithm tests passed");
  return 0;
}
