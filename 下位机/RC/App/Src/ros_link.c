/*
 * ROS 串口桥接层：完成 UART 帧解析、命令分发和遥测打包。
 * STM32 不运行 ROS，ROS 话题与本协议的转换由 RK3588 上位机完成。
 */
#include "ros_link.h"

#include <math.h>
#include <string.h>

#include "car_config.h"
#include "monotonic_time.h"

#define PENDING_DEPTH 8U
#define FW_VERSION_MAJOR 1U
#define FW_VERSION_MINOR 2U
#define FW_VERSION_PATCH 5U

typedef struct {
  uint8_t type;
  uint16_t payload_length;
  uint8_t payload[32];
} PendingMessage;

static UartProtocolDecoder s_decoder;
static PendingMessage s_pending[PENDING_DEPTH];
static size_t s_pending_read;
static size_t s_pending_write;
static size_t s_pending_count;
static uint32_t s_boot_id;
static bool s_peer_compatible;
static uint64_t s_last_rx_byte_us;
static RosLinkStatistics s_statistics;

static bool enqueue(uint8_t type, const uint8_t *payload, uint16_t length) {
  /* 队列满时拒绝低优先级遥测，不能影响控制安全路径。 */
  PendingMessage *message;
  if ((length > sizeof(s_pending[0].payload)) || (s_pending_count >= PENDING_DEPTH)) {
    ++s_statistics.tx_drops;
    return false;
  }
  message = &s_pending[s_pending_write];
  message->type = type;
  message->payload_length = length;
  if (length != 0U) memcpy(message->payload, payload, length);
  s_pending_write = (s_pending_write + 1U) % PENDING_DEPTH;
  ++s_pending_count;
  return true;
}

static void enqueue_ack(const UartProtocolFrame *request, UartAckResult result) {
  /* ACK 只回显请求类型和结果码；高速 CMD_VEL 成功时不逐帧应答。 */
  uint8_t payload[2];
  payload[0] = request->message_type;
  payload[1] = (uint8_t)result;
  (void)enqueue(UART_MSG_ACK, payload, sizeof(payload));
}

static void enqueue_hello(const UartProtocolFrame *request) {
  /* HELLO_INFO 同时返回固件版本、硬件能力、boot_id 和当前安全状态。 */
  uint8_t payload[16] = {0U};
  RemoteControlSnapshot remote = RemoteControl_GetSnapshot();
  uint32_t capabilities = 0U;
  if (CAR_HW_MOTOR_BOUND) capabilities |= 1UL << 0;
  if (CAR_HW_ENCODER_BOUND) capabilities |= 1UL << 1;
  if (CAR_HW_IMU_BOUND) capabilities |= 1UL << 2;
  if (CAR_HW_OLED_BOUND) capabilities |= 1UL << 3;
  payload[0] = UART_PROTOCOL_VERSION;
  payload[1] = FW_VERSION_MAJOR;
  payload[2] = FW_VERSION_MINOR;
  payload[3] = FW_VERSION_PATCH;
  UartProtocol_WriteU32(&payload[4], capabilities);
  UartProtocol_WriteU32(&payload[8], s_boot_id);
  payload[12] = remote.config_valid ? 1U : 0U;
  payload[13] = (uint8_t)remote.state;
  payload[14] = request->payload[0];
  payload[15] = 0U;
  (void)enqueue(UART_MSG_HELLO_INFO, payload, sizeof(payload));
}

static void process_frame(const UartProtocolFrame *frame, uint64_t received_us) {
  UartAckResult result;
  if (frame->message_type == UART_MSG_HELLO_REQ) {
    /* HELLO 是进入管理命令路径的协议版本协商入口。 */
    if (frame->payload_length != 1U) {
      enqueue_ack(frame, UART_ACK_BAD_PAYLOAD);
      return;
    }
    s_peer_compatible = frame->payload[0] == UART_PROTOCOL_VERSION;
    if (s_peer_compatible) CarApp_OnHello(received_us);
    enqueue_hello(frame);
    if (!s_peer_compatible)
      enqueue_ack(frame, UART_ACK_VERSION_MISMATCH);
    return;
  }
  switch (frame->message_type) {
    case UART_MSG_TIME_SYNC_REQ: {
      uint8_t payload[24];
      if (frame->payload_length != 8U) { enqueue_ack(frame, UART_ACK_BAD_PAYLOAD); break; }
      memcpy(&payload[0], frame->payload, 8U);
      UartProtocol_WriteU64(&payload[8], received_us);
      UartProtocol_WriteU64(&payload[16], 0U); /* Filled immediately before TX. */
      (void)enqueue(UART_MSG_TIME_SYNC_RESP, payload, sizeof(payload));
      break;
    }
    case UART_MSG_ARM_REQUEST:
      /* ARM 仍需要上位机先按 K2 进入 READY，串口不能绕过物理使能。 */
      if (!s_peer_compatible) result = UART_ACK_VERSION_MISMATCH;
      else if (frame->payload_length != 4U) result = UART_ACK_BAD_PAYLOAD;
      else result = CarApp_RequestArm(UartProtocol_ReadU32(frame->payload), received_us);
      enqueue_ack(frame, result);
      break;
    case UART_MSG_DISARM:
      /* DISARM 是幂等停车命令，空 Payload 才有效。 */
      if (frame->payload_length != 0U) result = UART_ACK_BAD_PAYLOAD;
      else { CarApp_Disarm(received_us); result = UART_ACK_OK; }
      enqueue_ack(frame, result);
      break;
    case UART_MSG_CMD_VEL: {
      RemoteVelocityCommand command;
      /* 速度帧只包含两个 float；非法长度和非有限值禁止进入控制环。 */
      if (frame->payload_length != 8U) { enqueue_ack(frame, UART_ACK_BAD_PAYLOAD); break; }
      command.linear_x_mps = UartProtocol_ReadFloat(&frame->payload[0]);
      command.angular_z_radps = UartProtocol_ReadFloat(&frame->payload[4]);
      command.received_us = received_us;
      result = CarApp_AcceptCommand(&command);
      if ((result == UART_ACK_BAD_PAYLOAD) &&
          (!isfinite(command.linear_x_mps) || !isfinite(command.angular_z_radps))) {
        CarApp_EnterFault(FAULT_INVALID_COMMAND, (uint32_t)(received_us / 1000ULL),
                          frame->message_type);
      }
      /* High-rate commands are only acknowledged on errors. */
      if (result != UART_ACK_OK) enqueue_ack(frame, result);
      break;
    }
    case UART_MSG_RESET_ODOM:
      /* 里程计只能在未运行状态复位，避免改变运动中的坐标原点。 */
      result = frame->payload_length == 0U ? CarApp_ResetOdometry(received_us) : UART_ACK_BAD_PAYLOAD;
      enqueue_ack(frame, result);
      break;
    case UART_MSG_CLEAR_FAULT_REQUEST:
      result = UART_ACK_DENIED_STATE;
      if (frame->payload_length != 0U) result = UART_ACK_BAD_PAYLOAD;
      enqueue_ack(frame, result);
      break;
    default:
      ++s_statistics.unsupported_messages;
      enqueue_ack(frame, UART_ACK_UNSUPPORTED);
      break;
  }
}

void RosLink_Init(uint32_t boot_id) {
  UartProtocolDecoder_Init(&s_decoder);
  memset(s_pending, 0, sizeof(s_pending));
  memset(&s_statistics, 0, sizeof(s_statistics));
  s_pending_read = s_pending_write = s_pending_count = 0U;
  s_boot_id = boot_id;
  s_peer_compatible = false;
  s_last_rx_byte_us = 0U;
}

void RosLink_ProcessByte(uint8_t byte, uint64_t received_us) {
  UartProtocolFrame frame;
  if ((s_last_rx_byte_us != 0U) &&
      ((received_us - s_last_rx_byte_us) > CAR_PROTOCOL_INTERBYTE_TIMEOUT_US))
    /* 半帧长时间没有后续字节时，认为链路中断并重新搜帧。 */
    UartProtocolDecoder_ResetFrame(&s_decoder);
  s_last_rx_byte_us = received_us;
  UartDecodeResult result = UartProtocolDecoder_Push(&s_decoder, byte, &frame);
  if (result == UART_DECODE_FRAME) process_frame(&frame, received_us);
  s_statistics.crc_errors = s_decoder.crc_errors;
  s_statistics.format_errors = s_decoder.format_errors;
  s_statistics.decoder_overflows = s_decoder.overflow_errors;
}

static bool encode_message(uint8_t type, const uint8_t *payload, uint16_t payload_length,
                           uint64_t now_us, uint8_t *encoded, size_t capacity,
                           size_t *length) {
  UartProtocolFrame frame;
  size_t result;
  (void)now_us;
  if (payload_length > UART_PROTOCOL_MAX_PAYLOAD) return false;
  memset(&frame, 0, sizeof(frame));
  frame.message_type = type;
  frame.payload_length = (uint8_t)payload_length;
  if (payload_length != 0U) memcpy(frame.payload, payload, payload_length);
  result = UartProtocol_Encode(&frame, encoded, capacity);
  if (length != 0) *length = result;
  return result != 0U;
}

bool RosLink_BuildPending(uint64_t now_us, uint8_t *encoded, size_t capacity,
                          size_t *length) {
  PendingMessage message;
  if (s_pending_count == 0U) return false;
  message = s_pending[s_pending_read];
  s_pending_read = (s_pending_read + 1U) % PENDING_DEPTH;
  --s_pending_count;
  /* 在真正发送前填写 t3，避免把排队时间计入发送时间。 */
  if ((message.type == UART_MSG_TIME_SYNC_RESP) && (message.payload_length == 24U))
    UartProtocol_WriteU64(&message.payload[16], now_us);
  return encode_message(message.type, message.payload, message.payload_length,
                        now_us, encoded, capacity, length);
}

bool RosLink_BuildOdometry(const CarAppSnapshot *s, uint64_t now_us,
                           uint8_t *encoded, size_t capacity, size_t *length) {
  /* ODOM_STATE 字段按 UART_PROTOCOL.md 的偏移逐一写入，禁止结构体直传。 */
  uint8_t p[56]; size_t o = 0U;
  UartProtocol_WriteU64(&p[o], (uint64_t)s->odometry.left_ticks); o += 8U;
  UartProtocol_WriteU64(&p[o], (uint64_t)s->odometry.right_ticks); o += 8U;
#define PUT_ODOM_FLOAT(v) do { UartProtocol_WriteFloat(&p[o], (v)); o += 4U; } while (0)
  PUT_ODOM_FLOAT(s->odometry.left_speed_mps); PUT_ODOM_FLOAT(s->odometry.right_speed_mps);
  PUT_ODOM_FLOAT(s->odometry.x_m); PUT_ODOM_FLOAT(s->odometry.y_m);
  PUT_ODOM_FLOAT(s->odometry.yaw_rad); PUT_ODOM_FLOAT(s->odometry.linear_mps);
  PUT_ODOM_FLOAT(s->odometry.angular_radps); PUT_ODOM_FLOAT(s->odometry.path_length_m);
#undef PUT_ODOM_FLOAT
  UartProtocol_WriteU32(&p[o], s->odometry.status_flags); o += 4U;
  return encode_message(UART_MSG_ODOM_STATE, p, (uint16_t)o, now_us, encoded, capacity, length);
}

bool RosLink_BuildImu(const CarAppSnapshot *s, uint64_t now_us,
                      uint8_t *encoded, size_t capacity, size_t *length) {
  uint8_t p[44]; size_t o = 0U, i;
  for (i = 0U; i < 3U; ++i) { UartProtocol_WriteFloat(&p[o], s->imu.accel_mps2[i]); o += 4U; }
  for (i = 0U; i < 3U; ++i) { UartProtocol_WriteFloat(&p[o], s->imu.gyro_radps[i]); o += 4U; }
  UartProtocol_WriteFloat(&p[o], s->imu.temperature_c); o += 4U;
  UartProtocol_WriteFloat(&p[o], s->imu.roll_rad); o += 4U;
  UartProtocol_WriteFloat(&p[o], s->imu.pitch_rad); o += 4U;
  UartProtocol_WriteFloat(&p[o], s->imu.relative_yaw_rad); o += 4U;
  UartProtocol_WriteU32(&p[o], s->imu.status_flags); o += 4U;
  return encode_message(UART_MSG_IMU_STATE, p, (uint16_t)o, now_us, encoded, capacity, length);
}

bool RosLink_BuildImuDebug(const CarAppSnapshot *s, uint64_t now_us,
                           uint8_t *encoded, size_t capacity, size_t *length) {
  uint8_t p[24]; size_t o = 0U;
#define PUT_DEBUG_FLOAT(v) do { UartProtocol_WriteFloat(&p[o], (v)); o += 4U; } while (0)
  PUT_DEBUG_FLOAT(s->imu_debug.velocity_x_mps); PUT_DEBUG_FLOAT(s->imu_debug.velocity_y_mps);
  PUT_DEBUG_FLOAT(s->imu_debug.position_x_m); PUT_DEBUG_FLOAT(s->imu_debug.position_y_m);
  PUT_DEBUG_FLOAT(s->imu_debug.relative_yaw_rad);
#undef PUT_DEBUG_FLOAT
  UartProtocol_WriteU32(&p[o], s->imu_debug.status_flags); o += 4U;
  return encode_message(UART_MSG_IMU_DEBUG, p, (uint16_t)o, now_us, encoded, capacity, length);
}

bool RosLink_BuildStatus(const CarAppSnapshot *s, uint64_t now_us,
                         uint32_t uart_overflows, uint8_t *encoded,
                         size_t capacity, size_t *length) {
  RosLinkStatistics stats = RosLink_GetStatistics();
  uint8_t p[32] = {0U};
  /* 没有收到过 CMD_VEL 时用 UINT32_MAX 表示“无有效命令”。 */
  uint32_t command_age_ms = s->remote.last_command_us == 0U ? 0xFFFFFFFFUL :
      (uint32_t)((now_us - s->remote.last_command_us) / 1000ULL);
  p[0] = (uint8_t)s->remote.state;
  p[1] = s->remote.config_valid ? 1U : 0U;
  p[2] = s->remote.command_saturated ? 1U : 0U;
  UartProtocol_WriteU32(&p[4], (uint32_t)s->fault.code);
  UartProtocol_WriteU32(&p[8], s->uptime_ms);
  UartProtocol_WriteU32(&p[12], command_age_ms);
  UartProtocol_WriteU32(&p[16], stats.crc_errors);
  UartProtocol_WriteU32(&p[20], stats.format_errors);
  UartProtocol_WriteU32(&p[24], stats.decoder_overflows + uart_overflows);
  UartProtocol_WriteU32(&p[28], stats.tx_drops);
  return encode_message(UART_MSG_SYSTEM_STATUS, p, sizeof(p), now_us, encoded, capacity, length);
}

bool RosLink_BuildFault(const CarAppSnapshot *s, uint64_t now_us,
                        uint8_t *encoded, size_t capacity, size_t *length) {
  uint8_t p[12];
  UartProtocol_WriteU32(&p[0], (uint32_t)s->fault.code);
  UartProtocol_WriteU32(&p[4], s->fault.timestamp_ms);
  UartProtocol_WriteU32(&p[8], s->fault.detail);
  return encode_message(UART_MSG_FAULT_EVENT, p, sizeof(p), now_us, encoded, capacity, length);
}

RosLinkStatistics RosLink_GetStatistics(void) { return s_statistics; }
