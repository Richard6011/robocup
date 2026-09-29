/*
 * ROS 串口桥接层：完成 UART 帧解析、命令分发和遥测打包。
 * STM32 不运行 ROS，ROS 话题与本协议的转换由 RK3588 上位机完成。
 */
#include "ros_link.h"

#include <math.h>
#include <string.h>

#include "car_config.h"
#include "rfid_task.h"
#include "speaker.h"

#define PENDING_DEPTH 8U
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
static uint8_t s_peer_compatible;
static uint64_t s_last_rx_byte_us;
static RosLinkStatistics s_statistics;
static uint8_t s_rfid_generation;
static uint8_t s_rfid_last_number;
static uint8_t s_rfid_holding;

static uint8_t enqueue(uint8_t type, const uint8_t *payload, uint16_t length);

static void enqueue_ack(const UartProtocolFrame *request, UartAckResult result);

static void enqueue_hello(void);

static void process_frame(const UartProtocolFrame *frame, uint64_t received_us);

void RosLink_Init(uint32_t boot_id) {
  UartProtocolDecoder_Init(&s_decoder);
  memset(s_pending, 0, sizeof(s_pending));
  memset(&s_statistics, 0, sizeof(s_statistics));
  s_pending_read = s_pending_write = s_pending_count = 0U;
  s_boot_id = boot_id;
  s_peer_compatible = false;
  s_last_rx_byte_us = 0U;
  s_rfid_generation = 0U;
  s_rfid_last_number = 0U;
  s_rfid_holding = 0U;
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

static uint8_t encode_message(uint8_t type, const uint8_t *payload, uint16_t payload_length,
                           uint64_t now_us, uint8_t *encoded, size_t capacity,
                           size_t *length);

bool RosLink_BuildPending(uint64_t now_us, uint8_t *encoded, size_t capacity,
                          size_t *length) {
  PendingMessage message;
  MotionResult result;
  uint8_t payload[11];
  /* 先发ACK再发动作终态；结果留在控制器队列，不与ACK争抢队列槽。 */
  if (capacity < 16U) return false;
  if (s_pending_count == 0U) {
    if (MotionController_TakeResult(&result) == 0U) return false;
    payload[0] = result.action;
    payload[1] = result.quarter_turns;
    payload[2] = result.result;
    UartProtocol_WriteFloat(&payload[3], result.final_heading_rad);
    UartProtocol_WriteFloat(&payload[7], result.target_heading_rad);
    return encode_message(UART_MSG_MOTION_RESULT, payload, sizeof(payload),
                          now_us, encoded, capacity, length);
  }
  message = s_pending[s_pending_read];
  s_pending_read = (s_pending_read + 1U) % PENDING_DEPTH;
  --s_pending_count;
  return encode_message(message.type, message.payload, message.payload_length,
                        now_us, encoded, capacity, length);
}

bool RosLink_BuildOdometry(const CarAppSnapshot *s, uint64_t now_us,
                           uint8_t *encoded, size_t capacity, size_t *length) {
  /* ODOM_STATE 字段按 UART_PROTOCOL.md 的偏移逐一写入，禁止结构体直传。 */
  uint8_t p[21]; size_t o = 0U;
#define PUT_ODOM_FLOAT(v) do { UartProtocol_WriteFloat(&p[o], (v)); o += 4U; } while (0)
  PUT_ODOM_FLOAT(s->odometry.x_m); PUT_ODOM_FLOAT(s->odometry.y_m);
  PUT_ODOM_FLOAT(s->odometry.yaw_rad); PUT_ODOM_FLOAT(s->odometry.linear_mps);
  PUT_ODOM_FLOAT(s->odometry.angular_radps);
#undef PUT_ODOM_FLOAT
  p[o++] = (uint8_t)(s->odometry.status_flags & 0xFFU);
  return encode_message(UART_MSG_ODOM_STATE, p, (uint16_t)o, now_us, encoded, capacity, length);
}

bool RosLink_BuildImu(const CarAppSnapshot *s, uint64_t now_us,
                      uint8_t *encoded, size_t capacity, size_t *length) {
  uint8_t p[29]; size_t o = 0U, i;
  for (i = 0U; i < 3U; ++i) { UartProtocol_WriteFloat(&p[o], s->imu.accel_mps2[i]); o += 4U; }
  for (i = 0U; i < 3U; ++i) { UartProtocol_WriteFloat(&p[o], s->imu.gyro_radps[i]); o += 4U; }
  UartProtocol_WriteFloat(&p[o], s->imu.relative_yaw_rad); o += 4U;
  {
    /* 内部状态保留 32 位，串口 v1.2.12 仅发送低 8 位；当前定义的状态位均在低位。 */
    p[o++] = (uint8_t)(s->imu.status_flags & 0xFFU);
  }
  return encode_message(UART_MSG_IMU_STATE, p, (uint16_t)o, now_us, encoded, capacity, length);
}

bool RosLink_BuildImuDebug(const CarAppSnapshot *s, uint64_t now_us,
                           uint8_t *encoded, size_t capacity, size_t *length) {
  uint8_t p[21]; size_t o = 0U;
#define PUT_DEBUG_FLOAT(v) do { UartProtocol_WriteFloat(&p[o], (v)); o += 4U; } while (0)
  PUT_DEBUG_FLOAT(s->imu_debug.velocity_x_mps); PUT_DEBUG_FLOAT(s->imu_debug.velocity_y_mps);
  PUT_DEBUG_FLOAT(s->imu_debug.position_x_m); PUT_DEBUG_FLOAT(s->imu_debug.position_y_m);
  PUT_DEBUG_FLOAT(s->imu_debug.relative_yaw_rad);
#undef PUT_DEBUG_FLOAT
  p[o++] = (uint8_t)(s->imu_debug.status_flags & 0xFFU);
  return encode_message(UART_MSG_IMU_DEBUG, p, (uint16_t)o, now_us, encoded, capacity, length);
}

bool RosLink_BuildStatus(const CarAppSnapshot *s, uint64_t now_us,
                         uint32_t uart_overflows, uint8_t *encoded,
                         size_t capacity, size_t *length) {
  RosLinkStatistics stats = RosLink_GetStatistics();
  uint8_t p[7] = {0U};
  uint64_t communication_error_sum =
      (uint64_t)stats.crc_errors +
      (uint64_t)stats.format_errors +
      (uint64_t)stats.decoder_overflows +
      (uint64_t)uart_overflows +
      (uint64_t)stats.tx_drops;
  /* 汇总字段仍为 uint32；超过可表示范围时饱和，避免回绕成较小的错误数。 */
  uint32_t communication_errors = communication_error_sum > 0xFFFFFFFFULL ?
      0xFFFFFFFFUL : (uint32_t)communication_error_sum;

  (void)now_us;
  p[0] = (uint8_t)s->remote.state;
  p[1] = s->remote.command_saturated ? 1U : 0U;
  p[2] = (uint8_t)s->fault.code;
  UartProtocol_WriteU32(&p[3], communication_errors);
  return encode_message(UART_MSG_SYSTEM_STATUS, p, sizeof(p), now_us, encoded, capacity, length);
}

static void observe_rfid(uint8_t present, uint8_t card_number) {
  uint8_t valid = (present != 0U) && (card_number >= 1U) && (card_number <= 12U);
  if (valid != 0U) {
    if ((s_rfid_holding == 0U) || (card_number != s_rfid_last_number)) {
      ++s_rfid_generation;
      s_rfid_last_number = card_number;
      s_rfid_holding = 1U;
    }
  } else if (present == 0U) {
    s_rfid_holding = 0U;
  }
}

bool RosLink_BuildRfidCard(uint64_t now_us, uint8_t *encoded, size_t capacity,
                           size_t *length) {
  uint8_t card_number = 0U;
  uint8_t present = RfidTask_GetLastCard(&card_number);
  uint8_t payload[3];
  if (present == 0U) card_number = 0U;
  observe_rfid(present, card_number);
  payload[0] = present ? 1U : 0U;
  payload[1] = card_number;
  payload[2] = s_rfid_generation;
  return encode_message(UART_MSG_RFID_CARD, payload, sizeof(payload), now_us,
                        encoded, capacity, length);
}

RosLinkStatistics RosLink_GetStatistics(void) { return s_statistics; }

static uint8_t enqueue(uint8_t type, const uint8_t *payload, uint16_t length) {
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

static void enqueue_hello(void) {
  /* HELLO_INFO 只返回协议标识、硬件能力、boot_id 和当前安全状态；
   * 固件版本属于构建元数据，不再占用串口 Payload。 */
  uint8_t payload[7] = {0U};
  RemoteControlSnapshot remote = RemoteControl_GetSnapshot();
  uint8_t capabilities = 0U;
  if (CAR_HW_MOTOR_BOUND) capabilities |= (uint8_t)(1U << 0);
  if (CAR_HW_ENCODER_BOUND) capabilities |= (uint8_t)(1U << 1);
  if (CAR_HW_IMU_BOUND) capabilities |= (uint8_t)(1U << 2);
  if (CAR_HW_OLED_BOUND) capabilities |= (uint8_t)(1U << 3);
  payload[0] = UART_PROTOCOL_VERSION;
  payload[1] = capabilities;
  UartProtocol_WriteU32(&payload[2], s_boot_id);
  payload[6] = (uint8_t)remote.state;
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
    enqueue_hello();
    if (!s_peer_compatible)
      enqueue_ack(frame, UART_ACK_VERSION_MISMATCH);
    return;
  }
  switch (frame->message_type) {
    case UART_MSG_ARM_REQUEST:
      /* ARM 在上电 ARMED 时保持幂等，READY 时完成重新使能。 */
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
    case UART_MSG_MOTION_ACTION: {
      MotionActionCommand command;
      if (frame->payload_length != 8U) {
        enqueue_ack(frame, UART_ACK_BAD_PAYLOAD);
        break;
      }
      command.action = frame->payload[0];
      command.quarter_turns = frame->payload[1];
      command.speed_mmps = (uint16_t)frame->payload[2] |
                           ((uint16_t)frame->payload[3] << 8U);
      command.distance_mm = UartProtocol_ReadU32(&frame->payload[4]);
      result = CarApp_AcceptMotion(&command);
      enqueue_ack(frame, result);
      break;
    }
    case UART_MSG_SPEAK_AUDIO:
      /* 语音播放不依赖运动使能；下位机负责把编号转交给UART4模块。 */
      if (!s_peer_compatible) {
        enqueue_ack(frame, UART_ACK_VERSION_MISMATCH);
      } else if (frame->payload_length != 1U) {
        enqueue_ack(frame, UART_ACK_BAD_PAYLOAD);
      } else if ((frame->payload[0] < (uint8_t)ARRIVE_1) ||
                 (frame->payload[0] > (uint8_t)ARRIVE_12)) {
        enqueue_ack(frame, UART_ACK_BAD_PAYLOAD);
      } else if (Speaker_Speak((Audioname_t)frame->payload[0])) {
        enqueue_ack(frame, UART_ACK_OK);
      } else {
        enqueue_ack(frame, UART_ACK_BUSY);
      }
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
    default:
      ++s_statistics.unsupported_messages;
      enqueue_ack(frame, UART_ACK_UNSUPPORTED);
      break;
  }
}

static uint8_t encode_message(uint8_t type, const uint8_t *payload, uint16_t payload_length,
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
