/*
 * 精简 UART 协议实现：55 AA 帧头、类型、长度、Payload 和 CRC8。
 * 解码器按字节运行，可跨 DMA 分段处理拆包、粘包和错误重同步。
 */
#include "uart_protocol.h"

#include <string.h>

static uint8_t crc8_update(uint8_t crc, uint8_t data) {
  uint8_t bit;
  crc ^= data;
  /* CRC-8/ATM：多项式 0x07，MSB first，无输入/输出反射。 */
  for (bit = 0U; bit < 8U; ++bit) {
    if ((crc & 0x80U) != 0U) crc = (uint8_t)((uint8_t)(crc << 1U) ^ 0x07U);
    else crc = (uint8_t)(crc << 1U);
  }
  return crc;
}

uint8_t UartProtocol_Crc8(const uint8_t *data, size_t length) {
  uint8_t crc = 0U;
  size_t i;
  if ((data == 0) && (length != 0U)) return 0U;
  for (i = 0U; i < length; ++i) crc = crc8_update(crc, data[i]);
  return crc;
}

size_t UartProtocol_Encode(const UartProtocolFrame *frame, uint8_t *output,
                           size_t capacity) {
  /* 不直接发送 C 结构体，逐字段生成固定的线缆格式。 */
  size_t length;
  if ((frame == 0) || (output == 0) ||
      (frame->payload_length > UART_PROTOCOL_MAX_PAYLOAD)) return 0U;
  length = (size_t)frame->payload_length + UART_PROTOCOL_FRAME_OVERHEAD;
  if (capacity < length) return 0U;
  output[0] = UART_PROTOCOL_SYNC_1;
  output[1] = UART_PROTOCOL_SYNC_2;
  output[2] = frame->message_type;
  output[3] = frame->payload_length;
  if (frame->payload_length != 0U)
    memcpy(&output[4], frame->payload, frame->payload_length);
  /* CRC 覆盖 TYPE、LENGTH 和 Payload，不覆盖 55 AA。 */
  output[length - 1U] = UartProtocol_Crc8(&output[2],
                                          (size_t)frame->payload_length + 2U);
  return length;
}

void UartProtocolDecoder_Init(UartProtocolDecoder *decoder) {
  if (decoder != 0) {
    memset(decoder, 0, sizeof(*decoder));
    decoder->state = UART_RX_WAIT_55;
  }
}

static void reset_decoder(UartProtocolDecoder *decoder) {
  decoder->state = UART_RX_WAIT_55;
  decoder->payload_index = 0U;
  decoder->running_crc = 0U;
}

void UartProtocolDecoder_ResetFrame(UartProtocolDecoder *decoder) {
  if (decoder != 0) reset_decoder(decoder);
}

UartDecodeResult UartProtocolDecoder_Push(UartProtocolDecoder *decoder,
                                         uint8_t byte,
                                         UartProtocolFrame *frame) {
  /* 每次只处理一个字节，CRC 错误后丢弃当前帧并重新寻找帧头。 */
  if ((decoder == 0) || (frame == 0)) return UART_DECODE_ERROR;
  switch (decoder->state) {
    case UART_RX_WAIT_55:
      if (byte == UART_PROTOCOL_SYNC_1) decoder->state = UART_RX_WAIT_AA;
      break;
    case UART_RX_WAIT_AA:
      /* 连续收到 55 时保留第二个 55，提升噪声后的重同步能力。 */
      if (byte == UART_PROTOCOL_SYNC_2) decoder->state = UART_RX_READ_TYPE;
      else if (byte != UART_PROTOCOL_SYNC_1) decoder->state = UART_RX_WAIT_55;
      break;
    case UART_RX_READ_TYPE:
      decoder->working.message_type = byte;
      decoder->running_crc = crc8_update(0U, byte);
      decoder->state = UART_RX_READ_LENGTH;
      break;
    case UART_RX_READ_LENGTH:
      decoder->working.payload_length = byte;
      decoder->running_crc = crc8_update(decoder->running_crc, byte);
      decoder->payload_index = 0U;
      if (byte > UART_PROTOCOL_MAX_PAYLOAD) {
        /* 长度来自外部，必须在写入 Payload 前检查。 */
        ++decoder->overflow_errors;
        reset_decoder(decoder);
        return UART_DECODE_OVERFLOW;
      }
      decoder->state = byte == 0U ? UART_RX_READ_CRC : UART_RX_READ_PAYLOAD;
      break;
    case UART_RX_READ_PAYLOAD:
      decoder->working.payload[decoder->payload_index++] = byte;
      decoder->running_crc = crc8_update(decoder->running_crc, byte);
      if (decoder->payload_index >= decoder->working.payload_length)
        decoder->state = UART_RX_READ_CRC;
      break;
    case UART_RX_READ_CRC:
      if (byte != decoder->running_crc) {
        /* 坏帧绝不能分发给上层，也不根据坏帧生成 ACK。 */
        ++decoder->crc_errors;
        reset_decoder(decoder);
        if (byte == UART_PROTOCOL_SYNC_1) decoder->state = UART_RX_WAIT_AA;
        return UART_DECODE_ERROR;
      }
      *frame = decoder->working;
      reset_decoder(decoder);
      return UART_DECODE_FRAME;
    default:
      ++decoder->format_errors;
      reset_decoder(decoder);
      return UART_DECODE_ERROR;
  }
  return UART_DECODE_NONE;
}

void UartProtocol_WriteU32(uint8_t *data, uint32_t value) {
  size_t i;
  for (i = 0U; i < 4U; ++i) data[i] = (uint8_t)(value >> (8U * i));
}

void UartProtocol_WriteU64(uint8_t *data, uint64_t value) {
  size_t i;
  for (i = 0U; i < 8U; ++i) data[i] = (uint8_t)(value >> (8U * i));
}

void UartProtocol_WriteFloat(uint8_t *data, float value) {
  /* memcpy 避免直接强转指针造成未对齐访问或严格别名问题。 */
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  UartProtocol_WriteU32(data, bits);
}

uint32_t UartProtocol_ReadU32(const uint8_t *data) {
  return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) |
         ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
}

uint64_t UartProtocol_ReadU64(const uint8_t *data) {
  uint64_t value = 0U;
  size_t i;
  for (i = 0U; i < 8U; ++i) value |= (uint64_t)data[i] << (8U * i);
  return value;
}

float UartProtocol_ReadFloat(const uint8_t *data) {
  uint32_t bits = UartProtocol_ReadU32(data);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}
