#include "uart_protocol.h"

#include <string.h>

void UartProtocol_WriteU16(uint8_t *data, uint16_t value) {
  data[0] = (uint8_t)value;
  data[1] = (uint8_t)(value >> 8U);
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
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  UartProtocol_WriteU32(data, bits);
}

uint16_t UartProtocol_ReadU16(const uint8_t *data) {
  return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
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

uint32_t UartProtocol_Crc32c(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFFUL;
  size_t i;
  uint8_t bit;
  if ((data == 0) && (length != 0U)) return 0U;
  for (i = 0U; i < length; ++i) {
    crc ^= data[i];
    for (bit = 0U; bit < 8U; ++bit) {
      crc = (crc >> 1U) ^ ((crc & 1U) ? 0x82F63B78UL : 0UL);
    }
  }
  return ~crc;
}

size_t UartProtocol_CobsEncode(const uint8_t *input, size_t length,
                              uint8_t *output, size_t capacity) {
  size_t read_index = 0U, write_index = 1U, code_index = 0U;
  uint8_t code = 1U;
  if ((output == 0) || (capacity == 0U) || ((input == 0) && length != 0U)) return 0U;
  while (read_index < length) {
    if (input[read_index] == 0U) {
      if (code_index >= capacity) return 0U;
      output[code_index] = code;
      code = 1U;
      code_index = write_index++;
      if (write_index > capacity) return 0U;
      ++read_index;
    } else {
      if (write_index >= capacity) return 0U;
      output[write_index++] = input[read_index++];
      if (++code == 0xFFU) {
        if (code_index >= capacity) return 0U;
        output[code_index] = code;
        code = 1U;
        code_index = write_index++;
        if (write_index > capacity) return 0U;
      }
    }
  }
  if (code_index >= capacity) return 0U;
  output[code_index] = code;
  return write_index;
}

size_t UartProtocol_CobsDecode(const uint8_t *input, size_t length,
                              uint8_t *output, size_t capacity) {
  size_t read_index = 0U, write_index = 0U;
  if ((input == 0) || (output == 0) || (length == 0U)) return 0U;
  while (read_index < length) {
    uint8_t code = input[read_index++];
    uint8_t i;
    if (code == 0U || (read_index + (size_t)code - 1U) > length) return 0U;
    for (i = 1U; i < code; ++i) {
      if (write_index >= capacity) return 0U;
      output[write_index++] = input[read_index++];
    }
    if ((code != 0xFFU) && (read_index < length)) {
      if (write_index >= capacity) return 0U;
      output[write_index++] = 0U;
    }
  }
  return write_index;
}

size_t UartProtocol_Encode(const UartProtocolFrame *frame, uint8_t *output,
                          size_t capacity) {
  uint8_t decoded[UART_PROTOCOL_MAX_FRAME_SIZE];
  size_t raw_length, encoded_length;
  if ((frame == 0) || (output == 0) ||
      (frame->payload_length > UART_PROTOCOL_MAX_PAYLOAD) ||
      (capacity < 2U)) return 0U;
  raw_length = UART_PROTOCOL_HEADER_SIZE + frame->payload_length + UART_PROTOCOL_CRC_SIZE;
  UartProtocol_WriteU16(&decoded[0], UART_PROTOCOL_MAGIC);
  decoded[2] = frame->version;
  decoded[3] = frame->message_type;
  decoded[4] = frame->flags;
  decoded[5] = 0U;
  UartProtocol_WriteU16(&decoded[6], frame->sequence);
  UartProtocol_WriteU16(&decoded[8], frame->payload_length);
  UartProtocol_WriteU64(&decoded[10], frame->timestamp_us);
  if (frame->payload_length != 0U) {
    memcpy(&decoded[UART_PROTOCOL_HEADER_SIZE], frame->payload, frame->payload_length);
  }
  UartProtocol_WriteU32(&decoded[raw_length - UART_PROTOCOL_CRC_SIZE],
                        UartProtocol_Crc32c(decoded, raw_length - UART_PROTOCOL_CRC_SIZE));
  encoded_length = UartProtocol_CobsEncode(decoded, raw_length, output, capacity - 1U);
  if (encoded_length == 0U) return 0U;
  output[encoded_length] = 0U;
  return encoded_length + 1U;
}

void UartProtocolDecoder_Init(UartProtocolDecoder *decoder) {
  if (decoder != 0) memset(decoder, 0, sizeof(*decoder));
}

static UartDecodeResult decode_frame(UartProtocolDecoder *decoder,
                                    UartProtocolFrame *frame) {
  uint8_t raw[UART_PROTOCOL_MAX_FRAME_SIZE];
  size_t raw_length = UartProtocol_CobsDecode(decoder->encoded, decoder->length,
                                              raw, sizeof(raw));
  uint16_t payload_length;
  uint32_t expected_crc, actual_crc;
  if (raw_length < UART_PROTOCOL_HEADER_SIZE + UART_PROTOCOL_CRC_SIZE) goto format_error;
  if (UartProtocol_ReadU16(&raw[0]) != UART_PROTOCOL_MAGIC) goto format_error;
  if (raw[5] != 0U) goto format_error;
  payload_length = UartProtocol_ReadU16(&raw[8]);
  if ((payload_length > UART_PROTOCOL_MAX_PAYLOAD) ||
      (raw_length != UART_PROTOCOL_HEADER_SIZE + payload_length + UART_PROTOCOL_CRC_SIZE))
    goto format_error;
  expected_crc = UartProtocol_ReadU32(&raw[raw_length - UART_PROTOCOL_CRC_SIZE]);
  actual_crc = UartProtocol_Crc32c(raw, raw_length - UART_PROTOCOL_CRC_SIZE);
  if (actual_crc != expected_crc) {
    ++decoder->crc_errors;
    return UART_DECODE_ERROR;
  }
  frame->version = raw[2];
  frame->message_type = raw[3];
  frame->flags = raw[4];
  frame->sequence = UartProtocol_ReadU16(&raw[6]);
  frame->payload_length = payload_length;
  frame->timestamp_us = UartProtocol_ReadU64(&raw[10]);
  if (payload_length != 0U) memcpy(frame->payload, &raw[UART_PROTOCOL_HEADER_SIZE], payload_length);
  return UART_DECODE_FRAME;

format_error:
  ++decoder->format_errors;
  return UART_DECODE_ERROR;
}

UartDecodeResult UartProtocolDecoder_Push(UartProtocolDecoder *decoder,
                                         uint8_t byte,
                                         UartProtocolFrame *frame) {
  UartDecodeResult result;
  if ((decoder == 0) || (frame == 0)) return UART_DECODE_ERROR;
  if (byte != 0U) {
    if (decoder->discard_until_delimiter) return UART_DECODE_NONE;
    if (decoder->length >= sizeof(decoder->encoded)) {
      decoder->length = 0U;
      decoder->discard_until_delimiter = true;
      ++decoder->overflow_errors;
      return UART_DECODE_OVERFLOW;
    }
    decoder->encoded[decoder->length++] = byte;
    return UART_DECODE_NONE;
  }
  if (decoder->discard_until_delimiter) {
    decoder->discard_until_delimiter = false;
    decoder->length = 0U;
    return UART_DECODE_NONE;
  }
  if (decoder->length == 0U) return UART_DECODE_NONE;
  result = decode_frame(decoder, frame);
  decoder->length = 0U;
  return result;
}
