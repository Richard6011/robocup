#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UART_PROTOCOL_MAGIC 0xA55AU
#define UART_PROTOCOL_VERSION 1U
#define UART_PROTOCOL_HEADER_SIZE 18U
#define UART_PROTOCOL_CRC_SIZE 4U
#define UART_PROTOCOL_MAX_FRAME_SIZE 256U
#define UART_PROTOCOL_MAX_PAYLOAD \
  (UART_PROTOCOL_MAX_FRAME_SIZE - UART_PROTOCOL_HEADER_SIZE - UART_PROTOCOL_CRC_SIZE)
#define UART_PROTOCOL_MAX_ENCODED_SIZE 259U

typedef enum {
  UART_MSG_HELLO_REQ = 0x01,
  UART_MSG_TIME_SYNC_REQ = 0x02,
  UART_MSG_ARM_REQUEST = 0x10,
  UART_MSG_DISARM = 0x11,
  UART_MSG_CMD_VEL = 0x12,
  UART_MSG_RESET_ODOM = 0x13,
  UART_MSG_CLEAR_FAULT_REQUEST = 0x14,
  UART_MSG_ACK = 0x80,
  UART_MSG_HELLO_INFO = 0x81,
  UART_MSG_TIME_SYNC_RESP = 0x82,
  UART_MSG_ODOM_STATE = 0x90,
  UART_MSG_IMU_STATE = 0x91,
  UART_MSG_IMU_DEBUG = 0x92,
  UART_MSG_SYSTEM_STATUS = 0x93,
  UART_MSG_FAULT_EVENT = 0x94
} UartMessageType;

typedef enum {
  UART_ACK_OK = 0,
  UART_ACK_PENDING = 1,
  UART_ACK_DENIED_STATE = 2,
  UART_ACK_DENIED_CONFIG = 3,
  UART_ACK_BAD_PAYLOAD = 4,
  UART_ACK_BAD_TOKEN = 5,
  UART_ACK_UNSUPPORTED = 6,
  UART_ACK_BUSY = 7,
  UART_ACK_VERSION_MISMATCH = 8
} UartAckResult;

typedef struct {
  uint8_t version;
  uint8_t message_type;
  uint8_t flags;
  uint16_t sequence;
  uint64_t timestamp_us;
  uint16_t payload_length;
  uint8_t payload[UART_PROTOCOL_MAX_PAYLOAD];
} UartProtocolFrame;

typedef enum {
  UART_DECODE_NONE = 0,
  UART_DECODE_FRAME,
  UART_DECODE_ERROR,
  UART_DECODE_OVERFLOW
} UartDecodeResult;

typedef struct {
  uint8_t encoded[UART_PROTOCOL_MAX_ENCODED_SIZE];
  size_t length;
  bool discard_until_delimiter;
  uint32_t crc_errors;
  uint32_t format_errors;
  uint32_t overflow_errors;
} UartProtocolDecoder;

uint32_t UartProtocol_Crc32c(const uint8_t *data, size_t length);
size_t UartProtocol_CobsEncode(const uint8_t *input, size_t length,
                              uint8_t *output, size_t capacity);
size_t UartProtocol_CobsDecode(const uint8_t *input, size_t length,
                              uint8_t *output, size_t capacity);
size_t UartProtocol_Encode(const UartProtocolFrame *frame, uint8_t *output,
                          size_t capacity);
void UartProtocolDecoder_Init(UartProtocolDecoder *decoder);
UartDecodeResult UartProtocolDecoder_Push(UartProtocolDecoder *decoder,
                                         uint8_t byte,
                                         UartProtocolFrame *frame);

void UartProtocol_WriteU16(uint8_t *data, uint16_t value);
void UartProtocol_WriteU32(uint8_t *data, uint32_t value);
void UartProtocol_WriteU64(uint8_t *data, uint64_t value);
void UartProtocol_WriteFloat(uint8_t *data, float value);
uint16_t UartProtocol_ReadU16(const uint8_t *data);
uint32_t UartProtocol_ReadU32(const uint8_t *data);
uint64_t UartProtocol_ReadU64(const uint8_t *data);
float UartProtocol_ReadFloat(const uint8_t *data);

#endif
