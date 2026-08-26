/* UART v1 协议定义：固定帧头、长度字段和 CRC8。 */
#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define UART_PROTOCOL_SYNC_1 0x55U       /* 帧头第 1 字节。 */
#define UART_PROTOCOL_SYNC_2 0xAAU       /* 帧头第 2 字节。 */
#define UART_PROTOCOL_VERSION 1U         /* HELLO 中协商的协议标识。 */
#define UART_PROTOCOL_MAX_PAYLOAD 128U   /* 防止长度字段导致缓冲区越界。 */
#define UART_PROTOCOL_FRAME_OVERHEAD 5U  /* 55 AA + TYPE + LENGTH + CRC8。 */
#define UART_PROTOCOL_MAX_FRAME_SIZE \
  (UART_PROTOCOL_FRAME_OVERHEAD + UART_PROTOCOL_MAX_PAYLOAD)

typedef enum {
  UART_MSG_HELLO_REQ = 0x01,          /* 主机 -> MCU：协议版本握手。 */
  UART_MSG_TIME_SYNC_REQ = 0x02,      /* 主机 -> MCU：时间同步请求。 */
  UART_MSG_ARM_REQUEST = 0x10,        /* 主机 -> MCU：请求进入 ARMED。 */
  UART_MSG_DISARM = 0x11,             /* 主机 -> MCU：立即停车并解除运行。 */
  UART_MSG_CMD_VEL = 0x12,            /* 主机 -> MCU：线速度/角速度命令。 */
  UART_MSG_RESET_ODOM = 0x13,         /* 主机 -> MCU：复位里程计原点。 */
  UART_MSG_CLEAR_FAULT_REQUEST = 0x14,/* 主机 -> MCU：表达清故障意图。 */
  UART_MSG_ACK = 0x80,                /* MCU -> 主机：管理命令结果。 */
  UART_MSG_HELLO_INFO = 0x81,         /* MCU -> 主机：版本和能力信息。 */
  UART_MSG_TIME_SYNC_RESP = 0x82,     /* MCU -> 主机：时间同步响应。 */
  UART_MSG_ODOM_STATE = 0x90,          /* MCU -> 主机：编码器/融合里程计。 */
  UART_MSG_IMU_STATE = 0x91,          /* MCU -> 主机：IMU 和姿态状态。 */
  UART_MSG_IMU_DEBUG = 0x92,          /* MCU -> 主机：不可导航的惯性调试量。 */
  UART_MSG_SYSTEM_STATUS = 0x93,      /* MCU -> 主机：状态、统计和故障码。 */
  UART_MSG_FAULT_EVENT = 0x94         /* MCU -> 主机：故障事件。 */
} UartMessageType;

typedef enum {
  UART_ACK_OK = 0,                    /* 命令已接受。 */
  UART_ACK_DENIED_STATE = 1,          /* 当前状态不允许该命令。 */
  UART_ACK_DENIED_CONFIG = 2,         /* 硬件或机械配置无效。 */
  UART_ACK_BAD_PAYLOAD = 3,           /* 长度、数值或格式错误。 */
  UART_ACK_UNSUPPORTED = 4,           /* 未实现的消息类型。 */
  UART_ACK_BUSY = 5,                  /* 资源暂时忙。 */
  UART_ACK_VERSION_MISMATCH = 6       /* HELLO 协议标识不匹配。 */
} UartAckResult;

typedef struct {
  /* 解码后的线缆消息，不包含帧头和 CRC。 */
  uint8_t message_type;
  uint8_t payload_length;
  uint8_t payload[UART_PROTOCOL_MAX_PAYLOAD];
} UartProtocolFrame;

typedef enum {
  UART_DECODE_NONE = 0,
  UART_DECODE_FRAME,
  UART_DECODE_ERROR,
  UART_DECODE_OVERFLOW
} UartDecodeResult;

typedef enum {
  UART_RX_WAIT_55 = 0,
  UART_RX_WAIT_AA,
  UART_RX_READ_TYPE,
  UART_RX_READ_LENGTH,
  UART_RX_READ_PAYLOAD,
  UART_RX_READ_CRC
} UartProtocolRxState;

typedef struct {
  UartProtocolRxState state;       /* 当前接收状态。 */
  UartProtocolFrame working;       /* 正在组装的消息。 */
  uint8_t payload_index;            /* 已接收 Payload 字节数。 */
  uint8_t running_crc;              /* TYPE、LENGTH、Payload 的累计 CRC。 */
  uint32_t crc_errors;              /* CRC 不匹配计数。 */
  uint32_t format_errors;           /* 帧头、长度或状态错误计数。 */
  uint32_t overflow_errors;         /* Payload 超过协议上限的计数。 */
} UartProtocolDecoder;

/* 计算 CRC-8/ATM，校验范围不包含 55 AA 帧头。 */
uint8_t UartProtocol_Crc8(const uint8_t *data, size_t length);
/* 将解码后的消息序列化为线上帧；返回 0 表示容量不足或参数非法。 */
size_t UartProtocol_Encode(const UartProtocolFrame *frame, uint8_t *output,
                          size_t capacity);
/* 将解码器置于等待第一个 55 的初始状态。 */
void UartProtocolDecoder_Init(UartProtocolDecoder *decoder);
/* 丢弃当前半帧，但保留错误统计。 */
void UartProtocolDecoder_ResetFrame(UartProtocolDecoder *decoder);
/* 输入一个字节；只有返回 UART_DECODE_FRAME 时 frame 才是完整有效帧。 */
UartDecodeResult UartProtocolDecoder_Push(UartProtocolDecoder *decoder,
                                         uint8_t byte,
                                         UartProtocolFrame *frame);

/* 以下函数按小端序读写整数和 IEEE-754 float，避免结构体对齐差异。 */
void UartProtocol_WriteU32(uint8_t *data, uint32_t value);
void UartProtocol_WriteU64(uint8_t *data, uint64_t value);
void UartProtocol_WriteFloat(uint8_t *data, float value);
uint32_t UartProtocol_ReadU32(const uint8_t *data);
uint64_t UartProtocol_ReadU64(const uint8_t *data);
float UartProtocol_ReadFloat(const uint8_t *data);

#endif
