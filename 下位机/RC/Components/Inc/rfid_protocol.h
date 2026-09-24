#ifndef RFID_PROTOCOL_H
#define RFID_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define RFID_PROTOCOL_STX 0xAAU
#define RFID_PROTOCOL_DEVICE 0x0000U
#define RFID_PROTOCOL_CMD_REQUEST_TYPEA 0x1000U
#define RFID_PROTOCOL_CMD_AUTHEN_CLASS 0x1001U
#define RFID_PROTOCOL_CMD_READ_CLASS 0x1002U
#define RFID_PROTOCOL_CMD_HALT 0x1004U
#define RFID_PROTOCOL_AUTH_KEY_A 0x60U
#define RFID_PROTOCOL_SECTOR_0 0x00U
#define RFID_PROTOCOL_BLOCK_1 0x01U
#define RFID_PROTOCOL_MAX_DATA_SIZE 32U
#define RFID_PROTOCOL_MAX_FRAME_SIZE 40U

typedef struct {
  uint8_t index;
  uint16_t length;
  uint16_t device;
  uint16_t command;
  uint8_t status;
  uint8_t data[RFID_PROTOCOL_MAX_DATA_SIZE];
  uint8_t data_length;
} RfidProtocolFrame;

typedef struct {
  uint8_t bytes[RFID_PROTOCOL_MAX_FRAME_SIZE];
  size_t length;
  uint16_t expected_length;
} RfidProtocolParser;

typedef enum {
  RFID_PROTOCOL_PARSE_NONE = 0,
  RFID_PROTOCOL_PARSE_FRAME = 1,
  RFID_PROTOCOL_PARSE_ERROR = 2
} RfidProtocolParseResult;

typedef struct {
  uint8_t atqa[2];
  uint8_t sak;
  uint8_t uid[10];
  uint8_t uid_length;
} RfidTypeAUid;

void RfidProtocolParser_Init(RfidProtocolParser *parser);
RfidProtocolParseResult RfidProtocolParser_ProcessByte(
    RfidProtocolParser *parser, uint8_t byte, RfidProtocolFrame *frame);

uint8_t RfidProtocol_BuildCommand(uint8_t index, uint16_t device,
                                  uint16_t command, const uint8_t *data,
                                  uint8_t data_length, uint8_t *frame,
                                  size_t capacity, size_t *frame_length);

uint8_t RfidProtocol_DecodeTypeAUid(const RfidProtocolFrame *frame,
                                    RfidTypeAUid *uid);
uint8_t RfidProtocol_DecodeClassicBlock(const RfidProtocolFrame *frame,
                                        uint8_t block[16]);

#endif
