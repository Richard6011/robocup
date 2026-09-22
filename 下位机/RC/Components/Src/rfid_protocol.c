#include "rfid_protocol.h"

#include <string.h>

static uint8_t xor_checksum(const uint8_t *data, size_t length) {
  uint8_t checksum = 0U;
  size_t i;
  for (i = 0U; i < length; ++i) checksum ^= data[i];
  return checksum;
}

static void parser_reset(RfidProtocolParser *parser) {
  parser->length = 0U;
  parser->expected_length = 0U;
}

void RfidProtocolParser_Init(RfidProtocolParser *parser) {
  if (parser == 0) return;
  memset(parser, 0, sizeof(*parser));
}

RfidProtocolParseResult RfidProtocolParser_ProcessByte(
    RfidProtocolParser *parser, uint8_t byte, RfidProtocolFrame *frame) {
  uint16_t payload_length;
  uint8_t checksum;

  if ((parser == 0) || (frame == 0)) return RFID_PROTOCOL_PARSE_ERROR;

  if (parser->length == 0U) {
    if (byte != RFID_PROTOCOL_STX) return RFID_PROTOCOL_PARSE_NONE;
    parser->bytes[parser->length++] = byte;
    return RFID_PROTOCOL_PARSE_NONE;
  }

  if (parser->length >= sizeof(parser->bytes)) {
    parser_reset(parser);
    return RFID_PROTOCOL_PARSE_ERROR;
  }
  parser->bytes[parser->length++] = byte;

  if ((parser->length == 4U) && (parser->bytes[0] == RFID_PROTOCOL_STX)) {
    payload_length = ((uint16_t)parser->bytes[2] << 8U) | parser->bytes[3];
    if ((payload_length < 5U) ||
        (payload_length > (5U + RFID_PROTOCOL_MAX_DATA_SIZE))) {
      parser_reset(parser);
      return RFID_PROTOCOL_PARSE_ERROR;
    }
    /* LEN不包含帧头、序号、LEN本身和校验字节。 */
    parser->expected_length = (uint16_t)(5U + payload_length);
  }

  if ((parser->expected_length == 0U) ||
      (parser->length < parser->expected_length))
    return RFID_PROTOCOL_PARSE_NONE;

  if (parser->length != parser->expected_length) {
    parser_reset(parser);
    return RFID_PROTOCOL_PARSE_ERROR;
  }

  checksum = xor_checksum(&parser->bytes[1], parser->length - 2U);
  if (checksum != parser->bytes[parser->length - 1U]) {
    parser_reset(parser);
    return RFID_PROTOCOL_PARSE_ERROR;
  }

  frame->index = parser->bytes[1];
  frame->length = ((uint16_t)parser->bytes[2] << 8U) | parser->bytes[3];
  frame->device = ((uint16_t)parser->bytes[4] << 8U) | parser->bytes[5];
  frame->command = ((uint16_t)parser->bytes[6] << 8U) | parser->bytes[7];
  frame->status = parser->bytes[8];
  frame->data_length = (uint8_t)(frame->length - 5U);
  if (frame->data_length != 0U)
    memcpy(frame->data, &parser->bytes[9], frame->data_length);
  parser_reset(parser);
  return RFID_PROTOCOL_PARSE_FRAME;
}

uint8_t RfidProtocol_BuildCommand(uint8_t index, uint16_t device,
                                  uint16_t command, const uint8_t *data,
                                  uint8_t data_length, uint8_t *frame,
                                  size_t capacity, size_t *frame_length) {
  uint16_t length;
  size_t total_length;

  if ((frame == 0) || (frame_length == 0) ||
      ((data_length != 0U) && (data == 0)))
    return 0U;
  length = (uint16_t)(4U + data_length);
  total_length = (size_t)length + 5U;
  if ((length > (4U + RFID_PROTOCOL_MAX_DATA_SIZE)) ||
      (capacity < total_length))
    return 0U;

  frame[0] = RFID_PROTOCOL_STX;
  frame[1] = index;
  frame[2] = (uint8_t)(length >> 8U);
  frame[3] = (uint8_t)length;
  frame[4] = (uint8_t)(device >> 8U);
  frame[5] = (uint8_t)device;
  frame[6] = (uint8_t)(command >> 8U);
  frame[7] = (uint8_t)command;
  if (data_length != 0U) memcpy(&frame[8], data, data_length);
  frame[8U + data_length] = xor_checksum(&frame[1], 7U + data_length);
  *frame_length = total_length;
  return 1U;
}

uint8_t RfidProtocol_DecodeTypeAUid(const RfidProtocolFrame *frame,
                                    RfidTypeAUid *uid) {
  uint8_t uid_length;
  if ((frame == 0) || (uid == 0) ||
      (frame->command != RFID_PROTOCOL_CMD_REQUEST_TYPEA) ||
      (frame->status != 0U) || (frame->data_length < 7U))
    return 0U;

  uid_length = (uint8_t)(frame->data_length - 3U);
  if ((uid_length != 4U) && (uid_length != 7U) && (uid_length != 10U))
    return 0U;
  uid->atqa[0] = frame->data[0];
  uid->atqa[1] = frame->data[1];
  uid->sak = frame->data[2];
  uid->uid_length = uid_length;
  memcpy(uid->uid, &frame->data[3], uid_length);
  return 1U;
}

uint8_t RfidProtocol_DecodeClassicBlock(const RfidProtocolFrame *frame,
                                        uint8_t block[16]) {
  if ((frame == 0) || (block == 0) ||
      (frame->command != RFID_PROTOCOL_CMD_READ_CLASS) ||
      (frame->status != 0U) || (frame->data_length != 16U))
    return 0U;
  memcpy(block, frame->data, 16U);
  return 1U;
}
