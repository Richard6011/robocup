#include <stdio.h>
#include <string.h>

#include "uart_protocol.h"

static void print_frame(const char *name, UartProtocolFrame *frame, int corrupt) {
  uint8_t encoded[UART_PROTOCOL_MAX_FRAME_SIZE];
  size_t length = UartProtocol_Encode(frame, encoded, sizeof(encoded));
  size_t i;
  if (corrupt && length > 5U) encoded[4] ^= 0x01U;
  printf("%s:", name);
  for (i = 0U; i < length; ++i) printf(" %02X", encoded[i]);
  putchar('\n');
}

int main(void) {
  UartProtocolFrame frame;
  memset(&frame, 0, sizeof(frame));
  frame.message_type = UART_MSG_HELLO_REQ;
  frame.payload_length = 1U;
  frame.payload[0] = UART_PROTOCOL_VERSION;
  print_frame("HELLO_REQ", &frame, 0);

  memset(&frame, 0, sizeof(frame));
  frame.message_type = UART_MSG_CMD_VEL;
  frame.payload_length = 12U;
  UartProtocol_WriteU32(&frame.payload[0], 0x12345678UL);
  UartProtocol_WriteFloat(&frame.payload[4], 0.0F);
  UartProtocol_WriteFloat(&frame.payload[8], 0.0F);
  print_frame("CMD_VEL_ZERO", &frame, 0);
  print_frame("CMD_VEL_BAD_CRC", &frame, 1);
  return 0;
}
