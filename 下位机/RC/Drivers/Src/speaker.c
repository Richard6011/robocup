/* UART4 语音模块驱动实现。 */
#include "speaker.h"

#include "usart.h"

#define SPEAKER_FRAME_SIZE 6U
#define SPEAKER_UART_TIMEOUT_MS 20U
#define SPEAKER_CMD 0xAAU
#define SPEAKER_LENGTH 0x07U
#define SPEAKER_PAYLOAD_LENGTH 0x02U

bool Speaker_Speak(Audioname_t audioname) {
  uint16_t audio_id = (uint16_t)audioname;
  uint8_t frame[SPEAKER_FRAME_SIZE];

  /* 当前只注册1～12号音频，非法编号不能下发给语音模块。 */
  if ((audio_id < (uint16_t)ARRIVE_1) ||
      (audio_id > (uint16_t)ARRIVE_12)) {
    return false;
  }

  frame[0] = SPEAKER_CMD;
  frame[1] = SPEAKER_LENGTH;
  frame[2] = SPEAKER_PAYLOAD_LENGTH;
  frame[3] = (uint8_t)(audio_id >> 8U);
  frame[4] = (uint8_t)(audio_id & 0xFFU);

  /* 校验为前五个字节求和的低八位，不是CRC。 */
  frame[5] = (uint8_t)((uint16_t)frame[0] + frame[1] + frame[2] +
                       frame[3] + frame[4]);

  /* 9600bps下6字节发送时间约6.25ms，20ms足以覆盖正常发送。 */
  return HAL_UART_Transmit(&huart4, frame, sizeof(frame),
                           SPEAKER_UART_TIMEOUT_MS) == HAL_OK;
}
