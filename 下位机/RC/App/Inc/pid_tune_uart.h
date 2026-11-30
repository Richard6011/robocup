/* UART2双向轮速调参与遥测接口。 */
#ifndef PID_TUNE_UART_H
#define PID_TUNE_UART_H

#include <stdint.h>

void PidTuneUartTask(void *argument);
void PidTuneUart_RxErrorFromISR(void);

#endif
