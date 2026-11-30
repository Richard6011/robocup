#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdint.h>

#include "car_types.h"

void AppTasks_Init(void);
void AppTasks_ReportFault(FaultCode code, uint32_t detail);
void AppTasks_LineAdcHalfCompleteFromISR(void);
void AppTasks_LineAdcCompleteFromISR(void);
void AppTasks_RosUartRxEventFromISR(void);
void AppTasks_RosUartTxCompleteFromISR(void);
void AppTasks_ImuDataReadyFromISR(void);

#endif
