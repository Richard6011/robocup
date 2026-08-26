#ifndef FAULT_MANAGER_H
#define FAULT_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"

typedef struct {
  FaultCode code;
  uint32_t timestamp_ms;
  uint32_t detail;
} FaultRecord;

void FaultManager_Init(void);
bool FaultManager_Latch(FaultCode code, uint32_t timestamp_ms, uint32_t detail);
void FaultManager_Clear(void);
bool FaultManager_IsActive(void);
FaultRecord FaultManager_Get(void);
const char *FaultManager_Name(FaultCode code);

#endif
