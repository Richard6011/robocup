/* 故障管理只负责锁存和查询；电机急停由 AppTasks/CarApp 立即执行。 */
#include "fault_manager.h"

static FaultRecord s_fault;

void FaultManager_Init(void) {
  s_fault.code = FAULT_NONE;
  s_fault.timestamp_ms = 0U;
  s_fault.detail = 0U;
}

bool FaultManager_Latch(FaultCode code, uint32_t timestamp_ms, uint32_t detail) {
  /* 首故障优先，避免后续连锁故障覆盖真正根因。 */
  if ((code == FAULT_NONE) || (s_fault.code != FAULT_NONE)) {
    return false;
  }
  s_fault.code = code;
  s_fault.timestamp_ms = timestamp_ms;
  s_fault.detail = detail;
  return true;
}

void FaultManager_Clear(void) {
  FaultManager_Init();
}

bool FaultManager_IsActive(void) {
  return s_fault.code != FAULT_NONE;
}

FaultRecord FaultManager_Get(void) {
  return s_fault;
}

const char *FaultManager_Name(FaultCode code) {
  static const char *const names[] = {
      "NONE",       "IMU_INIT",    "IMU_TIMEOUT",  "LINE_NO_CAL",
      "LINE_LOST",  "LINE_ADC",    "ENCODER_LEFT", "ENCODER_RIGHT",
      "MOTOR_STALL", "CTRL_OVERRUN", "QUEUE_FULL",   "STACK_LOW",
      "BAD_CONFIG", "COMM_TIMEOUT", "PROTOCOL", "BAD_COMMAND",
      "UART_RX_OVERFLOW"};
  if ((unsigned int)code >= (sizeof(names) / sizeof(names[0]))) {
    return "UNKNOWN";
  }
  return names[code];
}
