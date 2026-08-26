/* 故障锁存器：只保存首个故障，避免后续故障覆盖根因。 */
#ifndef FAULT_MANAGER_H
#define FAULT_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"

typedef struct {
  FaultCode code;           /* 故障枚举，FAULT_NONE 表示无故障。 */
  uint32_t timestamp_ms;   /* 首次锁存故障的系统毫秒时间。 */
  uint32_t detail;         /* 附加信息，例如左右轮位图或错误计数。 */
} FaultRecord;

/* 上电或人工恢复时清空故障记录。 */
void FaultManager_Init(void);
/* 只接受第一个非 NONE 故障；已有故障时返回 false。 */
bool FaultManager_Latch(FaultCode code, uint32_t timestamp_ms, uint32_t detail);
/* 清除故障记录，调用前应确认故障源已经消失。 */
void FaultManager_Clear(void);
/* 查询是否存在锁存故障。 */
bool FaultManager_IsActive(void);
/* 返回故障记录副本，避免调用者直接修改内部状态。 */
FaultRecord FaultManager_Get(void);
/* 将故障码映射为用于 OLED/调试的静态字符串。 */
const char *FaultManager_Name(FaultCode code);

#endif
