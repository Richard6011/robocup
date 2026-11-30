/* ROS-UART 链路接口：输入字节流，输出协议遥测帧。 */
#ifndef ROS_LINK_H
#define ROS_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "car_app.h"
#include "uart_protocol.h"

typedef struct {
  uint32_t crc_errors;
  uint32_t format_errors;
  uint32_t decoder_overflows;
  uint32_t unsupported_messages;
  uint32_t tx_drops;
} RosLinkStatistics;

void RosLink_Init(uint32_t boot_id);
/* UART字节流中断后丢弃当前半帧，保留累计错误统计和会话状态。 */
void RosLink_ResetRxFrame(void);
/* 输入一个字节；仅在组成CRC正确的完整帧时返回true。 */
bool RosLink_ProcessByte(uint8_t byte, uint64_t received_us);
bool RosLink_BuildPending(uint64_t now_us, uint8_t *encoded, size_t capacity,
                          size_t *length);
bool RosLink_BuildOdometry(const CarAppSnapshot *snapshot, uint64_t now_us,
                           uint8_t *encoded, size_t capacity, size_t *length);
bool RosLink_BuildImu(const CarAppSnapshot *snapshot, uint64_t now_us,
                      uint8_t *encoded, size_t capacity, size_t *length);
bool RosLink_BuildImuDebug(const CarAppSnapshot *snapshot, uint64_t now_us,
                           uint8_t *encoded, size_t capacity, size_t *length);
bool RosLink_BuildStatus(const CarAppSnapshot *snapshot, uint64_t now_us,
                         uint32_t uart_overflows, uint8_t *encoded,
                         size_t capacity, size_t *length);
bool RosLink_BuildRfidCard(uint64_t now_us, uint8_t *encoded, size_t capacity,
                           size_t *length);
RosLinkStatistics RosLink_GetStatistics(void);

#endif
