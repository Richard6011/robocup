/* 编码器计数、速度和累计距离接口。 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"

typedef struct {
  bool (*read_counts)(int32_t *left, int32_t *right);
} EncoderBackend;

/* 把16位硬件正交计数器扩展为可长期连续读取的32位软件计数器。 */
typedef struct {
  uint16_t previous;
  int32_t extended;
  bool initialized;
} EncoderCounter16;

void EncoderCounter16_Reset(EncoderCounter16 *counter);
int32_t EncoderCounter16_Update(EncoderCounter16 *counter, uint16_t current);

void Encoder_Init(const EncoderBackend *backend, const ChassisConfig *config);
bool Encoder_IsBound(void);
bool Encoder_Update(float dt_s);
WheelSpeed Encoder_GetSpeed(void);
void Encoder_GetDistance(float *left_m, float *right_m);
void Encoder_GetCounts(int64_t *left, int64_t *right);
void Encoder_ResetDistance(void);

#endif
