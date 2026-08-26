/* 编码器计数、速度和累计距离接口。 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"

typedef struct {
  bool (*read_counts)(int32_t *left, int32_t *right);
} EncoderBackend;

void Encoder_Init(const EncoderBackend *backend, const ChassisConfig *config);
bool Encoder_IsBound(void);
bool Encoder_Update(float dt_s);
WheelSpeed Encoder_GetSpeed(void);
void Encoder_GetDistance(float *left_m, float *right_m);
void Encoder_GetCounts(int64_t *left, int64_t *right);
void Encoder_ResetDistance(void);

#endif
