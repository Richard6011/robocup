/* 编码器采样和累计计数，使用无符号差值兼容定时器回绕。 */
#include "encoder.h"

#include <math.h>

static const EncoderBackend *s_backend;
static const ChassisConfig *s_config;
static int32_t s_previous_left;
static int32_t s_previous_right;
static float s_left_distance;
static float s_right_distance;
static int64_t s_left_counts;
static int64_t s_right_counts;
static WheelSpeed s_speed;
static bool s_has_previous;

void EncoderCounter16_Reset(EncoderCounter16 *counter) {
  if (counter == 0) return;
  counter->previous = 0U;
  counter->extended = 0;
  counter->initialized = false;
}

int32_t EncoderCounter16_Update(EncoderCounter16 *counter, uint16_t current) {
  int16_t delta;
  if (counter == 0) return 0;
  if (!counter->initialized) {
    counter->previous = current;
    counter->initialized = true;
    return counter->extended;
  }
  /* 16位模减法同时覆盖65535→0正向回绕和0→65535反向回绕。 */
  delta = (int16_t)(uint16_t)(current - counter->previous);
  counter->previous = current;
  /* 先转无符号执行模加法，避免有符号32位累计溢出的未定义行为。 */
  counter->extended = (int32_t)((uint32_t)counter->extended +
                                (uint32_t)(int32_t)delta);
  return counter->extended;
}

void Encoder_Init(const EncoderBackend *backend, const ChassisConfig *config) {
  s_backend = backend;
  s_config = config;
  s_has_previous = false;
  Encoder_ResetDistance();
}

bool Encoder_IsBound(void) {
  return (s_backend != 0) && (s_backend->read_counts != 0);
}

bool Encoder_Update(float dt_s) {
  int32_t left;
  int32_t right;
  int32_t delta_left;
  int32_t delta_right;
  float meters_per_count;

  if (!Encoder_IsBound() || (s_config == 0) || (dt_s <= 0.0F) ||
      (s_config->encoder_ppr == 0U) || (s_config->gear_ratio <= 0.0F) ||
      (s_config->wheel_diameter_m <= 0.0F)) {
    s_speed.left_mps = 0.0F;
    s_speed.right_mps = 0.0F;
    return false;
  }
  if (!s_backend->read_counts(&left, &right)) {
    return false;
  }
  if (!s_has_previous) {
    /* 首次读取建立计数基准，避免把上电瞬间计数当成运动增量。 */
    s_previous_left = left;
    s_previous_right = right;
    s_has_previous = true;
    return true;
  }

  /* 无符号减法利用 C 的模运算特性处理 32 位计数器回绕。 */
  delta_left = (int32_t)((uint32_t)left - (uint32_t)s_previous_left);
  delta_right = (int32_t)((uint32_t)right - (uint32_t)s_previous_right);
  s_previous_left = left;
  s_previous_right = right;
  meters_per_count = (3.14159265359F * s_config->wheel_diameter_m) /
                     ((float)s_config->encoder_ppr * s_config->gear_ratio);
  /* 轮周长 / (编码器 PPR × 减速比) 得到每个计数对应的车轮距离。 */
  s_left_distance += (float)(delta_left * s_config->left_direction) * meters_per_count;
  s_right_distance += (float)(delta_right * s_config->right_direction) * meters_per_count;
  s_left_counts += (int64_t)delta_left * s_config->left_direction;
  s_right_counts += (int64_t)delta_right * s_config->right_direction;
  s_speed.left_mps = ((float)(delta_left * s_config->left_direction) * meters_per_count) / dt_s;
  s_speed.right_mps = ((float)(delta_right * s_config->right_direction) * meters_per_count) / dt_s;
  return true;
}

WheelSpeed Encoder_GetSpeed(void) {
  return s_speed;
}

void Encoder_GetDistance(float *left_m, float *right_m) {
  if (left_m != 0) {
    *left_m = s_left_distance;
  }
  if (right_m != 0) {
    *right_m = s_right_distance;
  }
}

void Encoder_GetCounts(int64_t *left, int64_t *right) {
  if (left != 0) *left = s_left_counts;
  if (right != 0) *right = s_right_counts;
}

void Encoder_ResetDistance(void) {
  s_left_distance = 0.0F;
  s_right_distance = 0.0F;
  s_left_counts = 0;
  s_right_counts = 0;
  s_speed.left_mps = 0.0F;
  s_speed.right_mps = 0.0F;
  s_has_previous = false;
}
