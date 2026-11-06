/* 8 路循迹算法保留在组件层，当前 ROS 运行模式不创建 LineTask。 */
#include "line_sensor.h"

#include <limits.h>
#include <string.h>

static const int16_t k_weights[CAR_LINE_CHANNEL_COUNT] = {
    -3500, -2500, -1500, -500, 500, 1500, 2500, 3500};
/* 权重从车头朝前观察时按左到右排列，中心目标位置为 0。 */

static LineCalibration s_calibration;
static LineCalibrationState s_calibration_state;
static uint32_t s_calibration_started_ms;
static LineSensorSample s_sample;
static LineTrackingData s_tracking;

static void finish_calibration(void);

static uint16_t normalize(uint16_t raw, uint16_t minimum, uint16_t maximum,
                          bool dark_is_high) {
  uint32_t value;
  uint32_t span;

  /* 标定范围无效时返回零，调用者随后会将本帧视为无效。 */
  if (maximum <= minimum) {
    return 0U;
  }
  if (raw < minimum) {
    raw = minimum;
  } else if (raw > maximum) {
    raw = maximum;
  }
  span = (uint32_t)maximum - minimum;
  /* 先裁剪到标定范围，再映射到统一的 0~1000 强度。 */
  value = (((uint32_t)raw - minimum) * 1000U) / span;
  if (!dark_is_high) {
    value = 1000U - value;
  }
  return (uint16_t)value;
}

void LineSensor_Init(bool dark_is_high) {
  size_t i;

  /* 标定结果只放 RAM，上电必须重新标定。 */
  memset(&s_calibration, 0, sizeof(s_calibration));
  memset(&s_sample, 0, sizeof(s_sample));
  memset(&s_tracking, 0, sizeof(s_tracking));
  s_calibration.dark_is_high = dark_is_high;
  s_calibration_state = LINE_CAL_IDLE;
  s_tracking.state = LINE_STATE_INVALID;
  /* 最小值初始化为最大整数，第一次采样即可正确更新。 */
  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    s_calibration.minimum[i] = UINT16_MAX;
  }
}

void LineSensor_StartCalibration(uint32_t now_ms) {
  size_t i;

  /* 标定期间旧参数立即失效，防止半成品参数被使用。 */
  /* 标定窗口开启后，旧参数立即失效，避免混用新旧范围。 */
  s_calibration.valid = false;
  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    s_calibration.minimum[i] = UINT16_MAX;
    s_calibration.maximum[i] = 0U;
  }
  /* 所有通道的最小/最大值将在接下来的窗口内独立统计。 */
  s_calibration_started_ms = now_ms;
  s_calibration_state = LINE_CAL_CAPTURING;
}

void LineSensor_CancelCalibration(void) {
  if (s_calibration_state == LINE_CAL_CAPTURING) {
    s_calibration.valid = false;
    s_calibration_state = LINE_CAL_CANCELLED;
  }
}

void LineSensor_Service(uint32_t now_ms) {
  if ((s_calibration_state == LINE_CAL_CAPTURING) &&
      ((uint32_t)(now_ms - s_calibration_started_ms) >= CAR_LINE_CALIBRATION_MS)) {
    finish_calibration();
  }
}

static void finish_calibration(void) {
  size_t i;

  /* 每路动态范围都必须达到最小阈值，否则整组标定失败。 */
  /* 先假设成功，再逐通道检查动态范围。 */
  s_calibration.valid = true;
  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    if (((uint32_t)s_calibration.maximum[i] - s_calibration.minimum[i]) <
        CAR_LINE_CALIBRATION_MIN_SPAN) {
      /* 任一路信号变化不足，整组标定失败而不是局部使用。 */
      s_calibration.valid = false;
      break;
    }
  }
  s_calibration_state = s_calibration.valid ? LINE_CAL_SUCCEEDED : LINE_CAL_FAILED;
}

bool LineSensor_Compute(const uint16_t raw[CAR_LINE_CHANNEL_COUNT],
                        const LineCalibration *calibration,
                        uint32_t now_ms,
                        LineSensorSample *sample,
                        LineTrackingData *tracking) {
  int32_t weighted_sum = 0;
  uint32_t signal_sum = 0U;
  uint32_t active_count = 0U;
  size_t i;

  if ((raw == 0) || (calibration == 0) || (sample == 0) || (tracking == 0)) {
    return false;
  }

  memset(tracking, 0, sizeof(*tracking));
  tracking->timestamp_ms = now_ms;
  sample->timestamp_ms = now_ms;

  if (!calibration->valid) {
    /* 未完成标定时输出 INVALID，禁止循迹控制使用。 */
    tracking->state = LINE_STATE_INVALID;
    return false;
  }

  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    uint16_t normalized;
    sample->raw[i] = raw[i];
    normalized = normalize(raw[i], calibration->minimum[i], calibration->maximum[i],
                           calibration->dark_is_high);
    sample->normalized[i] = normalized;
    /* signal_sum 用于判断丢线，weighted_sum 用于计算线的位置。 */
    signal_sum += normalized;
    weighted_sum += (int32_t)normalized * k_weights[i];
    if (normalized >= CAR_LINE_ACTIVE_THRESHOLD) {
      tracking->active_mask |= (uint8_t)(1U << i);
      ++active_count;
    }
  }

  tracking->confidence = (uint16_t)((signal_sum * 1000U) /
                                    (CAR_LINE_CHANNEL_COUNT * 1000U));
  if (signal_sum < CAR_LINE_MIN_SIGNAL_SUM) {
    /* 所有通道总信号过低，认为传感器没有看到有效黑线。 */
    tracking->state = LINE_STATE_LOST;
    return true;
  }

  /* 加权质心给出线相对传感器阵列中心的位置。 */
  tracking->position = (int16_t)(weighted_sum / (int32_t)signal_sum);
  tracking->error = (int16_t)(-tracking->position);
  /* 全通道激活作为交叉线候选，其余有效情况为普通循迹。 */
  tracking->state = (active_count == CAR_LINE_CHANNEL_COUNT)
                        ? LINE_STATE_INTERSECTION
                        : LINE_STATE_NORMAL;
  return true;
}

void LineSensor_FeedRaw(const uint16_t raw[CAR_LINE_CHANNEL_COUNT], uint32_t now_ms) {
  size_t i;

  if (raw == 0) {
    return;
  }

  if (s_calibration_state == LINE_CAL_CAPTURING) {
    /* 标定阶段只更新极值，不提前输出成功标志。 */
    for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
      if (raw[i] < s_calibration.minimum[i]) {
        s_calibration.minimum[i] = raw[i];
      }
      if (raw[i] > s_calibration.maximum[i]) {
        s_calibration.maximum[i] = raw[i];
      }
    }
    LineSensor_Service(now_ms);
  }

  (void)LineSensor_Compute(raw, &s_calibration, now_ms, &s_sample, &s_tracking);
}

bool LineSensor_IsCalibrated(void) {
  return s_calibration.valid;
}

LineCalibrationState LineSensor_GetCalibrationState(void) {
  return s_calibration_state;
}

uint32_t LineSensor_GetCalibrationElapsedMs(uint32_t now_ms) {
  if (s_calibration_state != LINE_CAL_CAPTURING) {
    return 0U;
  }
  return (uint32_t)(now_ms - s_calibration_started_ms);
}

void LineSensor_GetSample(LineSensorSample *sample) {
  if (sample != 0) {
    *sample = s_sample;
  }
}

void LineSensor_GetTracking(LineTrackingData *tracking) {
  if (tracking != 0) {
    *tracking = s_tracking;
  }
}

const LineCalibration *LineSensor_GetCalibration(void) {
  return &s_calibration;
}
