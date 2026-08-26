#include "line_sensor.h"

#include <limits.h>
#include <string.h>

static const int16_t k_weights[CAR_LINE_CHANNEL_COUNT] = {
    -3500, -2500, -1500, -500, 500, 1500, 2500, 3500};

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

  if (maximum <= minimum) {
    return 0U;
  }
  if (raw < minimum) {
    raw = minimum;
  } else if (raw > maximum) {
    raw = maximum;
  }
  span = (uint32_t)maximum - minimum;
  value = (((uint32_t)raw - minimum) * 1000U) / span;
  if (!dark_is_high) {
    value = 1000U - value;
  }
  return (uint16_t)value;
}

void LineSensor_Init(bool dark_is_high) {
  size_t i;

  memset(&s_calibration, 0, sizeof(s_calibration));
  memset(&s_sample, 0, sizeof(s_sample));
  memset(&s_tracking, 0, sizeof(s_tracking));
  s_calibration.dark_is_high = dark_is_high;
  s_calibration_state = LINE_CAL_IDLE;
  s_tracking.state = LINE_STATE_INVALID;
  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    s_calibration.minimum[i] = UINT16_MAX;
  }
}

void LineSensor_StartCalibration(uint32_t now_ms) {
  size_t i;

  s_calibration.valid = false;
  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    s_calibration.minimum[i] = UINT16_MAX;
    s_calibration.maximum[i] = 0U;
  }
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

  s_calibration.valid = true;
  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    if (((uint32_t)s_calibration.maximum[i] - s_calibration.minimum[i]) <
        CAR_LINE_CALIBRATION_MIN_SPAN) {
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
    tracking->state = LINE_STATE_INVALID;
    return false;
  }

  for (i = 0U; i < CAR_LINE_CHANNEL_COUNT; ++i) {
    uint16_t normalized;
    sample->raw[i] = raw[i];
    normalized = normalize(raw[i], calibration->minimum[i], calibration->maximum[i],
                           calibration->dark_is_high);
    sample->normalized[i] = normalized;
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
    tracking->state = LINE_STATE_LOST;
    return true;
  }

  tracking->position = (int16_t)(weighted_sum / (int32_t)signal_sum);
  tracking->error = (int16_t)(-tracking->position);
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
