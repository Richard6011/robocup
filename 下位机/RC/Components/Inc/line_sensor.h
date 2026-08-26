#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#include "car_config.h"

typedef struct {
  uint16_t raw[CAR_LINE_CHANNEL_COUNT];
  uint16_t normalized[CAR_LINE_CHANNEL_COUNT];
  uint32_t timestamp_ms;
} LineSensorSample;

typedef enum {
  LINE_STATE_INVALID = 0,
  LINE_STATE_LOST,
  LINE_STATE_NORMAL,
  LINE_STATE_INTERSECTION
} LineState;

typedef struct {
  int16_t position;
  int16_t error;
  uint16_t confidence;
  uint8_t active_mask;
  LineState state;
  uint32_t timestamp_ms;
} LineTrackingData;

typedef enum {
  LINE_CAL_IDLE = 0,
  LINE_CAL_CAPTURING,
  LINE_CAL_SUCCEEDED,
  LINE_CAL_FAILED,
  LINE_CAL_CANCELLED
} LineCalibrationState;

typedef struct {
  uint16_t minimum[CAR_LINE_CHANNEL_COUNT];
  uint16_t maximum[CAR_LINE_CHANNEL_COUNT];
  bool dark_is_high;
  bool valid;
} LineCalibration;

void LineSensor_Init(bool dark_is_high);
void LineSensor_StartCalibration(uint32_t now_ms);
void LineSensor_CancelCalibration(void);
void LineSensor_Service(uint32_t now_ms);
void LineSensor_FeedRaw(const uint16_t raw[CAR_LINE_CHANNEL_COUNT], uint32_t now_ms);
bool LineSensor_IsCalibrated(void);
LineCalibrationState LineSensor_GetCalibrationState(void);
uint32_t LineSensor_GetCalibrationElapsedMs(uint32_t now_ms);
void LineSensor_GetSample(LineSensorSample *sample);
void LineSensor_GetTracking(LineTrackingData *tracking);
const LineCalibration *LineSensor_GetCalibration(void);

/* Pure calculation entry point used by target code and host-side tests. */
bool LineSensor_Compute(const uint16_t raw[CAR_LINE_CHANNEL_COUNT],
                        const LineCalibration *calibration,
                        uint32_t now_ms,
                        LineSensorSample *sample,
                        LineTrackingData *tracking);

#endif
