/* 8 路 ADC 循迹算法接口；当前 ROS 模式保留算法但停用运行任务。 */
#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#include "car_config.h"

typedef struct {
  uint16_t raw[CAR_LINE_CHANNEL_COUNT];          /* ADC 原始值。 */
  uint16_t normalized[CAR_LINE_CHANNEL_COUNT];  /* 标定后 0~1000。 */
  uint32_t timestamp_ms;                         /* 样本采集时间。 */
} LineSensorSample;

typedef enum {
  LINE_STATE_INVALID = 0,
  LINE_STATE_LOST,
  LINE_STATE_NORMAL,
  LINE_STATE_INTERSECTION
} LineState;

typedef struct {
  int16_t position;       /* 加权质心位置，范围约 -3500~3500。 */
  int16_t error;          /* 目标位置 0 减 position。 */
  uint16_t confidence;    /* 有效信号强度，0~1000。 */
  uint8_t active_mask;    /* 各通道超过阈值时对应位置 1。 */
  LineState state;        /* 丢线、正常或交叉线状态。 */
  uint32_t timestamp_ms;  /* 算法输出时间。 */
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

/* 设置黑线对应的 ADC 极性并清除掉电失效的标定结果。 */
void LineSensor_Init(bool dark_is_high);
/* 开始记录一段黑线/背景运动数据，结果只保存在 RAM。 */
void LineSensor_StartCalibration(uint32_t now_ms);
/* 中止当前标定并使标定结果失效。 */
void LineSensor_CancelCalibration(void);
/* 检查标定时间是否结束并生成结果。 */
void LineSensor_Service(uint32_t now_ms);
/* 输入一组 ADC 数据，同时更新标定统计和循迹输出。 */
void LineSensor_FeedRaw(const uint16_t raw[CAR_LINE_CHANNEL_COUNT], uint32_t now_ms);
bool LineSensor_IsCalibrated(void);
LineCalibrationState LineSensor_GetCalibrationState(void);
uint32_t LineSensor_GetCalibrationElapsedMs(uint32_t now_ms);
void LineSensor_GetSample(LineSensorSample *sample);
void LineSensor_GetTracking(LineTrackingData *tracking);
const LineCalibration *LineSensor_GetCalibration(void);

/* 纯计算入口，可在主控代码和主机单元测试中复用。 */
bool LineSensor_Compute(const uint16_t raw[CAR_LINE_CHANNEL_COUNT],
                        const LineCalibration *calibration,
                        uint32_t now_ms,
                        LineSensorSample *sample,
                        LineTrackingData *tracking);

#endif
