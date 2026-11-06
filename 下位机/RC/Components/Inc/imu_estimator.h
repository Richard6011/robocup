/* IMU 校准、姿态估计和纯惯性调试积分接口。 */
#ifndef IMU_ESTIMATOR_H
#define IMU_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"
#include "icm42688.h"

/* 初始化校准窗口；启动后应保持小车静止约 2 秒。 */
void ImuEstimator_Init(uint64_t now_us);
/* 输入一组 SI 单位 IMU 数据，更新姿态和调试积分。 */
void ImuEstimator_Feed(const ImuSample *sample, uint64_t now_us);
/* 标记 IMU 通信是否可用；失效时里程计退化为编码器模式。 */
void ImuEstimator_SetAvailable(bool available);
/* 轮速静止时执行零速更新，抑制纯惯性积分漂移。 */
void ImuEstimator_SetWheelStationary(bool stationary, uint64_t now_us);
/* 只清除纯惯性调试积分，不影响编码器权威里程计。 */
void ImuEstimator_ResetIntegration(void);
ImuState ImuEstimator_GetState(void);
ImuDebugState ImuEstimator_GetDebug(void);
bool ImuEstimator_IsCalibrated(void);

#endif
