#ifndef IMU_ESTIMATOR_H
#define IMU_ESTIMATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "car_types.h"
#include "icm42688.h"

void ImuEstimator_Init(uint64_t now_us);
void ImuEstimator_Feed(const ImuSample *sample, uint64_t now_us);
void ImuEstimator_SetAvailable(bool available);
void ImuEstimator_SetWheelStationary(bool stationary, uint64_t now_us);
void ImuEstimator_ResetIntegration(void);
ImuState ImuEstimator_GetState(void);
ImuDebugState ImuEstimator_GetDebug(void);
bool ImuEstimator_IsCalibrated(void);

#endif
