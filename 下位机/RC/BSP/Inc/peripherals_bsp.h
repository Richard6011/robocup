#ifndef PERIPHERALS_BSP_H
#define PERIPHERALS_BSP_H

#include <stdbool.h>

#include "encoder.h"
#include "icm42688.h"
#include "motor.h"
#include "ssd1306.h"

const MotorBackend *PeripheralsBsp_MotorBackend(void);
const EncoderBackend *PeripheralsBsp_EncoderBackend(void);
const Icm42688Bus *PeripheralsBsp_ImuBus(void);
const Ssd1306Bus *PeripheralsBsp_DisplayBus(void);

#endif
