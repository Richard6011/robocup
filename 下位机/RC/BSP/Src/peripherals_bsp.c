#include "peripherals_bsp.h"

/*
 * These factories deliberately return NULL until the remaining board pin map is
 * known. Binding a backend is the only place that should touch the future HAL
 * ADC/SPI/I2C/UART/TIM handles, keeping application code independent of CubeMX.
 */
const MotorBackend *PeripheralsBsp_MotorBackend(void) {
  return 0;
}

const EncoderBackend *PeripheralsBsp_EncoderBackend(void) {
  return 0;
}

const Icm42688Bus *PeripheralsBsp_ImuBus(void) {
  return 0;
}

const Ssd1306Bus *PeripheralsBsp_DisplayBus(void) {
  return 0;
}
