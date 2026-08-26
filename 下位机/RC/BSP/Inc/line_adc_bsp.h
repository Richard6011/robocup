#ifndef LINE_ADC_BSP_H
#define LINE_ADC_BSP_H

#include <stdbool.h>
#include <stdint.h>

#include "car_config.h"

extern uint16_t g_line_adc_dma_buffer[CAR_LINE_DMA_SAMPLE_COUNT];

bool LineAdcBsp_Start(void);
void LineAdcBsp_Stop(void);
bool LineAdcBsp_CopyHalfAveraged(bool second_half,
                                uint16_t raw[CAR_LINE_CHANNEL_COUNT]);

#endif
