#include "line_adc_bsp.h"

#include <stddef.h>

#if defined(__GNUC__)
__attribute__((section(".dma_buffer"), aligned(32)))
#endif
uint16_t g_line_adc_dma_buffer[CAR_LINE_DMA_SAMPLE_COUNT];

bool LineAdcBsp_Start(void) {
#if CAR_HW_LINE_ADC_BOUND
  /* Bind HAL_ADC_Start_DMA and the 1 kHz trigger timer after pins are supplied. */
  return true;
#else
  return false;
#endif
}

void LineAdcBsp_Stop(void) {
}

bool LineAdcBsp_CopyHalfAveraged(bool second_half,
                                uint16_t raw[CAR_LINE_CHANNEL_COUNT]) {
  uint32_t sums[CAR_LINE_CHANNEL_COUNT] = {0U};
  const uint16_t *source;
  size_t scan;
  size_t channel;

  if (raw == 0) {
    return false;
  }

  source = &g_line_adc_dma_buffer[second_half ? (CAR_LINE_DMA_SAMPLE_COUNT / 2U) : 0U];

  for (scan = 0U; scan < (CAR_LINE_DMA_SCAN_COUNT / 2U); ++scan) {
    for (channel = 0U; channel < CAR_LINE_CHANNEL_COUNT; ++channel) {
      sums[channel] += source[(scan * CAR_LINE_CHANNEL_COUNT) + channel];
    }
  }
  for (channel = 0U; channel < CAR_LINE_CHANNEL_COUNT; ++channel) {
    raw[channel] = (uint16_t)(sums[channel] / (CAR_LINE_DMA_SCAN_COUNT / 2U));
  }
  return true;
}
