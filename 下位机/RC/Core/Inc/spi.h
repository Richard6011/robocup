/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi.h
  * @brief   SPI peripheral declarations.
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __SPI_H__
#define __SPI_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern SPI_HandleTypeDef hspi4;

/* PE12/PE13/PE14 上的 SPI4，供 ICM42688 专用。 */
void MX_SPI4_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __SPI_H__ */
