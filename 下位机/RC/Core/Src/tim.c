/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   Motor PWM and wheel encoder timer configuration.
  ******************************************************************************
  */
/* USER CODE END Header */
#include "tim.h"

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/*
 * APB2 timer clock is 240 MHz. ARR=11999 therefore gives:
 *   240 MHz / (11999 + 1) = 20 kHz.
 * Four channels share one counter, so all AT8236 inputs update on the same
 * timer boundary and cannot drift relative to one another.
 */
void MX_TIM1_Init(void)
{
  TIM_MasterConfigTypeDef master = {0};
  TIM_OC_InitTypeDef pwm = {0};
  TIM_BreakDeadTimeConfigTypeDef break_dead_time = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 11999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

  master.MasterOutputTrigger = TIM_TRGO_RESET;
  master.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &master) != HAL_OK)
    Error_Handler();

  /* PWM mode 1 and active-high polarity map CCR=0 to a guaranteed low input. */
  pwm.OCMode = TIM_OCMODE_PWM1;
  pwm.Pulse = 0;
  pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
  pwm.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  pwm.OCFastMode = TIM_OCFAST_DISABLE;
  pwm.OCIdleState = TIM_OCIDLESTATE_RESET;
  pwm.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_1) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_2) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_3) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_4) != HAL_OK)
    Error_Handler();

  /* AT8236 already contains bridge dead-time; complementary outputs are unused. */
  break_dead_time.OffStateRunMode = TIM_OSSR_DISABLE;
  break_dead_time.OffStateIDLEMode = TIM_OSSI_DISABLE;
  break_dead_time.LockLevel = TIM_LOCKLEVEL_OFF;
  break_dead_time.DeadTime = 0;
  break_dead_time.BreakState = TIM_BREAK_DISABLE;
  break_dead_time.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  break_dead_time.BreakFilter = 0;
  break_dead_time.Break2State = TIM_BREAK2_DISABLE;
  break_dead_time.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  break_dead_time.Break2Filter = 0;
  break_dead_time.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &break_dead_time) != HAL_OK)
    Error_Handler();

  HAL_TIM_MspPostInit(&htim1);
}

static void init_encoder_timer(TIM_HandleTypeDef *timer, TIM_TypeDef *instance,
                               uint32_t period)
{
  TIM_Encoder_InitTypeDef encoder = {0};
  TIM_MasterConfigTypeDef master = {0};

  timer->Instance = instance;
  timer->Init.Prescaler = 0;
  timer->Init.CounterMode = TIM_COUNTERMODE_UP;
  timer->Init.Period = period;
  timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  /*
   * TI12 counts both A/B phases and both edges (x4 decoding). Filter 0xF
   * rejects very short motor-switching glitches while remaining far faster
   * than the expected mechanical encoder edge rate.
   */
  encoder.EncoderMode = TIM_ENCODERMODE_TI12;
  encoder.IC1Polarity = TIM_ICPOLARITY_RISING;
  encoder.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  encoder.IC1Prescaler = TIM_ICPSC_DIV1;
  encoder.IC1Filter = 0x0F;
  encoder.IC2Polarity = TIM_ICPOLARITY_RISING;
  encoder.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  encoder.IC2Prescaler = TIM_ICPSC_DIV1;
  encoder.IC2Filter = 0x0F;
  if (HAL_TIM_Encoder_Init(timer, &encoder) != HAL_OK) Error_Handler();

  master.MasterOutputTrigger = TIM_TRGO_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(timer, &master) != HAL_OK)
    Error_Handler();
}

void MX_TIM2_Init(void)
{
  /* TIM2 is 32-bit, so the left encoder can use its full hardware range. */
  init_encoder_timer(&htim2, TIM2, 0xFFFFFFFFUL);
}

void MX_TIM3_Init(void)
{
  /* TIM3 is 16-bit; the BSP extends it to a continuous signed 32-bit count. */
  init_encoder_timer(&htim3, TIM3, 0xFFFFUL);
}
