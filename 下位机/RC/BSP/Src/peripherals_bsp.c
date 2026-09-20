#include "peripherals_bsp.h"

#include <limits.h>

#include "FreeRTOS.h"
#include "at8236.h"
#include "i2c.h"
#include "main.h"
#include "spi.h"
#include "task.h"
#include "tim.h"

/*
 * 所有 HAL 句柄和 GPIO 极性都集中在本文件。上层驱动只看到抽象总线，
 * 后续更换 SPI/I2C 实例时不需要修改 ICM42688 或 SSD1306 驱动。
 */
static uint32_t pwm_compare_from_permille(uint16_t permille);
static bool motor_set_inputs(At8236Channel channel, uint16_t in1_permille,
                             uint16_t in2_permille);
static void motor_begin_update(void);
static void motor_end_update(void);
static bool encoder_read_counts(int32_t *left, int32_t *right);
static bool imu_select(bool active);
static bool imu_transfer(const uint8_t *tx, uint8_t *rx, size_t length,
                         uint32_t timeout_ms);
static bool imu_set_high_speed(bool high_speed);
static void peripheral_delay_ms(uint32_t delay_ms);
static bool display_write(uint8_t address, const uint8_t *data, size_t length,
                          uint32_t timeout_ms);
static bool display_is_ready(uint8_t address, uint32_t trials,
                             uint32_t timeout_ms);

static bool s_motor_update_locked;

const MotorBackend *PeripheralsBsp_MotorBackend(void) {
  static const At8236Io io = {
      .set_inputs = motor_set_inputs,
      .set_enabled = 0, /* AT8236没有独立EN；IN1/IN2全低即安全关闭。 */
      .begin_update = motor_begin_update,
      .end_update = motor_end_update,
  };
  static bool attempted;
  static bool ready;

  if (!attempted) {
    attempted = true;
    /* 在打开TIM1主输出前显式把四个比较值清零。 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0U);
    ready = (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) == HAL_OK) &&
            (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) == HAL_OK) &&
            (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) == HAL_OK) &&
            (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) == HAL_OK) &&
            AT8236_Init(&io, AT8236_STOP_COAST);
    if (!ready) {
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0U);
      (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
      (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
      (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
      (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_4);
    }
  }
  return ready ? AT8236_GetMotorBackend() : 0;
}

static bool s_encoder_started;
static EncoderCounter16 s_right_counter;

const EncoderBackend *PeripheralsBsp_EncoderBackend(void) {
  static const EncoderBackend backend = {.read_counts = encoder_read_counts};
  static bool attempted;

  if (!attempted) {
    attempted = true;
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    EncoderCounter16_Reset(&s_right_counter);
    s_encoder_started =
        (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) == HAL_OK) &&
        (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) == HAL_OK);
    if (!s_encoder_started) {
      (void)HAL_TIM_Encoder_Stop(&htim2, TIM_CHANNEL_ALL);
      (void)HAL_TIM_Encoder_Stop(&htim3, TIM_CHANNEL_ALL);
    }
  }
  return s_encoder_started ? &backend : 0;
}

const Icm42688Bus *PeripheralsBsp_ImuBus(void) {
  static const Icm42688Bus bus = {
      imu_select,
      imu_transfer,
      imu_set_high_speed,
      peripheral_delay_ms};
  return &bus;
}

const Ssd1306Bus *PeripheralsBsp_DisplayBus(void) {
  static const Ssd1306Bus bus = {
      display_write,
      display_is_ready,
      peripheral_delay_ms,
      0x3CU};
  return &bus;
}

static uint32_t pwm_compare_from_permille(uint16_t permille) {
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1UL;
  if (permille > 1000U) permille = 1000U;
  /* CCR=ARR+1表示整个PWM周期保持高电平，精确覆盖1000‰端点。 */
  return (period * (uint32_t)permille) / 1000UL;
}

static bool motor_set_inputs(At8236Channel channel, uint16_t in1_permille,
                             uint16_t in2_permille) {
  uint32_t in1 = pwm_compare_from_permille(in1_permille);
  uint32_t in2 = pwm_compare_from_permille(in2_permille);
  /* A组为左轮：PA10/PA11；B组为右轮：PA8/PA9。右轮电机安装方向与左轮相反，
   * 因此交换B组IN1/IN2，使抽象层的正方向都表示车辆前进。 */
  if (channel == AT8236_CHANNEL_LEFT) {
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, in1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, in2);
  } else if (channel == AT8236_CHANNEL_RIGHT) {
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, in2);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, in1);
  } else {
    return false;
  }
  return true;
}

static void motor_begin_update(void) {
  /*
   * AppTasks_Init在调度器启动前绑定后端；该阶段不能调用FreeRTOS临界区
   * API。运行期才屏蔽任务切换，以保证四个CCR作为一个控制快照更新。
   */
  s_motor_update_locked = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
  if (s_motor_update_locked) taskENTER_CRITICAL();
}

static void motor_end_update(void) {
  if (s_motor_update_locked) taskEXIT_CRITICAL();
  s_motor_update_locked = false;
}

static bool encoder_read_counts(int32_t *left, int32_t *right) {
  uint16_t current_right;
  if (!s_encoder_started || (left == 0) || (right == 0)) return false;

  /* TIM2是32位计数器，可直接按有符号模数提供给通用编码器层。 */
  *left = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);

  /*
   * TIM3只有16位。每10ms读取一次，并用16位模减法取得增量后累加到
   * 32位软件计数器；前提是单周期绝对增量小于32768个x4计数。
   */
  current_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  *right = EncoderCounter16_Update(&s_right_counter, current_right);
  return true;
}

static bool imu_select(bool active) {
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin,
                    active ? GPIO_PIN_RESET : GPIO_PIN_SET);
  return true;
}

static bool imu_transfer(const uint8_t *tx, uint8_t *rx, size_t length,
                         uint32_t timeout_ms) {
  if ((tx == 0) || (rx == 0) || (length == 0U) || (length > UINT16_MAX)) {
    return false;
  }
  return HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx,
                                 (uint16_t)length, timeout_ms) == HAL_OK;
}

static bool imu_set_high_speed(bool high_speed) {
  /* SPI1=480 MHz：/256=1.875 MHz，/64=7.5 MHz。 */
  if (HAL_SPI_GetState(&hspi1) == HAL_SPI_STATE_BUSY) return false;
  hspi1.Init.BaudRatePrescaler = high_speed ? SPI_BAUDRATEPRESCALER_64
                                            : SPI_BAUDRATEPRESCALER_256;
  return HAL_SPI_Init(&hspi1) == HAL_OK;
}

static void peripheral_delay_ms(uint32_t delay_ms) {
  HAL_Delay(delay_ms);
}

static bool display_write(uint8_t address, const uint8_t *data, size_t length,
                          uint32_t timeout_ms) {
  if ((data == 0) || (length == 0U) || (length > UINT16_MAX)) return false;
  /* HAL 使用左移一位后的 8 位地址，驱动层始终保留 7 位地址语义。 */
  return HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)address << 1U,
                                 (uint8_t *)data, (uint16_t)length,
                                 timeout_ms) == HAL_OK;
}

static bool display_is_ready(uint8_t address, uint32_t trials,
                             uint32_t timeout_ms) {
  return HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)address << 1U,
                               trials, timeout_ms) == HAL_OK;
}
