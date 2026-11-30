/*
 * FreeRTOS 任务集合。
 * 高优先级路径只负责故障和控制，串口解析、显示和调试上报均不能
 * 阻塞控制任务；任务之间通过队列、互斥锁和线程通知交换数据。
 */
#include "app_tasks.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "board.h"
#include "car_app.h"
#include "car_config.h"
#include "cmsis_os2.h"
#include "encoder.h"
#include "fault_manager.h"
#include "icm42688.h"
#include "imu_estimator.h"
#include "key_debounce.h"
#include "main.h"
#include "monotonic_time.h"
#include "motor.h"
#include "motor_control.h"
#include "odometry_estimator.h"
#include "peripherals_bsp.h"
#include "remote_control.h"
#include "rfid_task.h"
#include "ros_link.h"
#include "ros_uart_bsp.h"
#include "ssd1306.h"
#include "task.h"

#define ROS_RX_FLAG (1UL << 0)
#define ROS_TX_FLAG (1UL << 1)
#define IMU_DATA_READY_FLAG (1UL << 0)

typedef struct {
  FaultCode code;
  uint32_t detail;
  uint32_t timestamp_ms;
} FaultEvent;

static osMessageQueueId_t s_key_queue;
static osMessageQueueId_t s_fault_queue;
static osMutexId_t s_app_mutex;
static osThreadId_t s_comm_rx_task;
static osThreadId_t s_comm_tx_task;
static osThreadId_t s_imu_task;
static volatile bool s_fault_queue_overflow;
static volatile bool s_emergency_stop;
static volatile uint8_t s_motor_test_enabled;
static volatile uint16_t s_motor_test_pwm = 400U;
void FaultTask(void *argument);
void ControlTask(void *argument);
void SupervisorTask(void *argument);
void CommRxTask(void *argument);
void ImuTask(void *argument);
void KeyTask(void *argument);
void DisplayTask(void *argument);
void CommTxTask(void *argument);
void RfidTask(void *argument);

static uint32_t now_ms(void);
static uint64_t now_us(void);
static bool lock_app(void);
static bool try_lock_app(void);
static void unlock_app(void);
static void format_signed_fixed_2(char output[7], float value);
static uint8_t motor_test_step(WheelSpeed *measured);

void AppTasks_ReportFault(FaultCode code, uint32_t detail) {
  /* 故障上报同时触发硬件急停，避免等待 FaultTask 调度。 */
  FaultEvent event = {code, detail, now_ms()};
  /* 先置急停标志并执行硬件急停，再尝试投递详细故障事件。 */
  s_emergency_stop = true;
  s_motor_test_enabled = 0U;
  Motor_EmergencyStop();
  if ((s_fault_queue == 0) ||
      (osMessageQueuePut(s_fault_queue, &event, 0U, 0U) != osOK))
    s_fault_queue_overflow = true;
}

void FaultTask(void *argument) {
  /* 故障任务集中处理锁存、记录和状态切换；急停已在上报入口先执行。 */
  FaultEvent event;
  (void)argument;
  for (;;) {
    if (s_fault_queue_overflow) {
      /* 队列溢出本身也是故障，不能静默丢失。 */
      s_fault_queue_overflow = false;
      event.code = FAULT_QUEUE_OVERFLOW;
      event.detail = 0U;
      event.timestamp_ms = now_ms();
      if (lock_app()) {
        CarApp_EnterFault(event.code, event.timestamp_ms, event.detail);
        unlock_app();
      } else s_fault_queue_overflow = true;
    }
    /* 使用有限等待，保证任务仍可周期性处理队列溢出标志。 */
    if (osMessageQueueGet(s_fault_queue, &event, 0, 50U) == osOK) {
      if (lock_app()) {
        CarApp_EnterFault(event.code, event.timestamp_ms, event.detail);
        unlock_app();
      } else AppTasks_ReportFault(event.code, event.detail);
    }
  }
}

void ControlTask(void *argument) {
  /* 10 ms 绝对周期：编码器、速度 PID、里程计和 PWM 都在此完成。 */
  uint32_t next = now_ms();
  uint32_t left_stall_ms = 0U, right_stall_ms = 0U;
  uint8_t timing_failure_count = 0U;
  uint8_t encoder_failure_count = 0U;
  bool timing_fault_reported = false;
  bool encoder_fault_reported = false;
  (void)argument;
  for (;;) {
    /* started 用于检测本次控制执行是否已经超过一个周期。 */
    uint32_t started = now_ms();
    bool control_ok = true;
    bool control_sampled = false;
    bool timing_failed =
        (uint32_t)(started - next) > CAR_CONTROL_PERIOD_MS;
    uint32_t timing_detail = timing_failed ? (uint32_t)(started - next) : 0U;
    WheelSpeed target = {0.0F, 0.0F};
    WheelSpeed measured = {0.0F, 0.0F};
    if (s_emergency_stop) {
      /* 任何未清除的急停标志都优先于正常控制输出。 */
      Motor_StopSafe();
      timing_failure_count = 0U;
      encoder_failure_count = 0U;
      timing_fault_reported = false;
      encoder_fault_reported = false;
    } else if (try_lock_app()) {
      float left_m, right_m;
      int64_t left_ticks, right_ticks;
      ImuState imu;
      WheelSpeed motion_target;
      imu = ImuEstimator_GetState();
      if (s_motor_test_enabled != 0U) {
        control_ok = motor_test_step(&measured);
        control_sampled = control_ok;
      } else {
        if (MotionController_IsActive()) {
          if (MotionController_Update(
                  (float)CAR_CONTROL_PERIOD_MS / 1000.0F, &imu,
                  OdometryEstimator_Get().path_length_m, &motion_target)) {
            MotorControl_SetTarget(motion_target);
          } else {
            MotionController_Stop();
            MotorControl_Stop();
          }
        }
        control_ok = MotorControl_Step((float)CAR_CONTROL_PERIOD_MS / 1000.0F);
        measured = MotorControl_GetMeasured();
        control_sampled = control_ok;
      }
      target = MotorControl_GetTarget();
      if (control_sampled) {
        Encoder_GetDistance(&left_m, &right_m);
        Encoder_GetCounts(&left_ticks, &right_ticks);
        OdometryEstimator_Update(left_m, right_m, measured, left_ticks, right_ticks,
                                 (imu.status_flags & IMU_STATUS_VALID) != 0U,
                                 imu.gyro_radps[2],
                                 (float)CAR_CONTROL_PERIOD_MS / 1000.0F);
        ImuEstimator_SetWheelStationary(fabsf(measured.left_mps) < 0.01F &&
                                             fabsf(measured.right_mps) < 0.01F,
                                         now_us());
      }
      unlock_app();
    } else {
      /* 其他任务短暂持锁时跳过本周期并沿用旧PWM；连续失败才升级。 */
      timing_failed = true;
      timing_detail = CAR_CONTROL_PERIOD_MS;
    }
#if CAR_HW_ENCODER_BOUND
    if (!control_ok) {
      if (encoder_failure_count < CAR_CONTROL_FAILURE_LIMIT)
        ++encoder_failure_count;
      if ((encoder_failure_count >= CAR_CONTROL_FAILURE_LIMIT) &&
          !encoder_fault_reported) {
        AppTasks_ReportFault(FAULT_ENCODER_LEFT, encoder_failure_count);
        encoder_fault_reported = true;
      }
    } else if (control_sampled) {
      encoder_failure_count = 0U;
      encoder_fault_reported = false;
    }
    /* 目标明显非零而反馈长期接近零，判定可能堵转或编码器失效。 */
    if (control_sampled) {
      left_stall_ms =
          (fabsf(target.left_mps) > 0.10F && fabsf(measured.left_mps) < 0.01F)
              ? left_stall_ms + CAR_CONTROL_PERIOD_MS
              : 0U;
      right_stall_ms =
          (fabsf(target.right_mps) > 0.10F && fabsf(measured.right_mps) < 0.01F)
              ? right_stall_ms + CAR_CONTROL_PERIOD_MS
              : 0U;
      if ((left_stall_ms >= 500U) || (right_stall_ms >= 500U)) {
        AppTasks_ReportFault(FAULT_MOTOR_STALL,
                             (left_stall_ms >= 500U ? 1U : 0U) |
                             (right_stall_ms >= 500U ? 2U : 0U));
        left_stall_ms = right_stall_ms = 0U;
      }
    }
#else
    (void)control_ok; (void)target; (void)measured;
    (void)left_stall_ms; (void)right_stall_ms;
#endif
    if (!s_emergency_stop &&
        ((uint32_t)(now_ms() - started) > CAR_CONTROL_PERIOD_MS)) {
      timing_failed = true;
      timing_detail = now_ms() - started;
    }
    if (s_emergency_stop) {
      timing_failure_count = 0U;
      timing_fault_reported = false;
    } else if (timing_failed) {
      if (timing_failure_count < CAR_CONTROL_FAILURE_LIMIT)
        ++timing_failure_count;
      if ((timing_failure_count >= CAR_CONTROL_FAILURE_LIMIT) &&
          !timing_fault_reported) {
        AppTasks_ReportFault(FAULT_CONTROL_OVERRUN, timing_detail);
        timing_fault_reported = true;
      }
    } else {
      timing_failure_count = 0U;
      timing_fault_reported = false;
    }
    /* 使用绝对下一次唤醒时间，避免任务运行时间造成周期漂移。 */
    next += CAR_CONTROL_PERIOD_MS;
    (void)osDelayUntil(next);
  }
}

void SupervisorTask(void *argument) {
  /* 处理按键和可恢复急停，周期为 10 ms。 */
  KeyEvent event;
  uint32_t next = now_ms();
  uint8_t lock_failure_count = 0U;
  bool lock_fault_reported = false;
  (void)argument;
  for (;;) {
    next += CAR_SUPERVISOR_PERIOD_MS;
    if (try_lock_app()) {
      lock_failure_count = 0U;
      lock_fault_reported = false;
      /* 先处理按键，确保 K2 停止优先。 */
      while (osMessageQueueGet(s_key_queue, &event, 0, 0U) == osOK)
        CarApp_HandleKey(&event, now_us());
      CarApp_Service(now_us());
      if ((CarApp_GetState() != REMOTE_FAULT) && !FaultManager_IsActive() &&
          (osMessageQueueGetCount(s_fault_queue) == 0U) && !s_fault_queue_overflow &&
          s_emergency_stop) {
        s_emergency_stop = false;
        Motor_ClearEmergencyStop();
      }
      unlock_app();
    } else {
      if (lock_failure_count < CAR_CONTROL_FAILURE_LIMIT)
        ++lock_failure_count;
      if ((lock_failure_count >= CAR_CONTROL_FAILURE_LIMIT) &&
          !lock_fault_reported) {
        AppTasks_ReportFault(FAULT_CONTROL_OVERRUN, CAR_SUPERVISOR_PERIOD_MS);
        lock_fault_reported = true;
      }
    }
    (void)osDelayUntil(next);
  }
}

void CommRxTask(void *argument) {
  /* 从UART2中断环形缓冲取字节并交给原ROS协议解析器。 */
  uint8_t bytes[128];
  uint8_t rx_failure_count = 0U;
  uint32_t rx_failure_window_ms = 0U;
  bool rx_fault_reported = false;
  (void)argument;
  for (;;) {
    size_t length;
    /* 线程标志只表示“有新数据”，实际字节从环形缓冲读取。 */
    (void)osThreadFlagsWait(ROS_RX_FLAG, osFlagsWaitAny, 50U);
    for (;;) {
      uint8_t stream_reset = 0U;
      bool valid_frame = false;
      size_t i;
      /* 先获取协议状态锁再从环形缓冲取字节，锁竞争时数据仍留在缓冲中。 */
      if (!lock_app()) {
        (void)osDelay(1U);
        continue;
      }
      length = RosUartBsp_Read(bytes, sizeof(bytes), &stream_reset);
      if (stream_reset != 0U) {
        uint32_t current = now_ms();
        /* 丢弃半帧并继续寻帧；短时连续恢复失败才认为链路明显异常。 */
        RosLink_ResetRxFrame();
        if ((rx_failure_count == 0U) ||
            ((uint32_t)(current - rx_failure_window_ms) >
             CAR_UART_RX_FAILURE_WINDOW_MS)) {
          rx_failure_count = 1U;
          rx_failure_window_ms = current;
          rx_fault_reported = false;
        } else if (rx_failure_count < CAR_UART_RX_FAILURE_LIMIT) {
          ++rx_failure_count;
        }
        if ((rx_failure_count >= CAR_UART_RX_FAILURE_LIMIT) &&
            !rx_fault_reported) {
          /* 故障入口会立即执行硬件急停；CarApp状态由FaultTask持锁处理。 */
          AppTasks_ReportFault(FAULT_UART_RX_OVERFLOW,
                               RosUartBsp_RxOverflowCount());
          rx_fault_reported = true;
        }
      }
      if (length != 0U) {
        uint64_t received = now_us();
        /* 同一批数据使用同一接收时间，协议自身仍保持字节顺序。 */
        for (i = 0U; i < length; ++i)
          valid_frame = RosLink_ProcessByte(bytes[i], received) || valid_frame;
      }
      if (valid_frame) {
        /* 零星噪声字节不算恢复，至少收到一帧CRC正确的数据才清零计数。 */
        rx_failure_count = 0U;
        rx_failure_window_ms = 0U;
        rx_fault_reported = false;
      }
      unlock_app();
      if (length == 0U) break;
    }
  }
}

void ImuTask(void *argument) {
  /* INT1 唤醒后读取 IMU；中断缺失时仍以有限超时轮询，避免永久阻塞。 */
  ImuSample sample;
  uint32_t failure_count = 0U;
  bool initialized = false;
  (void)argument;
#if CAR_HW_IMU_BOUND
  initialized = ICM42688_Init(PeripheralsBsp_ImuBus());
  if (!initialized) ImuEstimator_SetAvailable(false);
#endif
  for (;;) {
#if CAR_HW_IMU_BOUND
    if (!initialized) {
      /* 外设稍后上电或接触恢复时允许自动重新建链。 */
      (void)osDelay(1000U);
      initialized = ICM42688_Init(PeripheralsBsp_ImuBus());
      if (!initialized) {
        ImuEstimator_SetAvailable(false);
        continue;
      }
      failure_count = 0U;
    }
    /* 200 Hz INT1 正常时约每 5 ms 唤醒；10 ms 超时后执行一次兜底读取。 */
    (void)osThreadFlagsWait(IMU_DATA_READY_FLAG, osFlagsWaitAny,
                            CAR_IMU_PERIOD_MS * 2U);
    if (!ICM42688_Read(&sample, now_ms())) {
      /* 连续读取失败只降低 IMU 状态，编码器里程计仍可继续运行。 */
      ++failure_count;
      if (failure_count >= 5U && lock_app()) {
        ImuEstimator_SetAvailable(false);
        unlock_app();
      }
      /* 持续失败约 100 ms 后重新执行软复位、WHO_AM_I 和寄存器配置。 */
      if (failure_count >= 20U) initialized = false;
    } else {
      failure_count = 0U;
      if (lock_app()) {
        ImuEstimator_Feed(&sample, now_us());
        ImuEstimator_SetAvailable(true);
        unlock_app();
      }
    }
#else
    (void)sample; (void)failure_count; (void)initialized;
    (void)osDelay(CAR_IMU_PERIOD_MS);
#endif
  }
}

void KeyTask(void *argument) {
  /* 10 ms 扫描按键；K2 在 ARMED 时先执行硬件急停，再投递状态事件。 */
  KeyDebouncer k1, k2;
  KeyEvent event;
  uint32_t next = now_ms();
  bool armed_stop_latched = false;
  (void)argument;
  KeyDebouncer_Init(&k1, Board_KeyK1Pressed(), next);
  KeyDebouncer_Init(&k2, Board_KeyK2Pressed(), next);
  for (;;) {
    bool k2_pressed;
    next += CAR_KEY_PERIOD_MS;
    k2_pressed = Board_KeyK2Pressed();
    /* 这里独立检测 K2 电平，确保在队列延迟前先触发急停。 */
    if (k2_pressed && !armed_stop_latched &&
        ((CarApp_GetState() == REMOTE_ARMED) || s_motor_test_enabled != 0U)) {
      armed_stop_latched = true;
      s_motor_test_enabled = 0U;
      s_emergency_stop = true;
      Motor_EmergencyStop();
      event.key = KEY_ID_K2;
      event.type = KEY_EVENT_SHORT_PRESS;
      event.timestamp_ms = now_ms();
      if (osMessageQueuePut(s_key_queue, &event, 0U, 0U) != osOK)
        AppTasks_ReportFault(FAULT_QUEUE_OVERFLOW, KEY_ID_K2);
    } else if (!k2_pressed) armed_stop_latched = false;
    if (KeyDebouncer_Update(&k1, KEY_ID_K1, Board_KeyK1Pressed(), now_ms(), &event) &&
        (osMessageQueuePut(s_key_queue, &event, 0U, 0U) != osOK))
      AppTasks_ReportFault(FAULT_QUEUE_OVERFLOW, KEY_ID_K1);
    if (KeyDebouncer_Update(&k2, KEY_ID_K2, k2_pressed, now_ms(), &event) &&
        (osMessageQueuePut(s_key_queue, &event, 0U, 0U) != osOK))
      AppTasks_ReportFault(FAULT_QUEUE_OVERFLOW, KEY_ID_K2);
    (void)osDelayUntil(next);
  }
}

void DisplayTask(void *argument) {
  /* OLED 刷新只能在本任务执行，避免 I2C 阻塞控制任务。 */
  CarAppSnapshot snapshot = {0};
  char value_text[7];
  uint32_t next = now_ms();
  uint32_t next_retry_ms = 0U;
  bool display_ready = false;
  (void)argument;
#if CAR_HW_OLED_BOUND
  display_ready = SSD1306_Init(PeripheralsBsp_DisplayBus());
#endif
  for (;;) {
    next += CAR_DISPLAY_PERIOD_MS;
#if CAR_HW_OLED_BOUND
    if (!display_ready) {
      /* OLED 不参与运动安全控制；断线后每秒尝试恢复，不阻塞其他任务。 */
      if ((int32_t)(now_ms() - next_retry_ms) >= 0) {
        display_ready = SSD1306_Init(PeripheralsBsp_DisplayBus());
        next_retry_ms = now_ms() + 1000U;
      }
      (void)osDelayUntil(next);
      continue;
    }
    if (lock_app()) { CarApp_GetSnapshot(&snapshot, now_us()); unlock_app(); }
    SSD1306_Clear();

    format_signed_fixed_2(value_text, snapshot.odometry.left_speed_mps);
    SSD1306_DrawString(0U, 0U, "L");
    SSD1306_DrawString(18U, 0U, value_text);
    SSD1306_DrawString(60U, 0U, "M/S");

    format_signed_fixed_2(value_text, snapshot.odometry.right_speed_mps);
    SSD1306_DrawString(0U, 10U, "R");
    SSD1306_DrawString(18U, 10U, value_text);
    SSD1306_DrawString(60U, 10U, "M/S");

    format_signed_fixed_2(value_text, snapshot.imu.gyro_radps[0]);
    SSD1306_DrawString(0U, 20U, "GX");
    SSD1306_DrawString(18U, 20U, value_text);
    SSD1306_DrawString(60U, 20U, "RAD/S");

    format_signed_fixed_2(value_text, snapshot.imu.gyro_radps[1]);
    SSD1306_DrawString(0U, 30U, "GY");
    SSD1306_DrawString(18U, 30U, value_text);
    SSD1306_DrawString(60U, 30U, "RAD/S");

    format_signed_fixed_2(value_text, snapshot.imu.gyro_radps[2]);
    SSD1306_DrawString(0U, 40U, "GZ");
    SSD1306_DrawString(18U, 40U, value_text);
    SSD1306_DrawString(60U, 40U, "RAD/S");

    format_signed_fixed_2(value_text, snapshot.imu.relative_yaw_rad);
    SSD1306_DrawString(0U, 50U, "YAW");
    SSD1306_DrawString(24U, 50U, value_text);
    SSD1306_DrawString(66U, 50U, "RAD");
    display_ready = SSD1306_Update();
#else
    (void)snapshot; (void)next_retry_ms; (void)display_ready;
#endif
    (void)osDelayUntil(next);
  }
}

void CommTxTask(void *argument) {
  /* 发送优先级：ACK/管理响应 > 状态 > 读卡 > 里程计 > IMU > 调试。
   * 故障码由 SYSTEM_STATUS 周期携带，避免维护独立事件帧。 */
  uint8_t encoded[UART_PROTOCOL_MAX_FRAME_SIZE];
  uint64_t last_status = 0U, last_rfid = 0U, last_odom = 0U, last_imu = 0U, last_debug = 0U;
  uint8_t retry_pending = 0U;
  size_t retry_length = 0U;
  (void)argument;
  for (;;) {
    CarAppSnapshot snapshot;
    uint64_t current = now_us();
    size_t length = 0U;
    bool built = false;
    if (RosUartBsp_TxBusy()) {
      /* 上一帧尚未发送完时不覆盖缓冲，等待 TX 完成通知。 */
      (void)osThreadFlagsWait(ROS_TX_FLAG, osFlagsWaitAny, 2U);
      continue;
    }
    if (retry_pending != 0U) {
      if (RosUartBsp_WriteAsync(encoded, retry_length)) retry_pending = 0U;
      else (void)osDelay(1U);
      continue;
    }
    if (!lock_app()) {
      /* 遥测不能长时间占用锁，获取失败时让出一个 tick。 */
      (void)osDelay(1U);
      continue;
    }
    CarApp_GetSnapshot(&snapshot, current);
    if (RosLink_BuildPending(current, encoded, sizeof(encoded), &length)) {
      built = true;
    } else if (current - last_status >= 100000ULL) {
      built = RosLink_BuildStatus(&snapshot, current, RosUartBsp_RxOverflowCount(),
                                  encoded, sizeof(encoded), &length);
      last_status = current;
    } else if (current - last_rfid >= 100000ULL) {
      built = RosLink_BuildRfidCard(current, encoded, sizeof(encoded), &length);
      last_rfid = current;
    } else if (current - last_odom >= 20000ULL) {
      built = RosLink_BuildOdometry(&snapshot, current, encoded, sizeof(encoded), &length);
      last_odom = current;
    } else if (current - last_imu >= 5000ULL) {
      built = RosLink_BuildImu(&snapshot, current, encoded, sizeof(encoded), &length);
      last_imu = current;
    } else if (current - last_debug >= 50000ULL) {
      built = RosLink_BuildImuDebug(&snapshot, current, encoded, sizeof(encoded), &length);
      last_debug = current;
    }
    unlock_app();
    if (built && !RosUartBsp_WriteAsync(encoded, length)) {
      /* ACK/完成通知已出队，启动发送失败时保留原帧重试。 */
      retry_pending = 1U;
      retry_length = length;
      (void)osDelay(1U);
    }
    else if (!built) (void)osDelay(1U);
  }
}

void AppTasks_RosUartRxEventFromISR(void) {
  if (s_comm_rx_task != 0) (void)osThreadFlagsSet(s_comm_rx_task, ROS_RX_FLAG);
}

void AppTasks_RosUartTxCompleteFromISR(void) {
  if (s_comm_tx_task != 0) (void)osThreadFlagsSet(s_comm_tx_task, ROS_TX_FLAG);
}

void AppTasks_ImuDataReadyFromISR(void) {
  if (s_imu_task != 0) (void)osThreadFlagsSet(s_imu_task, IMU_DATA_READY_FLAG);
}

void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin) {
  if (gpio_pin == IMU_INT1_Pin) AppTasks_ImuDataReadyFromISR();
}

void AppTasks_LineAdcHalfCompleteFromISR(void) {}
void AppTasks_LineAdcCompleteFromISR(void) {}

void AppTasks_Init(void) {
  static const osThreadAttr_t fault_attr = {"FaultTask", 0U, 0, 0U, 0, 1024U, osPriorityHigh, 0U, 0U};
  static const osThreadAttr_t control_attr = {"ControlTask", 0U, 0, 0U, 0, 1280U, osPriorityAboveNormal, 0U, 0U};
  static const osThreadAttr_t rx_attr = {"CommRxTask", 0U, 0, 0U, 0, 1280U, osPriorityNormal, 0U, 0U};
  static const osThreadAttr_t supervisor_attr = {"SupervisorTask", 0U, 0, 0U, 0, 1024U, osPriorityNormal, 0U, 0U};
  static const osThreadAttr_t imu_attr = {"ImuTask", 0U, 0, 0U, 0, 1280U, osPriorityNormal, 0U, 0U};
  static const osThreadAttr_t key_attr = {"KeyTask", 0U, 0, 0U, 0, 768U, osPriorityBelowNormal, 0U, 0U};
  static const osThreadAttr_t display_attr = {"DisplayTask", 0U, 0, 0U, 0, 1280U, osPriorityBelowNormal, 0U, 0U};
  static const osThreadAttr_t tx_attr = {"CommTxTask", 0U, 0, 0U, 0, 1536U, osPriorityLow, 0U, 0U};
  static const osThreadAttr_t rfid_attr = {"RfidTask", 0U, 0, 0U, 0, 1024U, osPriorityBelowNormal, 0U, 0U};
  static const MotorControlConfig motor_config = {
      1200.0F, 200.0F, 0.0F, 2700.0F, 800.0F, 0.0F, 1.0F,
      600.0F, 1000.0F, 0.8F, 0, 530.0F, 520.0F};
  uint32_t boot_id;

  Board_LedSet(false);
  s_emergency_stop = true;
  Motor_Init(PeripheralsBsp_MotorBackend());
  Encoder_Init(PeripheralsBsp_EncoderBackend(), &g_chassis_config);
  MotorControl_Init(&motor_config);
  s_key_queue = osMessageQueueNew(8U, sizeof(KeyEvent), 0);
  s_fault_queue = osMessageQueueNew(8U, sizeof(FaultEvent), 0);
  s_app_mutex = osMutexNew(0);
  if ((s_key_queue == 0) || (s_fault_queue == 0) || (s_app_mutex == 0)) {
    Motor_EmergencyStop(); return;
  }
  boot_id = *((const uint32_t *)(UID_BASE + 0U)) ^
            *((const uint32_t *)(UID_BASE + 4U)) ^
            *((const uint32_t *)(UID_BASE + 8U)) ^ (uint32_t)now_us();
  CarApp_Init(AppTasks_ReportFault, boot_id, now_us());
  RosLink_Init(boot_id);
  if (!RosUartBsp_Start()) { AppTasks_ReportFault(FAULT_UART_RX_OVERFLOW, 0U); return; }
  s_emergency_stop = false;
  Motor_ClearEmergencyStop();

  (void)osThreadNew(FaultTask, 0, &fault_attr);
  (void)osThreadNew(ControlTask, 0, &control_attr);
  s_comm_rx_task = osThreadNew(CommRxTask, 0, &rx_attr);
  (void)osThreadNew(SupervisorTask, 0, &supervisor_attr);
  s_imu_task = osThreadNew(ImuTask, 0, &imu_attr);
  (void)osThreadNew(KeyTask, 0, &key_attr);
  (void)osThreadNew(DisplayTask, 0, &display_attr);
  s_comm_tx_task = osThreadNew(CommTxTask, 0, &tx_attr);
  (void)osThreadNew(RfidTask, 0, &rfid_attr);
}

void vApplicationMallocFailedHook(void) {
  Motor_EmergencyStop(); taskDISABLE_INTERRUPTS(); for (;;) {}
}
void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name) {
  (void)task; (void)task_name; Motor_EmergencyStop(); taskDISABLE_INTERRUPTS(); for (;;) {}
}
void vApplicationAssertFailed(const char *file, int line) {
  (void)file; (void)line; Motor_EmergencyStop(); taskDISABLE_INTERRUPTS(); for (;;) {}
}

static uint32_t now_ms(void) {
  return osKernelGetTickCount();
}

static uint8_t motor_test_step(WheelSpeed *measured) {
  WheelPwm output = {(int16_t)s_motor_test_pwm, (int16_t)s_motor_test_pwm};

  if (!Encoder_Update((float)CAR_CONTROL_PERIOD_MS / 1000.0F)) {
    Motor_StopSafe();
    return 0U;
  }
  *measured = Encoder_GetSpeed();
  return Motor_SetOutput(output) ? 1U : 0U;
}

static uint64_t now_us(void) {
  return MonotonicTime_NowUs();
}

static bool lock_app(void) {
  /* 所有会同时访问状态快照和电机目标的操作都必须限时加锁。 */
  /* 20 tick 超时避免低优先级任务永久阻塞控制路径。 */
  return (s_app_mutex != 0) && (osMutexAcquire(s_app_mutex, 20U) == osOK);
}

static bool try_lock_app(void) {
  /* 周期任务不能等待超过自身周期；失败时由连续计数器决定是否升级。 */
  return (s_app_mutex != 0) && (osMutexAcquire(s_app_mutex, 0U) == osOK);
}

static void unlock_app(void) {
  if (s_app_mutex != 0) (void)osMutexRelease(s_app_mutex);
}

static void format_signed_fixed_2(char output[7], float value) {
  int32_t scaled;
  uint32_t magnitude;
  uint32_t integer_part;

  if (!isfinite(value)) {
    memcpy(output, " --.--", 7U);
    return;
  }
  if (value > 99.99F) value = 99.99F;
  else if (value < -99.99F) value = -99.99F;

  scaled = (int32_t)lroundf(value * 100.0F);
  output[0] = scaled < 0 ? '-' : '+';
  magnitude = scaled < 0 ? (uint32_t)-scaled : (uint32_t)scaled;
  integer_part = magnitude / 100U;
  output[1] = (char)('0' + ((integer_part / 10U) % 10U));
  output[2] = (char)('0' + (integer_part % 10U));
  output[3] = '.';
  output[4] = (char)('0' + ((magnitude / 10U) % 10U));
  output[5] = (char)('0' + (magnitude % 10U));
  output[6] = '\0';
}
