#include "pid_tune_uart.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "car_app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "imu_estimator.h"
#include "motor.h"
#include "motor_control.h"
#include "monotonic_time.h"
#include "usart.h"

static uint8_t s_rx_byte;
static uint8_t s_rx_buffer[256];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static volatile uint8_t s_rx_error;

static uint8_t parse_long(const char **cursor, long *value);
static void send_status(void);
static void process_line(char *line);

void PidTuneUartTask(void *argument) {
  char line[80];
  size_t length = 0U;
  uint8_t byte;
  uint32_t next_status = 0U;
  uint8_t discard_line = 0U;

  (void)argument;
  if (HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U) != HAL_OK)
    s_rx_error = 1U;
  for (;;) {
    if (s_rx_error != 0U) {
      taskENTER_CRITICAL();
      MotionController_Stop();
      MotorControl_Stop();
      s_rx_tail = s_rx_head;
      s_rx_error = 0U;
      taskEXIT_CRITICAL();
      length = 0U;
      discard_line = 1U;
      (void)HAL_UART_AbortReceive(&huart2);
      if (HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U) != HAL_OK)
        s_rx_error = 1U;
      (void)HAL_UART_Transmit(&huart2, (uint8_t *)"ERR,RX\r\n", 8U, 20U);
    }
    while ((s_rx_tail != s_rx_head) && (s_rx_error == 0U)) {
      byte = s_rx_buffer[s_rx_tail];
      s_rx_tail = (uint16_t)((s_rx_tail + 1U) % sizeof(s_rx_buffer));
      if ((byte == '\n') || (byte == '\r')) {
        if ((length != 0U) && (discard_line == 0U)) {
          line[length] = '\0';
          process_line(line);
        }
        length = 0U;
        discard_line = 0U;
      } else if (discard_line != 0U) {
        continue;
      } else if ((length + 1U) < sizeof(line)) {
        line[length++] = (char)byte;
      } else {
        length = 0U;
        discard_line = 1U;
      }
    }
    if ((int32_t)(osKernelGetTickCount() - next_status) >= 0) {
      send_status();
      next_status = osKernelGetTickCount() + 20U;
    }
    (void)osDelay(1U);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  uint16_t next;
  if (huart->Instance != USART2) return;
  next = (uint16_t)((s_rx_head + 1U) % sizeof(s_rx_buffer));
  if (next == s_rx_tail) {
    s_rx_error = 1U;
  } else {
    s_rx_buffer[s_rx_head] = s_rx_byte;
    s_rx_head = next;
  }
  if (HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U) != HAL_OK)
    s_rx_error = 1U;
}

void PidTuneUart_RxErrorFromISR(void) { s_rx_error = 1U; }

static uint8_t parse_long(const char **cursor, long *value) {
  char *end;
  while (isspace((unsigned char)**cursor)) ++(*cursor);
  if (**cursor == '\0') return 0U;
  errno = 0;
  *value = strtol(*cursor, &end, 10);
  if ((end == *cursor) || (errno == ERANGE)) return 0U;
  *cursor = end;
  return 1U;
}

static void send_status(void) {
  WheelSpeed target, measured;
  WheelPwm output;
  MotorControlLoopState loops;
  MotionControllerTelemetry angle;
  ImuState imu;
  FaultRecord fault;
  RemoteControlState state;
  uint32_t tick;
  char text[384];
  int length;

  /* 只复制快照；格式化和串口发送不在临界区中执行。 */
  taskENTER_CRITICAL();
  tick = osKernelGetTickCount();
  target = MotorControl_GetTarget();
  measured = MotorControl_GetMeasured();
  output = Motor_GetLastOutput();
  loops = MotorControl_GetLoopState();
  angle = MotionController_GetTelemetry();
  imu = ImuEstimator_GetState();
  fault = FaultManager_Get();
  state = CarApp_GetState();
  taskEXIT_CRITICAL();
  length = snprintf(text, sizeof(text),
                    "PID2,%lu,%ld,%ld,%ld,%ld,%d,%d,"
                    "%ld,%ld,%ld,%ld,%ld,%ld,%d,%ld,%ld,%ld,%ld,%ld,%lu,%d,%d\r\n",
                    (unsigned long)tick,
                    (long)(target.left_mps * 1000.0F),
                    (long)(target.right_mps * 1000.0F),
                    (long)(measured.left_mps * 1000.0F),
                    (long)(measured.right_mps * 1000.0F), output.left,
                    output.right,
                    (long)(loops.speed_target_mps * 1000.0F),
                    (long)(loops.speed_measured_mps * 1000.0F),
                    (long)loops.speed_output_pwm,
                    (long)(loops.diff_target_mps * 1000.0F),
                    (long)(loops.diff_measured_mps * 1000.0F),
                    (long)loops.diff_output_pwm,
                    (int)angle.active,
                    (long)(angle.target_heading_rad * 1000.0F),
                    (long)(imu.relative_yaw_rad * 1000.0F),
                    (long)(angle.heading_error_rad * 1000.0F),
                    (long)(angle.angular_output_radps * 1000.0F),
                    (long)(imu.gyro_radps[2] * 1000.0F),
                    (unsigned long)imu.status_flags, (int)state,
                    (int)fault.code);
  if ((length > 0) && ((size_t)length < sizeof(text)))
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)length, 20U);
}

static void process_line(char *line) {
  const char *cursor;
  long first, second, third;
  long fourth;
  char response[64];
  int length;

  while (isspace((unsigned char)*line)) ++line;
  cursor = line + 1;
  if (*line == 'Q') {
    send_status();
    return;
  }
  if ((*line == 'P') && parse_long(&cursor, &first) &&
      parse_long(&cursor, &second) && parse_long(&cursor, &third) &&
      first >= 0L && second >= 0L && third >= 0L) {
    taskENTER_CRITICAL();
    MotorControl_SetPidGains((float)first, (float)second, (float)third);
    taskEXIT_CRITICAL();
    length = snprintf(response, sizeof(response), "OK,P,%ld,%ld,%ld\r\n",
                      first, second, third);
    if (length > 0) (void)HAL_UART_Transmit(&huart2, (uint8_t *)response,
                                            (uint16_t)length, 20U);
    return;
  }
  if ((*line == 'D') && parse_long(&cursor, &first) &&
      parse_long(&cursor, &second) && parse_long(&cursor, &third) &&
      first >= 0L && second >= 0L && third >= 0L) {
    taskENTER_CRITICAL();
    MotorControl_SetDifferentialPidGains((float)first, (float)second,
                                         (float)third);
    taskEXIT_CRITICAL();
    length = snprintf(response, sizeof(response), "OK,D,%ld,%ld,%ld\r\n",
                      first, second, third);
    if (length > 0) (void)HAL_UART_Transmit(&huart2, (uint8_t *)response,
                                            (uint16_t)length, 20U);
    return;
  }
  if ((*line == 'F') && parse_long(&cursor, &first) &&
      parse_long(&cursor, &second) && first >= 0L && second >= 0L) {
    taskENTER_CRITICAL();
    MotorControl_SetFeedforward((float)first, (float)second);
    taskEXIT_CRITICAL();
    length = snprintf(response, sizeof(response), "OK,F,%ld,%ld\r\n",
                      first, second);
    if (length > 0) (void)HAL_UART_Transmit(&huart2, (uint8_t *)response,
                                            (uint16_t)length, 20U);
    return;
  }
  if ((*line == 'O') && parse_long(&cursor, &first) &&
      parse_long(&cursor, &second) && parse_long(&cursor, &third) &&
      first >= 0L && second >= 0L && third >= 0L) {
    taskENTER_CRITICAL();
    MotionController_SetAnglePidGains((float)first / 1000.0F,
                                      (float)second / 1000.0F,
                                      (float)third / 1000.0F);
    taskEXIT_CRITICAL();
    length = snprintf(response, sizeof(response), "OK,O,%ld,%ld,%ld\r\n",
                      first, second, third);
    if (length > 0) (void)HAL_UART_Transmit(&huart2, (uint8_t *)response,
                                            (uint16_t)length, 20U);
    return;
  }
  if ((*line == 'M') && parse_long(&cursor, &first) &&
      parse_long(&cursor, &second) && parse_long(&cursor, &third) &&
      parse_long(&cursor, &fourth) && (first >= 0L) && (first <= 4L) &&
      (second >= 0L) && (second <= 255L) && (third >= 0L) && (fourth >= 0L)) {
    MotionActionCommand command;
    UartAckResult result;
    command.action = (uint8_t)first;
    command.quarter_turns = (uint8_t)second;
    command.speed_mmps = (uint16_t)((third > 1000L) ? 1000L : third);
    command.distance_mm = (uint32_t)fourth;
    taskENTER_CRITICAL();
    result = CarApp_AcceptMotion(&command);
    taskEXIT_CRITICAL();
    length = snprintf(response, sizeof(response), "ACK,M,%d\r\n", (int)result);
    if (length > 0) (void)HAL_UART_Transmit(&huart2, (uint8_t *)response,
                                            (uint16_t)length, 20U);
    return;
  }
  if ((*line == 'C') && parse_long(&cursor, &first) &&
      parse_long(&cursor, &second)) {
    RemoteVelocityCommand command;
    UartAckResult result;
    command.linear_x_mps = (float)first / 1000.0F;
    command.angular_z_radps = (float)second / 1000.0F;
    command.received_us = MonotonicTime_NowUs();
    taskENTER_CRITICAL();
    result = CarApp_AcceptCommand(&command);
    taskEXIT_CRITICAL();
    length = snprintf(response, sizeof(response), "ACK,C,%d\r\n", (int)result);
    if (length > 0) (void)HAL_UART_Transmit(&huart2, (uint8_t *)response,
                                            (uint16_t)length, 20U);
    return;
  }
  (void)HAL_UART_Transmit(&huart2, (uint8_t *)"ERR\r\n", 5U, 20U);
}
