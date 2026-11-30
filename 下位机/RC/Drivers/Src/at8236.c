#include "at8236.h"

static const At8236Io *s_io;
static At8236StopMode s_stop_mode;
static bool s_ready;

static void begin_update(void) {
  if ((s_io != 0) && (s_io->begin_update != 0)) s_io->begin_update();
}

static void end_update(void) {
  if ((s_io != 0) && (s_io->end_update != 0)) s_io->end_update();
}

static uint16_t magnitude(int16_t value) {
  /* 驱动层只接受 0~1000 千分比，方向由输入通道决定。 */
  int32_t wide = value;
  if (wide < 0) {
    wide = -wide;
  }
  if (wide > 1000) {
    wide = 1000;
  }
  return (uint16_t)wide;
}

static bool apply_channel(At8236Channel channel, int16_t command) {
  if ((s_io == 0) || (s_io->set_inputs == 0)) {
    return false;
  }
  /* 正负号映射为 IN1/IN2 的互补 PWM。 */
  if (command > 0) {
    return s_io->set_inputs(channel, magnitude(command), 0U);
  }
  if (command < 0) {
    return s_io->set_inputs(channel, 0U, magnitude(command));
  }
  /* 零命令依据配置选择刹车或滑行。 */
  if (s_stop_mode == AT8236_STOP_BRAKE) {
    return s_io->set_inputs(channel, 1000U, 1000U);
  }
  return s_io->set_inputs(channel, 0U, 0U);
}

static bool apply_output(WheelPwm output) {
  bool left_ok;
  bool right_ok;
  bool active;

  if (!s_ready) return false;
  begin_update();
  left_ok = apply_channel(AT8236_CHANNEL_LEFT, output.left);
  right_ok = apply_channel(AT8236_CHANNEL_RIGHT, output.right);
  active = (output.left != 0) || (output.right != 0) ||
           (s_stop_mode == AT8236_STOP_BRAKE);
  if (!left_ok || !right_ok) {
    /* 任一路下发失败时强制两个H桥全部滑行，避免只驱动一侧。 */
    (void)s_io->set_inputs(AT8236_CHANNEL_LEFT, 0U, 0U);
    (void)s_io->set_inputs(AT8236_CHANNEL_RIGHT, 0U, 0U);
    active = false;
  }
  if (s_io->set_enabled != 0) s_io->set_enabled(active);
  end_update();
  return left_ok && right_ok;
}

static void stop_output(void) {
  if ((s_io == 0) || (s_io->set_inputs == 0)) return;
  begin_update();
  /* 安全停止始终使用IN1=IN2=0，使AT8236关闭桥臂并最终进入休眠。 */
  (void)s_io->set_inputs(AT8236_CHANNEL_LEFT, 0U, 0U);
  (void)s_io->set_inputs(AT8236_CHANNEL_RIGHT, 0U, 0U);
  if ((s_io != 0) && (s_io->set_enabled != 0)) {
    s_io->set_enabled(false);
  }
  end_update();
}

static const MotorBackend s_backend = {
    .apply = apply_output,
    .stop = stop_output,
};

bool AT8236_Init(const At8236Io *io, At8236StopMode stop_mode) {
  s_ready = false;
  s_io = io;
  s_stop_mode = stop_mode;
  if ((s_io == 0) || (s_io->set_inputs == 0) ||
      ((stop_mode != AT8236_STOP_COAST) &&
       (stop_mode != AT8236_STOP_BRAKE))) {
    s_io = 0;
    return false;
  }
  if (s_io->set_enabled != 0) {
    s_io->set_enabled(false);
  }
  stop_output();
  s_ready = true;
  return true;
}

const MotorBackend *AT8236_GetMotorBackend(void) {
  return s_ready ? &s_backend : 0;
}

bool AT8236_IsReady(void) { return s_ready; }

void AT8236_SetStopMode(At8236StopMode stop_mode) {
  if ((stop_mode == AT8236_STOP_COAST) ||
      (stop_mode == AT8236_STOP_BRAKE)) {
    s_stop_mode = stop_mode;
  }
}
