#ifndef AT8236_H
#define AT8236_H

#include <stdbool.h>
#include <stdint.h>

#include "motor.h"

typedef enum {
  AT8236_CHANNEL_LEFT = 0,
  AT8236_CHANNEL_RIGHT
} At8236Channel;

typedef enum {
  AT8236_STOP_COAST = 0,
  AT8236_STOP_BRAKE
} At8236StopMode;

typedef struct {
  bool (*set_inputs)(At8236Channel channel, uint16_t in1_permille,
                     uint16_t in2_permille);
  void (*set_enabled)(bool enabled);
} At8236Io;

bool AT8236_Init(const At8236Io *io, At8236StopMode stop_mode);
const MotorBackend *AT8236_GetMotorBackend(void);
void AT8236_SetStopMode(At8236StopMode stop_mode);

#endif
