/* 两片AT8236组成左右双路有刷电机驱动的抽象接口。 */
#ifndef AT8236_H
#define AT8236_H

#include <stdbool.h>
#include <stdint.h>

#include "motor.h"

typedef enum {
  AT8236_CHANNEL_LEFT = 0,  /* 左后轮。 */
  AT8236_CHANNEL_RIGHT      /* 右后轮。 */
} At8236Channel;

typedef enum {
  AT8236_STOP_COAST = 0,    /* 两个输入均为低，电机滑行。 */
  AT8236_STOP_BRAKE         /* 两个输入均为高，电机刹车。 */
} At8236StopMode;

typedef struct {
  /* 底层回调负责把千分比输入转换为实际 PWM/方向电平。 */
  bool (*set_inputs)(At8236Channel channel, uint16_t in1_permille,
                     uint16_t in2_permille);
  /* 可选的外部总使能；AT8236本体没有该引脚，当前板级实现留空。 */
  void (*set_enabled)(bool enabled);
  /* 可选临界区，使左右桥的四个PWM比较值作为一组完成更新。 */
  void (*begin_update)(void);
  void (*end_update)(void);
} At8236Io;

/* 绑定硬件回调，并在返回前关闭使能。 */
bool AT8236_Init(const At8236Io *io, At8236StopMode stop_mode);
/* 返回给通用 Motor 模块使用的驱动后端。 */
const MotorBackend *AT8236_GetMotorBackend(void);
/* 初始化和底层绑定是否成功。 */
bool AT8236_IsReady(void);
/* 运行时切换零输出时的滑行/刹车策略。 */
void AT8236_SetStopMode(At8236StopMode stop_mode);

#endif
