#include "car_config.h"

/*
 * 机械参数未实测前保持为零，配置检查会拒绝远程ARM，防止误动车辆。
 * encoder_ppr应填写电机轴转一圈时TIM x4解码得到的总计数；如果厂家
 * 只给出单路脉冲数PPR，通常需要乘4，最终仍应通过手转一圈实测确认。
 */
const ChassisConfig g_chassis_config = {
    .wheel_diameter_m = 0.0F,
    .wheel_base_m = 0.0F,
    .encoder_ppr = 0U,
    .gear_ratio = 0.0F,
    .left_direction = 1,
    .right_direction = 1,
};
