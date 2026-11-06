#include "car_config.h"

/*
 * MG513X：13 ppr霍尔编码器按单路电机轴脉冲计，TIM使用x4解码。
 * 因此 encoder_ppr填写13*4=52，减速比为28:1。
 */
const ChassisConfig g_chassis_config = {
    .wheel_diameter_m = 0.065F,
    .wheel_base_m = 0.110F,
    .encoder_ppr = 52U,
    .gear_ratio = 28.0F,
    .left_direction = 1,
    .right_direction = -1,
};
