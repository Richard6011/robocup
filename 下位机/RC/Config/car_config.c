#include "car_config.h"

/* 机械参数未实测前保持为零，配置检查会拒绝远程 ARM，防止误动车辆。 */
const ChassisConfig g_chassis_config = {
    .wheel_diameter_m = 0.0F,
    .wheel_base_m = 0.0F,
    .encoder_ppr = 0U,
    .gear_ratio = 0.0F,
    .left_direction = 1,
    .right_direction = 1,
};
