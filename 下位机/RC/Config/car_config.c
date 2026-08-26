#include "car_config.h"

/* Zero values intentionally prevent remote arming until the chassis is measured. */
const ChassisConfig g_chassis_config = {
    .wheel_diameter_m = 0.0F,
    .wheel_base_m = 0.0F,
    .encoder_ppr = 0U,
    .gear_ratio = 0.0F,
    .left_direction = 1,
    .right_direction = 1,
};
