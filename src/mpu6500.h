#pragma once
#include <stdbool.h>
#include "imu_types.h"

bool mpu6500_init(void);
bool mpu6500_calibrate(void);
bool mpu6500_read(Sample *out);
/* Bias subtracted before axis mapping, sensor XYZ in deg/s. */
Vec mpu6500_gyro_bias_dps(void);

