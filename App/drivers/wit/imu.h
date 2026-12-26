#ifndef __IMU_H
#define __IMU_H
#include <stdint.h>

uint8_t imu_init(void);
uint8_t imu_zero_yaw(void);

uint8_t imu_read_yaw(float* yaw_deg, uint32_t max_age_ms);

#endif
