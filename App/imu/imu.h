#ifndef __IMU_H
#define __IMU_H
#include <stdint.h>

uint8_t imu_init(void);
void imu_scan(float* fAcc, float* fGyro, float* fAngle);
/* 只由校验通过且包含 Yaw 的完整数据帧更新；角度不变也算新数据。 */
extern volatile uint32_t imu_angle_count;
extern volatile uint32_t imu_angle_tick;
uint8_t imu_yaw_is_fresh(uint32_t max_age_ms);
void Uart2Send(unsigned char* p_data, unsigned int uiSize);
void Usart2Init(unsigned int uiBaud);

#endif
