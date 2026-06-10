#ifndef GYRO_H
#define GYRO_H

#include "stm32f4xx.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define MPU6050_ADDR 0x68

#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_SMPLRT_DIV 0x19
#define MPU6050_REG_CONFIG 0x1A
#define MPU6050_REG_GYRO_CONFIG 0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_INT_PIN_CFG 0x37
#define MPU6050_REG_INT_ENABLE 0x38
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_WHO_AM_I 0x75

#define MPU6050_DEVICE_RESET 0x80
#define MPU6050_CLOCK_PLL_XGYRO 0x01
#define MPU6050_SMPLRT_7DIV 0x07
#define MPU6050_GYRO_CONFIG_2000 0x18
#define MPU6050_ACCEL_CONFIG_8G 0x10
#define MPU6050_INT_DATA_RDY 0x01

#define MPU6050_REG_GYRO_ZOUT_H 0x47
#define MPU6050_REG_GYRO_ZOUT_L 0x48

extern volatile uint8_t g_turn_active;
extern volatile uint8_t g_mpu_last_ok;

extern volatile float g_yaw_deg;
extern volatile float g_yaw_unwrap_deg;
extern volatile float g_gz_dps;
extern volatile float g_gz_fast_dps;
extern volatile float g_gz_slow_dps;

void GY521_I2C1_Init(void);

void MPU6050_Init(void);
uint8_t MPU6050_ReadWhoAmI(void);
void MPU6050_ReadRaw(int16_t accel[3], int16_t gyro[3], int16_t *temp);
uint8_t MPU6050_ReadGyroZRaw(int16_t *gz_raw);

float MPU6050_AccelLSB_to_g(int16_t raw);
float MPU6050_GyroLSB_to_dps(int16_t raw);
float MPU6050_TempLSB_to_C(int16_t raw);
void MPU6050_CalibrateGyro(float *bias_x, float *bias_y, float *bias_z, uint16_t samples);

void Gyro_Init(void);
void Gyro_Update(void);
void Gyro_ResetYaw(float yaw_deg);
float Gyro_GetBiasZ(void);
uint8_t Gyro_IsReady(void);

#ifdef __cplusplus
}
#endif

#endif
