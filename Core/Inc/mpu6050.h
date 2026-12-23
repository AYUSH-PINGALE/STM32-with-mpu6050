#ifndef MPU6050_H
#define MPU6050_H
#include <stdint.h>
#include "stm32f4xx_hal.h"

#define MPU6050_ADDR (0x68 << 1) // AD0 tied to GND

typedef struct {
    float accel_g[3];   // [ax, ay, az] in g
    float gyro_dps[3];  // [gx, gy, gz] in deg/s
    float gyro_bias[3]; // Startup zero-offset
    float temp_c;
} MPU6050_Data_t;

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MPU6050_CalibrateGyro(I2C_HandleTypeDef *hi2c, MPU6050_Data_t *data, uint16_t samples);
HAL_StatusTypeDef MPU6050_ReadAll(I2C_HandleTypeDef *hi2c, MPU6050_Data_t *data);

#endif
