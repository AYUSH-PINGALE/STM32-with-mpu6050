#include "mpu6050.h"

#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t who_am_i = 0;
    uint8_t val = 0;

    // Step 1: Check whether MPU6050 is connected
    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR,
                         REG_WHO_AM_I, 1,
                         &who_am_i, 1, 50) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // Step 2: Temporary identity check
    if (who_am_i != 0x68 && who_am_i != 0x74)
    {
        return HAL_ERROR;
    }

    // Step 3: Wake up the MPU6050
    val = 0x01;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          REG_PWR_MGMT_1, 1,
                          &val, 1, 50) != HAL_OK)
    {
        return HAL_ERROR;
    }

    HAL_Delay(10);

    // Step 4: Configure sample rate
    val = 0x00;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          REG_SMPLRT_DIV, 1,
                          &val, 1, 50) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // Step 5: Configure low-pass filter
    val = 0x03;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          REG_CONFIG, 1,
                          &val, 1, 50) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // Step 6: Configure gyroscope range to +/- 500 deg/s
    val = 0x08;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          REG_GYRO_CONFIG, 1,
                          &val, 1, 50) != HAL_OK)
    {
        return HAL_ERROR;
    }

    // Step 7: Configure accelerometer range to +/- 8g
    val = 0x10;

    if (HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR,
                          REG_ACCEL_CONFIG, 1,
                          &val, 1, 50) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_CalibrateGyro(
    I2C_HandleTypeDef *hi2c,
    MPU6050_Data_t *data,
    uint16_t samples)
{
    float sum[3] = {0.0f, 0.0f, 0.0f};

    uint16_t successful_samples = 0;

    // Reset previous gyro offsets
    data->gyro_bias[0] = 0.0f;
    data->gyro_bias[1] = 0.0f;
    data->gyro_bias[2] = 0.0f;

    // Check whether requested sample count is valid
    if (samples == 0)
    {
        return HAL_ERROR;
    }

    // Collect gyroscope readings
    for (uint16_t i = 0; i < samples; i++)
    {
        if (MPU6050_ReadAll(hi2c, data) == HAL_OK)
        {
            sum[0] += data->gyro_dps[0];
            sum[1] += data->gyro_dps[1];
            sum[2] += data->gyro_dps[2];

            successful_samples++;
        }

        HAL_Delay(2);
    }

    // Check whether at least one reading was successful
    if (successful_samples == 0)
    {
        return HAL_ERROR;
    }

    // Calculate average gyroscope bias
    data->gyro_bias[0] = sum[0] / (float)successful_samples;
    data->gyro_bias[1] = sum[1] / (float)successful_samples;
    data->gyro_bias[2] = sum[2] / (float)successful_samples;

    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_ReadAll(I2C_HandleTypeDef *hi2c, MPU6050_Data_t *data) {
    uint8_t raw[14];
    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, REG_ACCEL_XOUT_H, 1, raw, 14, 10) != HAL_OK) {
        return HAL_ERROR;
    }

    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t temp = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

    data->accel_g[0] = (float)ax / 4096.0f;
    data->accel_g[1] = (float)ay / 4096.0f;
    data->accel_g[2] = (float)az / 4096.0f;
    data->temp_c     = ((float)temp / 340.0f) + 36.53f;
    data->gyro_dps[0] = ((float)gx / 65.5f) - data->gyro_bias[0];
    data->gyro_dps[1] = ((float)gy / 65.5f) - data->gyro_bias[1];
    data->gyro_dps[2] = ((float)gz / 65.5f) - data->gyro_bias[2];

    return HAL_OK;
}
