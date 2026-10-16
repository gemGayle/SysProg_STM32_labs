
#include "mpu6050.h"
#include "soft_i2c.h"

#include <stddef.h>

#define MPU6050_ADDRESS         0x68U

#define MPU6050_WHO_AM_I_REG    0x75U
#define MPU6050_PWR_MGMT_1_REG  0x6BU
#define MPU6050_ACCEL_X_REG     0x3BU

#define MPU6050_EXPECTED_ID     0x68U
#define MPU6050_ACCEL_SCALE     16384.0f

static int16_t MPU6050_CombineBytes(uint8_t msb, uint8_t lsb)
{
    uint16_t raw = ((uint16_t)msb << 8) | (uint16_t)lsb;

    if (raw >= 0x8000U)
    {
        return (int16_t)((int32_t)raw - 65536);
    }

    return (int16_t)raw;
}

// Read device register
uint8_t MPU6050_ReadID(uint8_t *id)
{
    if (id == NULL)
    {
        return 0;
    }

    return SoftI2C_ReadRegs(MPU6050_ADDRESS, MPU6050_WHO_AM_I_REG, id, 1);
}

// MPU6050 ID and wake up 
uint8_t MPU6050_Init(void)
{
    uint8_t id = 0;

    if (!MPU6050_ReadID(&id) || id != MPU6050_EXPECTED_ID)
    {
        return 0;
    }

    return SoftI2C_WriteReg(MPU6050_ADDRESS, MPU6050_PWR_MGMT_1_REG, 0x00U);
}

uint8_t MPU6050_ReadAll(MPU6050_Data_t *data)
{
    if (data == NULL)
    {
        return 0;
    }

    uint8_t buffer[14] = {0};

    if (!SoftI2C_ReadRegs(MPU6050_ADDRESS, MPU6050_ACCEL_X_REG, buffer, 14))
    {
        return 0;
    }

    // Acc reg 0x3B-0x40
    data->accel.x = MPU6050_CombineBytes(buffer[0], buffer[1]);
    data->accel.y = MPU6050_CombineBytes(buffer[2], buffer[3]);
    data->accel.z = MPU6050_CombineBytes(buffer[4], buffer[5]);

    // Temp reg 0x41-0x42
    data->temperature = MPU6050_CombineBytes(buffer[6], buffer[7]);

    // Gyro reg 0x43-0x48
    data->gyro.x = MPU6050_CombineBytes(buffer[8], buffer[9]);
    data->gyro.y = MPU6050_CombineBytes(buffer[10], buffer[11]);
    data->gyro.z = MPU6050_CombineBytes(buffer[12], buffer[13]);

    return 1;
}

float MPU6050_RawToG(int16_t raw)
{
    return (float)raw / MPU6050_ACCEL_SCALE;
}
