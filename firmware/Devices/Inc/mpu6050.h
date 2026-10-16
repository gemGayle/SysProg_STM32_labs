
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} MPU6050_Vector3_t;

typedef struct
{
    MPU6050_Vector3_t accel;
    MPU6050_Vector3_t gyro;
    int16_t temperature;
} MPU6050_Data_t;

uint8_t MPU6050_ReadID(uint8_t *id);
uint8_t MPU6050_Init(void);
uint8_t MPU6050_ReadAll(MPU6050_Data_t *data);
float MPU6050_RawToG(int16_t raw);

#endif 
