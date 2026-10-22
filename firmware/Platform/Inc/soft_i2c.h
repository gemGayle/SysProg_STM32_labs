#ifndef SOFT_I2C_H
#define SOFT_I2C_H

#include <stdint.h>

// 1 - succss 0 - error
uint8_t SoftI2C_Init(void);

uint8_t SoftI2C_WriteReg(
    uint8_t address,
    uint8_t reg,
    uint8_t value
);

uint8_t SoftI2C_ReadRegs(
    uint8_t address,
    uint8_t reg,
    uint8_t *buffer,
    uint8_t length
);

#endif