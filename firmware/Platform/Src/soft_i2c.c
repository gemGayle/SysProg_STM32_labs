#include "soft_i2c.h"
#include "main.h"

#define SOFT_I2C_PORT GPIOB
#define SOFT_I2C_SCL  GPIO_PIN_8
#define SOFT_I2C_SDA  GPIO_PIN_9

// experimental delay
#define SOFT_I2C_DELAY_CYCLES 200U

static void i2c_delay(void)
{
    for (volatile uint32_t i = 0; i < SOFT_I2C_DELAY_CYCLES; i++)
    {
        __NOP();
    }
}

// Logic 1
static void line_release(uint16_t pin)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;

    HAL_GPIO_Init(SOFT_I2C_PORT, &gpio);
}

// Logic 0
static void line_low(uint16_t pin)
{
    GPIO_InitTypeDef gpio = {0};

    HAL_GPIO_WritePin(SOFT_I2C_PORT, pin, GPIO_PIN_RESET);

    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(SOFT_I2C_PORT, &gpio);
}

static void sda_high(void)
{
    line_release(SOFT_I2C_SDA);
}

static void sda_low(void)
{
    line_low(SOFT_I2C_SDA);
}

static void scl_high(void)
{
    line_release(SOFT_I2C_SCL);
}

static void scl_low(void)
{
    line_low(SOFT_I2C_SCL);
}

static uint8_t sda_read(void)
{
    return HAL_GPIO_ReadPin(SOFT_I2C_PORT, SOFT_I2C_SDA) == GPIO_PIN_SET;
}

static uint8_t scl_read(void)
{
    return HAL_GPIO_ReadPin(SOFT_I2C_PORT, SOFT_I2C_SCL) == GPIO_PIN_SET;
}

// Wait for SCL to become HIGH.
static uint8_t scl_wait_high(void)
{
    scl_high();

    for (uint32_t i = 0; i < 10000U; i++)
    {
        if (scl_read())
        {
            return 1;
        }

        i2c_delay();
    }

    return 0;
}

uint8_t SoftI2C_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();

    sda_high();
    scl_high();

    i2c_delay();

    return scl_read() && sda_read();
}

// Generate START or repeated START.
static uint8_t i2c_start(void)
{
    sda_high();

    if (!scl_wait_high())
    {
        return 0;
    }

    i2c_delay();

    if (!sda_read())
    {
        return 0;
    }

    sda_low();
    i2c_delay();

    scl_low();
    i2c_delay();

    return 1;
}

static void i2c_stop(void)
{
    sda_low();
    i2c_delay();

    if (scl_wait_high())
    {
        i2c_delay();
    }

    sda_high();
    i2c_delay();
}

static uint8_t i2c_write_byte(uint8_t data)
{
    for (int i = 7; i >= 0; i--)
    {
        if (data & (1U << i))
        {
            sda_high();
        }
        else
        {
            sda_low();
        }

        i2c_delay();

        if (!scl_wait_high())
        {
            scl_low();
            return 0;
        }

        i2c_delay();
        scl_low();
        i2c_delay();
    }

    sda_high();
    i2c_delay();

    if (!scl_wait_high())
    {
        scl_low();
        return 0;
    }

    i2c_delay();

    uint8_t ack = !sda_read();

    scl_low();
    i2c_delay();

    return ack;
}

// send_ack = 1 for ACK, 0 for NACK.
static uint8_t i2c_read_byte(uint8_t send_ack, uint8_t *data)
{
    uint8_t result = 0;

    sda_high();

    for (int i = 7; i >= 0; i--)
    {
        if (!scl_wait_high())
        {
            scl_low();
            return 0;
        }

        i2c_delay();

        if (sda_read())
        {
            result |= (uint8_t)(1U << i);
        }

        scl_low();
        i2c_delay();
    }

    if (send_ack)
    {
        sda_low();
    }
    else
    {
        sda_high();
    }

    i2c_delay();

    if (!scl_wait_high())
    {
        scl_low();
        sda_high();
        return 0;
    }

    i2c_delay();
    scl_low();
    sda_high();
    i2c_delay();

    *data = result;

    return 1;
}

uint8_t SoftI2C_WriteReg(uint8_t address, uint8_t reg, uint8_t value)
{
    if (!i2c_start())
    {
        i2c_stop();
        return 0;
    }

    uint8_t success = i2c_write_byte((uint8_t)(address << 1)) && i2c_write_byte(reg) && i2c_write_byte(value);

    i2c_stop();
    return success;
}

uint8_t SoftI2C_ReadRegs(uint8_t address, uint8_t reg, uint8_t *buffer, uint8_t length)
{
    if (buffer == NULL || length == 0U)
    {
        return 0;
    }

    if (!i2c_start())
    {
        i2c_stop();
        return 0;
    }

    if (!i2c_write_byte((uint8_t)(address << 1)) || !i2c_write_byte(reg))
    {
        i2c_stop();
        return 0;
    }

    // Repeat Start
    if (!i2c_start())
    {
        i2c_stop();
        return 0;
    }

    if (!i2c_write_byte((uint8_t)((address << 1) | 1U)))
    {
        i2c_stop();
        return 0;
    }

    for (uint8_t i = 0; i < length; i++)
    {
        uint8_t send_ack = (i < (uint8_t)(length - 1U));

        if (!i2c_read_byte(send_ack, &buffer[i]))
        {
            i2c_stop();
            return 0;
        }
    }

    i2c_stop();
    return 1;
}