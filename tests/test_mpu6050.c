
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "mpu6050.h"
#include "soft_i2c.h"

#define MPU_ADDRESS 0x68U

static int tests_passed = 0;
static int tests_failed = 0;

static uint8_t mock_id;
static uint8_t mock_data[14];
static uint8_t mock_read_ok;
static uint8_t mock_write_ok;

static int read_calls;
static int write_calls;

static uint8_t last_write_address;
static uint8_t last_write_reg;
static uint8_t last_write_value;

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            printf("FAIL: %s (line %d)\n", #condition, __LINE__); \
            tests_failed++; \
            return; \
        } \
    } while (0)

#define PASS() \
    do { \
        tests_passed++; \
        printf("PASS\n"); \
    } while (0)

static void reset_mock(void)
{
    mock_id = 0x68;
    memset(mock_data, 0, sizeof(mock_data));

    mock_read_ok = 1;
    mock_write_ok = 1;

    read_calls = 0;
    write_calls = 0;

    last_write_address = 0;
    last_write_reg = 0;
    last_write_value = 0;
}

// Mock impl replace real Software I2C.
uint8_t SoftI2C_ReadRegs(uint8_t address, uint8_t reg, uint8_t *buffer, uint8_t length)
{
    read_calls++;

    if (!mock_read_ok || address != MPU_ADDRESS || buffer == NULL)
    {
        return 0;
    }

    if (reg == 0x75 && length == 1)
    {
        buffer[0] = mock_id;
        return 1;
    }

    if (reg == 0x3B && length == 14)
    {
        memcpy(buffer, mock_data, 14);
        return 1;
    }

    return 0;
}

uint8_t SoftI2C_WriteReg(uint8_t address, uint8_t reg, uint8_t value)
{
    write_calls++;

    last_write_address = address;
    last_write_reg = reg;
    last_write_value = value;

    return mock_write_ok;
}

static void test_read_id(void)
{
    printf("test_read_id: ");
    reset_mock();

    uint8_t id = 0;

    CHECK(MPU6050_ReadID(&id) == 1);
    CHECK(id == 0x68);
    CHECK(read_calls == 1);

    PASS();
}

static void test_init_success(void)
{
    printf("test_init_success: ");
    reset_mock();

    CHECK(MPU6050_Init() == 1);

    CHECK(read_calls == 1);
    CHECK(write_calls == 1);

    CHECK(last_write_address == 0x68);
    CHECK(last_write_reg == 0x6B);
    CHECK(last_write_value == 0x00);

    PASS();
}

static void test_wrong_id(void)
{
    printf("test_wrong_id: ");
    reset_mock();

    mock_id = 0x00;

    CHECK(MPU6050_Init() == 0);
    CHECK(write_calls == 0);

    PASS();
}

static void test_read_failure(void)
{
    printf("test_read_failure: ");
    reset_mock();

    mock_read_ok = 0;

    CHECK(MPU6050_Init() == 0);
    CHECK(write_calls == 0);

    PASS();
}

static void test_write_failure(void)
{
    printf("test_write_failure: ");
    reset_mock();

    mock_write_ok = 0;

    CHECK(MPU6050_Init() == 0);
    CHECK(write_calls == 1);

    PASS();
}

static void test_read_all(void)
{
    printf("test_read_all: ");
    reset_mock();

    // Accel X = 16384, Y = -8192, Z = -32768
    // Temp = -316
    // Gyro X = -32750, Y = 131, Z = 0
    const uint8_t sample[14] = {
        0x40, 0x00,
        0xE0, 0x00,
        0x80, 0x00,
        0xFE, 0xC4,
        0x80, 0x12,
        0x00, 0x83,
        0x00, 0x00
    };

    memcpy(mock_data, sample, sizeof(sample));

    MPU6050_Data_t data = {0};

    CHECK(MPU6050_ReadAll(&data) == 1);
    CHECK(read_calls == 1);

    CHECK(data.accel.x == 16384);
    CHECK(data.accel.y == -8192);
    CHECK(data.accel.z == -32768);

    CHECK(data.temperature == -316);

    CHECK(data.gyro.x == -32750);
    CHECK(data.gyro.y == 131);
    CHECK(data.gyro.z == 0);

    PASS();
}

static void test_read_all_pulseview_capture(void)
{
    printf("test_read_all_pulseview_capture: ");
    reset_mock();

    // 14 bytes decoded from I2C PulseView
    // MPU6050 regs 0x3B - 0x48.
    const uint8_t captured_data[14] = {
        0x80, 0x00,  // Accel X = -32768
        0x80, 0x00,  // Accel Y = -32768
        0x80, 0x00,  // Accel Z = -32768
        0xFE, 0xC4,  // Tempe = -316
        0x80, 0x12,  // Gyro X = -32750
        0x80, 0x12,  // Gyro Y = -32750
        0x80, 0x12   // Gyro Z = -32750
    };

    memcpy(mock_data, captured_data, sizeof(captured_data));

    MPU6050_Data_t data = {0};

    CHECK(MPU6050_ReadAll(&data) == 1);
    CHECK(read_calls == 1);

    CHECK(data.accel.x == -32768);
    CHECK(data.accel.y == -32768);
    CHECK(data.accel.z == -32768);

    CHECK(data.temperature == -316);

    CHECK(data.gyro.x == -32750);
    CHECK(data.gyro.y == -32750);
    CHECK(data.gyro.z == -32750);

    CHECK(MPU6050_RawToG(data.accel.x) == -2.0f);
    CHECK(MPU6050_RawToG(data.accel.y) == -2.0f);
    CHECK(MPU6050_RawToG(data.accel.z) == -2.0f);

    PASS();
}


static void test_read_all_failure(void)
{
    printf("test_read_all_failure: ");
    reset_mock();

    mock_read_ok = 0;
    MPU6050_Data_t data = {0};
    CHECK(MPU6050_ReadAll(&data) == 0);

    PASS();
}

static void test_null_pointers(void)
{
    printf("test_null_pointers: ");
    reset_mock();

    CHECK(MPU6050_ReadID(NULL) == 0);
    CHECK(MPU6050_ReadAll(NULL) == 0);
    CHECK(read_calls == 0);

    PASS();
}

static void test_accel_conversion(void)
{
    printf("test_accel_conversion: ");
    reset_mock();

    CHECK(MPU6050_RawToG(0) == 0.0f);
    CHECK(MPU6050_RawToG(16384) == 1.0f);
    CHECK(MPU6050_RawToG(-16384) == -1.0f);
    CHECK(MPU6050_RawToG(-32768) == -2.0f);

    PASS();
}

int main(void)
{
    printf("MPU6050 HOST UNIT TESTS\n");
    printf("-----------------------\n");

    test_read_id();
    test_init_success();
    test_wrong_id();
    test_read_failure();
    test_write_failure();
    test_read_all();
    test_read_all_pulseview_capture();
    test_read_all_failure();
    test_null_pointers();
    test_accel_conversion();

    printf("-----------------------\n");
    printf("Passed: %d\n", tests_passed);
    printf("Failed: %d\n", tests_failed);

    return tests_failed == 0 ? 0 : 1;
}
