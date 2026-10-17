
#!/bin/sh

set -eu

DEVICES_DIR="firmware/Devices"
PLATFORM_DIR="firmware/Platform"

echo "Checking firmware architecture..."

if [ ! -d "$DEVICES_DIR" ] || [ ! -d "$PLATFORM_DIR" ]; then
    echo "FAIL: Firmware layer dirs not found."
    exit 1
fi

failed=0

echo "[1/4] Device layer must not include HAL headers"

if grep -RnE \
    --include='*.c' \
    --include='*.h' \
    '^[[:space:]]*#[[:space:]]*include[[:space:]]*[<"][^>"]*(stm32|_hal|main\.h)' \
    "$DEVICES_DIR"; then
    echo "FAIL: Device layer includes hardware-specific headers."
    failed=1
else
    echo "PASS"
fi

echo "[2/4] Device layer must not call HAL functions"

if grep -RnE \
    --include='*.c' \
    --include='*.h' \
    'HAL_[A-Za-z0-9_]+[[:space:]]*\(' \
    "$DEVICES_DIR"; then
    echo "FAIL: Device layer calls HAL directly."
    failed=1
else
    echo "PASS"
fi

echo "[3/4] Device layer must not depend on main.c"

if grep -RnE \
    --include='*.c' \
    --include='*.h' \
    '^[[:space:]]*#[[:space:]]*include[[:space:]]*[<"]main\.h[>"]' \
    "$DEVICES_DIR"; then
    echo "FAIL: Device layer depends on application headers."
    failed=1
else
    echo "PASS"
fi

echo "[4/4] Platform layer must not depend on MPU6050 driver"

if grep -RnE \
    --include='*.c' \
    --include='*.h' \
    '^[[:space:]]*#[[:space:]]*include[[:space:]]*[<"][^>"]*mpu6050\.h|MPU6050_[A-Za-z0-9_]+[[:space:]]*\(' \
    "$PLATFORM_DIR"; then
    echo "FAIL: Platform layer depends on MPU6050 driver."
    failed=1
else
    echo "PASS"
fi

echo "-----------------------------"

if [ "$failed" -ne 0 ]; then
    echo "Architecture check FAILED."
    exit 1
fi

echo "Architecture check PASSED."
