CC = gcc

CFLAGS = -std=c11 -Wall -Wextra -Werror -O0 -g

INCLUDES = \
	-I../firmware/Devices/Inc \
	-I../firmware/Platform/Inc

SOURCES = \
	test_mpu6050.c \
	../firmware/Devices/Src/mpu6050.c

TARGET = test_mpu6050

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(SOURCES) ../firmware/Devices/Inc/mpu6050.h ../firmware/Platform/Inc/soft_i2c.h
	$(CC) $(CFLAGS) $(INCLUDES) $(SOURCES) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET)