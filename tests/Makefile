CC = gcc

CFLAGS = -std=c11 -Wall -Wextra -Werror -O0 -g

INCLUDES = \
	-I../firmware/Devices/Inc \
	-I../firmware/Platform/Inc

SOURCES = \
	test_mpu6050.c \
	../firmware/Devices/Src/mpu6050.c

HEADERS = \
	../firmware/Devices/Inc/mpu6050.h \
	../firmware/Platform/Inc/soft_i2c.h

TARGET = test_mpu6050
COVERAGE_TARGET = test_mpu6050_coverage

.PHONY: all test clean coverage

all: $(TARGET)

$(TARGET): $(SOURCES) $(HEADERS)
	$(CC) $(CFLAGS) $(INCLUDES) $(SOURCES) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

$(COVERAGE_TARGET): $(SOURCES) $(HEADERS)
	$(CC) $(CFLAGS) --coverage $(INCLUDES) $(SOURCES) -o $(COVERAGE_TARGET)

coverage: $(COVERAGE_TARGET)
	rm -f *.gcda
	./$(COVERAGE_TARGET)
	gcov -b -c test_mpu6050_coverage-mpu6050.gcno
	@echo "Coverage results generated."

clean:
	rm -f $(TARGET) $(COVERAGE_TARGET) *.gcda *.gcno *.gcov