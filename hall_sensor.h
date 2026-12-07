#ifndef H_HALL_SENSOR
#define H_HALL_SENSOR

#define HALL_BURST    0x10
#define HALL_SINGLE   0x30
#define HALL_ADDR     0x0C
#define HALL_RESET    0xF0
#define HALL_EXIT     0x80
#define HALL_WRITE_R  0x60
#define HALL_READ_R   0x50
#define HALL_READ_M   0x40

#define STATUS_RT_BIT    (1U << 2)
#define STATUS_ERROR_BIT (1U << 4)
#define STATUS_BURST_BIT (1U << 7)

#define Z 1U
#define Y 1U
#define X 1U
#define T 1U

#define AXIS_BITS(Z, Y, X, T) \
((uint8_t)((Z << 3) | (Y << 2) | (X << 1) | (T)))

#include <stddef.h>
#include <stdint.h>

int hall_send_command(uint8_t command);
int hall_send_command(
        uint8_t* bytes, size_t sizeBytes,
        uint8_t* data = nullptr, size_t dataLength = 0);
int hall_write_register(uint16_t data, uint8_t address);
int hall_read_register(uint16_t* data, uint8_t address);
int hall_read_measurement(uint16_t* axisData, uint8_t zxyt);

#endif
