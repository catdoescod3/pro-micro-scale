#include "hall_sensor.h"

#include <Wire.h>

int hall_send_command(uint8_t command)
{
    return hall_send_command(&command, 1);
}

int hall_send_command(
    uint8_t* bytes, size_t bytesLength, 
    uint8_t* data = nullptr, size_t dataLength = 0)
{
  int status = -1;

  if (dataLength > 0 && data == nullptr)
  {
    return status;
  }

  Wire.beginTransmission(HALL_ADDR);
  Wire.write(bytes, bytesLength);

  if (Wire.endTransmission() == 0)
  {
    if (Wire.requestFrom(HALL_ADDR, dataLength + 1) != dataLength + 1)
    {
      return status;
    }

    status = Wire.read();

    for (int i = 0; i < dataLength; i++)
    {
      data[i] = Wire.read();
    }
  }

  return status;
}

int hall_read_measurement(uint16_t* axisData, uint8_t zxyt)
{
    // Array for bytes of XYZT
    uint8_t readings[sizeof(uint16_t) * 4] = {};
    uint8_t readCommand = HALL_READ_M | zxyt;
    int status = hall_send_command(&readCommand, 1, readings, sizeof(readings));
    
    // Reorganize the Big Endian bytes back into axisData in form of ZYXT
    // instead of TXYZ

    // T[0:1] X[2:3] Y[4:5] Z[7:8]
    if (status >= 0 && !(status &(STATUS_ERROR_BIT)))
    {
        for (int i = 0; i < 4; i++)
        {
            axisData[i] = 
                (uint16_t)(readings[sizeof(readings) - (i * 2) - 2] << 8 
              | readings[sizeof(readings) - (i * 2) - 1]);
        }
    }

    return status;
}

int hall_write_register(uint16_t data, uint8_t address)
{
  uint8_t commandBytes[4] = {};

  commandBytes[0] = HALL_WRITE_R;
  commandBytes[1] = data >> 8;   // high 8 bits
  commandBytes[2] = data & 0xFF; // low 8 bits
  commandBytes[3] = address << 2;

  return hall_send_command(commandBytes, sizeof(commandBytes));
}



