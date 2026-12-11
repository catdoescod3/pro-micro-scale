#include <Wire.h>
#include "hall_sensor.h"

int hall_send_command(uint8_t command)
{
    return hall_send_command(&command, 1);
}

int hall_send_command(
    uint8_t* bytes, size_t bytesLength, 
    uint8_t* data, size_t dataLength)
{
  int status = -1;

  if (dataLength > 0 && data == nullptr)
  {
    return status;
  }

  Wire.beginTransmission(HALL_ADDR);
  Wire.write(bytes, bytesLength);

  if (Wire.endTransmission(false) == 0)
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

int hall_read_measurement(uint16_t* axisData, uint8_t zyxt)
{
    int axisSum = 0;
    for (int i = 0; i < 4; i++)
    {
        axisSum += (zyxt >> i) & 0x01;
    }

    // Array for bytes of TXYZ
    uint8_t readings[sizeof(uint16_t) * 4] = {};
    uint8_t readCommand = HALL_READ_M | zyxt;
    int status = hall_send_command(&readCommand, 1, readings, axisSum * sizeof(uint16_t));
    
    // Reorganize the Big Endian bytes back into axisData in form of ZYXT
    // instead of TXYZ
    
    // T[0:1] X[2:3] Y[4:5] Z[6:7]
    if (status >= 0 && !(status &(STATUS_ERROR_BIT)))
    {
        for (int i = 0; i < axisSum; i++)
        {
            uint8_t high = readings[axisSum * sizeof(uint16_t) - (i * 2) - 2];
            uint8_t low =  readings[axisSum * sizeof(uint16_t) - (i * 2) - 1];
            axisData[i] = high << 8 | low;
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



