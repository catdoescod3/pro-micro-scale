#include <Wire.h>

const static int HALL_INTERRUPT_PIN =  7;

const static uint8_t HALL_BURST   = 0x10;
const static uint8_t HALL_SINGLE  = 0x30;
const static uint8_t HALL_ADDR    = 0x0C;
const static uint8_t HALL_RESET   = 0xF0;
const static uint8_t HALL_EXIT    = 0x80;
const static uint8_t HALL_WRITE_R = 0x60;
const static uint8_t HALL_READ_R  = 0x50;
const static uint8_t HALL_READ_M  = 0x40;

#define STATUS_RT_BIT    (1U << 2)
#define STATUS_ERROR_BIT (1U << 4)
#define STATUS_BURST_BIT (1U << 7)

#define MEASUREMENT_BIT_Z (1U << 3)

#define DIG_FILT   0x01
#define OSR        0x01
#define BURST_SEL  0x08
#define TRIG_INT_SEL  0x01

volatile bool hall_drdy = false;

// Inerrupt handler for when hall conversion is ready
void hall_drdy_isr() { hall_drdy = true; }

/*
 * (bytes) Outgoing command bytes
 * (bytesLength) Length of bytes[]
 *
 * (data) Incoming bytes
 * (dataLength) Length of data
 *
 */

int hall_command(
    const uint8_t* bytes, size_t bytesLength, 
    uint8_t* data = nullptr, int dataLength = 0)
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

/*
int hall_read_register(uint16_t* data, uint8_t address)
{
  int status = -1;

  if (data == nullptr)
  {
    return status;
  }

  uint8_t commandBytes[2] = {};
  commandBytes[0] = HALL_READ_R;
  commandBytes[1] = address << 2;

  uint8_t readBytes[2] = {};
  status = hall_command(commandBytes, sizeof(commandBytes), readBytes, sizeof(readBytes));
  if (status < 0)
  {
    Serial.println("CMD(READ_REGISTER) I2C Failure");
    return status;
  }
  
  if (status & STATUS_ERROR_BIT)
  {
    Serial.print("CMD(READ_REGISTER) Failed @ 0x");
    Serial.println(status, HEX);
    return status;
  }

  *data = ((uint16_t) readBytes[0] << 8 | (uint16_t) readBytes[1]);
  return status;
}
*/

int hall_write_register(uint16_t data, uint8_t address)
{
  uint8_t commandBytes[4] = {};

  commandBytes[0] = HALL_WRITE_R;
  commandBytes[1] = data >> 8;   // high 8 bits
  commandBytes[2] = data & 0xFF; // low 8 bits
  commandBytes[3] = address << 2;

  int status = hall_command(commandBytes, sizeof(commandBytes));
  if (status < 0)
  {
    Serial.println("CMD(WRITE_REGISTER) I2C Failure");
  }
  else if (status & STATUS_ERROR_BIT)
  {
    Serial.print("CMD(WRITE_REGISTER) Failed @ 0x");
    Serial.println(status, HEX);
  }

  return status;
}

bool hall_reset()
{
  if (hall_command(&HALL_EXIT, 1) < 0)
  {
    Serial.println("CMD(EXIT) I2C Failure");
    return false;
  }

  delay(1);

  int resetStatus = hall_command(&HALL_RESET, 1);
  if (resetStatus < 0)
  {
    Serial.println("CMD(RESET) I2C Failure");
    return false;
  }

  if (!(resetStatus & STATUS_RT_BIT))
  {
    Serial.println("CMD(RESET) Failed");
    return false;
  }

  Serial.println("Hall Reset...");
  return true;
}


int hall_set_measurement_mode(uint8_t modeCommand, uint8_t modeAxis)
{
    uint8_t startMeasurement = modeCommand | modeAxis;
    int status = hall_command(&startMeasurement, 1);
    if (status < 0)
    {
      Serial.println("CMD(START_MEASUREMENT) I2C Failure");
    }
    else if (status & STATUS_ERROR_BIT)
    {
      Serial.println(status, HEX);
      Serial.println("CMD(START_MEASUREMENT) Failure");
    }

    return status;
}

void setup() 
{
  Serial.begin(9600);
  Wire.begin();
  while (!Serial);

  if (hall_reset())
  {
    delay(2); // Wait for reset

    // Configure settings
    int configStatus = 
    hall_write_register(TRIG_INT_SEL << 15 | BURST_SEL << 6 , 0x01)
    | hall_write_register((DIG_FILT << 2) | OSR, 0x02);

    if (configStatus != 0)
    {
      goto setup_fail;  
    }

    pinMode(HALL_INTERRUPT_PIN, INPUT);
    attachInterrupt(
        digitalPinToInterrupt(HALL_INTERRUPT_PIN), 
        hall_drdy_isr,
        RISING);
  }
  else
  {
setup_fail:
    Serial.println("Setup failed. Please reset.");
    return;
  }
}

float calculate_mass(float period)
{

}

bool measuring = false;
int16_t lastReading = 0;
uint32_t lastTimestamp = 0;

int periodSum = 0;
int periodReadings = 0;

void loop()
{
  if (!measuring)
  {
    uint8_t cmd = HALL_SINGLE | MEASUREMENT_BIT_Z;
    int s = hall_command(&cmd, 1);
    if (s >= 0 && !(s & STATUS_ERROR_BIT)) measuring = true;
  }

  if (hall_drdy)
  {
    hall_drdy = false;              // clear before reading so a new edge isn't lost
    uint8_t zBytes[2] = {};
    uint8_t rm = HALL_READ_M | MEASUREMENT_BIT_Z;
    int s = hall_command(&rm, 1, zBytes, sizeof(zBytes));
    if (s >= 0 && !(s & STATUS_ERROR_BIT))
    {
      int16_t z = (int16_t)((zBytes[0] << 8) | zBytes[1]);
    }

    if (z < lastReading)
    {
      uint32_t currentMicros = micros();
      periodSum += currentMicros - lastTimestamp;
      lastTimestamp = currentMicros;
      periodReadings++;
    }

    if (periodReadings == 100)
    {
      double periodAverage = periodSum / 100.0;
      Serial.print("Period: ");
      Serial.println(periodAverage);
    }

    lastReading = z;
    measuring = false;

    Serial.print("Z: ");
    Serial.println(z);
  }
}
