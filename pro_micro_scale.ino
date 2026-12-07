#include <Wire.h>
#include "hall_sensor.h"

const static int HALL_INTERRUPT_PIN =  7;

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

bool hall_reset()
{
  if (hall_send_command(HALL_EXIT) < 0)
  {
    Serial.println("CMD(EXIT) I2C Failure");
    return false;
  }

  delay(1);

  int resetStatus = hall_send_command(HALL_RESET);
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

void loop()
{
  int s = hall_send_command(HALL_SINGLE | AXIS_BITS(Z, 0, 0, 0));

  delay(100);

  uint16_t readings[4] = {};
  hall_read_measurement(readings, AXIS_BITS(Z, 0, 0, 0));
  uint16_t z = readings[0];
}
