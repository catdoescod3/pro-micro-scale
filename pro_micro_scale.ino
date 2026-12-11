#include <Wire.h>
#include "hall_sensor.h"
#include "oled.h"
#include "period_meter.h"

const static int HALL_INTERRUPT_PIN =  7;

#define DIG_FILT   0x01
#define OSR        0x01
#define BURST_SEL  0x08
#define TRIG_INT_SEL  0x01

// ---- period measurement settings ----
static const uint32_t SAMPLE_US  = 10000;   // one sample every 10 ms (100 Hz)
static const uint32_t CONV_US    = 3000;    // wait between SM and RM; lower it until RM starts erroring, then back off
static const int16_t  MIN_SWING  = 400;     // peak-to-peak counts that count as "oscillating" (noise is ~100)
static const uint8_t  CYCLES     = 8;       // cycles averaged per reading
static const uint32_t TIMEOUT_MS = 30000;   // give up if no oscillation is seen

volatile bool hall_drdy = false;

// Inerrupt handler for when hall conversion is ready
void hall_drdy_isr() { hall_drdy = true; }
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

// One Z sample plus the time it was taken. False on any I2C or sensor error.
static bool hall_read_z(int16_t* z, uint32_t* tUs)
{
  int s = hall_send_command(HALL_SINGLE | HALL_Z);
  if (s < 0 || (s & STATUS_ERROR_BIT)) return false;
  if (tUs != nullptr)
  {
    *tUs = micros();                          // same point in every sample, so offsets cancel
  }
  delayMicroseconds(CONV_US);

  uint16_t r[4] = {};
  s = hall_read_measurement(r, HALL_Z);
  if (s < 0 || (s & STATUS_ERROR_BIT)) return false;

  *z = (int16_t)r[0];
  return true;
}

// Blocks until CYCLES cycles have been timed. Returns the mean period in
// seconds, or 0 if no oscillation was seen before the timeout.
static float measure_period()
{
  PeriodMeter meter(MIN_SWING, CYCLES);
  uint32_t start = millis();
  uint32_t next  = micros();

  while (millis() - start < TIMEOUT_MS)
  {
    next += SAMPLE_US;

    int16_t z;
    uint32_t t;
    if (hall_read_z(&z, &t) &&              // failed reads are skipped, never fed to the meter
        meter.update(z, t) &&
        meter.cycles() >= CYCLES)
    {
      return meter.periodSec();
    }

    while ((int32_t)(micros() - next) < 0) {}   // hold a fixed sample rate
  }
  return 0;
}

// Shows T and T^2 (seconds) with 4 decimals. The font only has 0-9 . - g and space.
static void show_period(float T)
{
  char line[16];

  oled_clear();
  if (T > 0)
  {
    int t  = (int)lroundf(T * 10000.0f);
    int t2 = (int)lroundf(T * T * 10000.0f);

    snprintf(line, sizeof line, "%d.%04d", t / 10000, t % 10000);
    oled_print(0, 0, line);

    snprintf(line, sizeof line, "%d.%04d", t2 / 10000, t2 % 10000);
    oled_print(0, 2, line);
  }
  else
  {
    oled_print(0, 0, "-");                  // nothing detected
  }
  oled_flush();                             // slow (~25 ms), so only call it between measurements
}

void setup() 
{
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  for (int i = 0; i < 127; i++)
  {
    Wire.beginTransmission(i);
    if (Wire.endTransmission() == 0)
    {
      Serial.print("Address: 0x"); Serial.println(i, HEX);
    }
  }

  if (!oled_init())
  {
    Serial.println("OLED Setup failed. Please Reset.");
    while (true);
  }

  oled_print(0, 0, "Display Ready!");
  oled_flush();

  if (hall_reset())
  {
    delay(2); // Wait for reset

    // Configure settings
    int configStatus = 
    hall_write_register(TRIG_INT_SEL << 15 | BURST_SEL << 6 , 0x01)
    | hall_write_register((DIG_FILT << 2) | OSR, 0x02);

    if (configStatus & STATUS_ERROR_BIT)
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
    while (true);
  }
}

void loop()
{
  float T = measure_period();               // new meter each time: the display flush leaves a gap in the samples
  show_period(T);

  if (T > 0)
  {
    Serial.print("T = "); Serial.print(T, 5);
    Serial.print(" s   T^2 = "); Serial.println(T * T, 6);
  }
  else
  {
    Serial.println("no oscillation detected");
  }
}

