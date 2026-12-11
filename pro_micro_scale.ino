#include <Wire.h>
#include "hall_sensor.h"
#include "oled.h"
#include "period_meter.h"

#ifndef USER_BTN
#define USER_BTN PC13                       // Nucleo B1: reads LOW when pressed
#endif

const static int HALL_INTERRUPT_PIN = 13;   // D13 (PA5)

#define DIG_FILT   0x01
#define OSR        0x01
#define BURST_SEL  0x08
#define TRIG_INT_SEL  0x01

// ---- period measurement ----
static const uint32_t DRDY_TIMEOUT_US = 20000;   // max wait for the INT pin after SM
static const int16_t  MIN_SWING       = 400;     // peak-to-peak counts that count as "oscillating"
static const uint8_t  MEASURE_CYCLES  = 8;       // cycles averaged per mass reading
static const uint8_t  CAL_CYCLES      = 12;      // cycles averaged per calibration point (max 16)
static const uint32_t TIMEOUT_MS      = 30000;   // give up if no oscillation is seen

// ---- calibration: fits T^2 = a * mass + b ----
static const float    CAL_MASSES_G[]  = {0, 5, 10, 15, 20, 25};   // added load per point: use your real weighed values
static const int      CAL_N           = sizeof(CAL_MASSES_G) / sizeof(CAL_MASSES_G[0]);
static const uint32_t BOOT_WINDOW_MS  = 3000;    // hold B1 this long after reset to recalibrate

static const uint32_t CAL_ADDR  = 0x08060000;    // flash sector 7 (the last 128 KB) holds the saved fit
static const uint32_t CAL_MAGIC = 0xCA11B0A7;

struct Cal { uint32_t magic; float a; float b; uint32_t check; };
static Cal  cal;
static bool cal_valid = false;

volatile bool hall_drdy = false;
volatile uint32_t hall_drdy_us = 0;

// Interrupt handler for when hall conversion is ready: timestamps the moment the data became ready
void hall_drdy_isr() { hall_drdy_us = micros(); hall_drdy = true; }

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

// ---------------------------------------------------------------- sensor

// One Z sample plus the time its conversion finished (taken from the INT pin).
// False on any I2C or sensor error, or if INT never fires.
static bool hall_read_z(int16_t* z, uint32_t* tUs)
{
  hall_drdy = false;                        // clear before starting a conversion
  int s = hall_send_command(HALL_SINGLE | HALL_Z);
  if (s < 0 || (s & STATUS_ERROR_BIT)) return false;

  uint32_t wait = micros();
  while (!hall_drdy)
  {
    if (micros() - wait > DRDY_TIMEOUT_US)
    {
      hall_send_command(HALL_EXIT);         // INT stuck or conversion lost: take the sensor out of its mode
      return false;
    }
  }
  *tUs = hall_drdy_us;

  uint16_t r[4] = {};
  s = hall_read_measurement(r, HALL_Z);
  if (s < 0 || (s & STATUS_ERROR_BIT)) return false;

  *z = (int16_t)r[0];
  return true;
}

static bool button() { return digitalRead(USER_BTN) == LOW; }

// Blocks until `cycles` oscillation cycles have been timed. Returns the mean
// period in seconds, 0 on timeout, or -1 if B1 was pressed (when abortOnButton).
static float measure_period(uint8_t cycles, bool abortOnButton)
{
  PeriodMeter meter(MIN_SWING, cycles);
  uint32_t start = millis();

  while (millis() - start < TIMEOUT_MS)
  {
    if (abortOnButton && button()) return -1;

    int16_t z;
    uint32_t t;
    if (hall_read_z(&z, &t) &&              // failed reads are skipped, never fed to the meter
        meter.addSample(z, t) &&
        meter.cyclesTimed() >= cycles)
    {
      return meter.periodSeconds();
    }
  }
  return 0;
}

// ---------------------------------------------------------------- display

// Up to four lines on pages 0, 2, 4, 6. The OLED font has letters, digits and . - : ! only.
static void show(const String& a, const String& b = "", const String& c = "", const String& d = "")
{
  oled_clear();
  oled_print(0, 0, a.c_str());
  oled_print(0, 2, b.c_str());
  oled_print(0, 4, c.c_str());
  oled_print(0, 6, d.c_str());
  oled_flush();                             // slow (~25 ms), so only call it between measurements
}

static void wait_button()                   // waits for a press and release
{
  while (!button()) {}
  delay(30);
  while (button()) {}
  delay(30);
}

// ---------------------------------------------------------------- flash storage

static uint32_t bits(float f) { uint32_t u; memcpy(&u, &f, sizeof u); return u; }
static uint32_t cal_check(const Cal& c) { return c.magic ^ bits(c.a) ^ bits(c.b) ^ 0x5A5A5A5Au; }

static bool cal_load()
{
  memcpy(&cal, (const void*)CAL_ADDR, sizeof cal);
  cal_valid = cal.magic == CAL_MAGIC && cal.check == cal_check(cal) && cal.a > 0;
  return cal_valid;
}

// Erases the sector and writes the 16-byte record. The CPU stalls for ~1 s during the erase.
static bool cal_save()
{
  cal.magic = CAL_MAGIC;
  cal.check = cal_check(cal);

  FLASH_EraseInitTypeDef erase = {};
  erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
  erase.Sector       = FLASH_SECTOR_7;
  erase.NbSectors    = 1;
  erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;       // 2.7-3.6 V: 32-bit programming
  uint32_t sectorError = 0;

  HAL_FLASH_Unlock();
  bool ok = HAL_FLASHEx_Erase(&erase, &sectorError) == HAL_OK;

  const uint32_t* w = (const uint32_t*)&cal;
  for (uint32_t i = 0; ok && i < sizeof cal / 4; i++)
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CAL_ADDR + 4 * i, w[i]) == HAL_OK;

  HAL_FLASH_Lock();
  return ok;
}

// ---------------------------------------------------------------- calibration

// Least-squares line y = a*x + b. False if the fit is unusable.
static bool fit_line(const float* x, const float* y, int n, float* a, float* b, float* r2)
{
  float mx = 0, my = 0;
  for (int i = 0; i < n; i++) { mx += x[i]; my += y[i]; }
  mx /= n; my /= n;

  float sxx = 0, sxy = 0, syy = 0;
  for (int i = 0; i < n; i++)
  {
    float dx = x[i] - mx, dy = y[i] - my;
    sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
  }
  if (sxx <= 0) return false;

  *a  = sxy / sxx;
  *b  = my - *a * mx;
  *r2 = syy > 0 ? (sxy * sxy) / (sxx * syy) : 1.0f;
  return *a > 0;
}

static bool calibrate()
{
  float m[CAL_N], t2[CAL_N];

  for (int i = 0; i < CAL_N; i++)
  {
    String load = String(CAL_MASSES_G[i], 1) + " g";
    show("Cal " + String(i + 1) + " of " + String(CAL_N), "Load " + load, "Press B1 then", "pull plate down");
    Serial.println("Point " + String(i + 1) + ": load " + load + ", press B1, then pull the plate down");
    wait_button();

    show("Measuring", "Load " + load);
    float T = measure_period(CAL_CYCLES, false);
    if (T <= 0)
    {
      show("No oscillation", "Try again");
      delay(1500);
      i--;                                  // repeat this point
      continue;
    }

    m[i]  = CAL_MASSES_G[i];
    t2[i] = T * T;
    Serial.println("  T = " + String(T, 5) + " s   T2 = " + String(t2[i], 6));
    show("T " + String(T, 5), "T2 " + String(t2[i], 5), "Next point");
    delay(1500);
  }

  float a, b, r2;
  if (!fit_line(m, t2, CAL_N, &a, &b, &r2))
  {
    show("Fit failed", "Check masses");
    delay(2000);
    return false;
  }

  float se = 0;                             // RMS error of the fit, in grams
  for (int i = 0; i < CAL_N; i++)
  {
    float e = (t2[i] - b) / a - m[i];
    se += e * e;
  }
  float rms = sqrtf(se / CAL_N);

  cal.a = a;
  cal.b = b;
  cal_valid = true;

  show("Saving");
  bool saved = cal_save();

  Serial.println("Fit: T2 = " + String(a, 7) + " * m + " + String(b, 6) + "   R2 = " + String(r2, 6));
  Serial.println("RMS residual " + String(rms, 3) + " g   spring k = " + String(39.478f / (a * 1000.0f), 2)
                 + " N/m   base mass = " + String(b / a, 1) + " g   " + (saved ? "saved" : "SAVE FAILED"));

  show("Cal done", "R2 " + String(r2, 5), "RMS " + String(rms, 2) + " g", saved ? "Saved to flash" : "Save failed");
  delay(3000);
  return true;
}

// Loads the saved fit, or calibrates if there is none or B1 is held after reset.
static void begin_scale()
{
  pinMode(USER_BTN, INPUT);

  bool force = false;
  if (cal_load())
  {
    show("Using saved cal", "Hold B1 to", "recalibrate");
    uint32_t t0 = millis();
    while (millis() - t0 < BOOT_WINDOW_MS && !force) force = button();
    if (force) { while (button()) {} delay(30); }
  }

  if (!cal_valid || force)
    while (!calibrate()) {}
}

// ---------------------------------------------------------------- arduino

void setup() 
{
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  if (!oled_init())
  {
    Serial.println("OLED Setup failed. Please Reset.");
    while (true);
  }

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

  begin_scale();
}

void loop()
{
  float T = measure_period(MEASURE_CYCLES, true);

  if (T < 0)                                // B1 pressed: recalibrate
  {
    while (button()) {}
    delay(30);
    while (!calibrate()) {}
    return;
  }

  if (T == 0)
  {
    show("No oscillation");
    return;
  }

  float mass = (T * T - cal.b) / cal.a;
  show("Mass", String(mass, 2) + " g", "T " + String(T, 4));
  Serial.println("T = " + String(T, 5) + " s   mass = " + String(mass, 2) + " g");
}
