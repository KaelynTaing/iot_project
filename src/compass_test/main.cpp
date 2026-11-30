#include <Arduino.h>
#define COMPASS_UNIT 2
// compass_test.ino - run this FIRST when the compass arrives (no LoRa needed).
// 1) finds the chip (0x0D or 0x1E)  2) prints raw values  3) after ~15 s of slowly spinning the board flat
// through a full circle, prints the heading. Point the board at a phone compass app's north to check it.
#include "config.h"
#include "compass.h"

void setup()
{
  Serial.begin(115200);
  delay(1000);
  Wire.begin(PIN_SDA, PIN_SCL);
  Serial.println("I2C scan:");
  for (uint8_t a = 1; a < 127; a++)
    if (i2cPing(a))
      Serial.printf("  found 0x%02X\n", a);
  if (!compassBegin())
  {
    Serial.println("No compass at 0x0D/0x1E/0x2C. Check SDA/SCL/3V3/GND and solder joints.");
    while (1)
      delay(1000);
  }
  Serial.printf("Compass chip at 0x%02X (%s)\n", compassAddr, compassAddr == 0x0D ? "QMC5883L" : compassAddr == 0x2C ? "QMC5883P"
                                                                                                                     : "HMC5883L");
  if (compassAddr == 0x2C)
  { // diagnostic: read back the chip's registers
    uint8_t id = 0, st = 0, c1 = 0, c2 = 0, ax = 0;
    i2cRead8(0x2C, 0x00, id);
    i2cRead8(0x2C, 0x09, st);
    i2cRead8(0x2C, 0x0A, c1);
    i2cRead8(0x2C, 0x0B, c2);
    i2cRead8(0x2C, 0x29, ax);
    Serial.printf("QMC5883P regs: id(0x00)=0x%02X (want 0x80)  status(0x09)=0x%02X  ctrl1(0x0A)=0x%02X (want 0xCF)  ctrl2(0x0B)=0x%02X (want 0x08)  axis(0x29)=0x%02X\n", id, st, c1, c2, ax);
  }
  Serial.println("Slowly rotate the board flat through 360 degrees for 15 s...");
}

void loop()
{
  float h = compassHeading();
  if (h < 0)
    Serial.println("read failed");
  else
    Serial.printf("heading=%.0f%s\n", h, (h < 10 || h > 350) ? "   <-- NORTH" : "");
  delay(200);
  int16_t x, y, z;
  compassReadRaw(x, y, z);
  Serial.printf("raw %d %d %d  heading=%.0f\n", x, y, z, compassHeading());
}

// RUN TO FIGURE OUT RANGES
// void loop()
// {
//   static uint32_t t0 = millis();
//   int16_t x, y, z;
//   if (compassReadRaw(x, y, z))
//   {
//     if (millis() - t0 < 15000)
//       compassCalibrateSample(x, y);
//     Serial.printf("raw x=%d y=%d z=%d  heading=%.0f  (x range %.0f..%.0f, y range %.0f..%.0f)\n", x, y, z, compassHeading(), cxMin, cxMax, cyMin, cyMax);
//   }
//   else
//     Serial.println("read failed");
//   delay(200);
// }