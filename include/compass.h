// compass.h - minimal driver for the cheap GY-271 style compass. Auto-detects:
//   QMC5883L (I2C 0x0D), HMC5883L (I2C 0x1E) or the newer QMC5883P (I2C 0x2C).  UNTESTED - run compass_test first.
// Heading = direction the sensor's +X arrow points, 0 = magnetic north, clockwise, degrees.
#pragma once
#include <Wire.h>
#include <math.h>
#include "config.h"

// #define COMPASS_OFFSET_DEG 91.0f
// 187
// #define COMPASS_OFFSET_DEG 83.0f // add this if the arrow on the compass board isn't aligned with the servo's "front"
#define DECLINATION_DEG 11.33f // magnetic -> true north correction for your area (optional)
// 11.33

static uint8_t compassAddr = 0; // 0x0D (QMC5883L), 0x1E (HMC5883L) or 0x2C (QMC5883P); 0 = not found
// static float cxMin = 1e9, cxMax = -1e9, cyMin = 1e9, cyMax = -1e9; // running min/max for hard-iron calibration
// static float cxMin = -83.0f, cxMax = 392.0f, cyMin = -284.0f, cyMax = 182.0f;

#ifndef COMPASS_UNIT
#define COMPASS_UNIT 1 // which physical compass: 1 or 2
#endif

#if COMPASS_UNIT == 1
#define COMPASS_OFFSET_DEG 91.0f
static float cxMin = -83.0f, cxMax = 392.0f, cyMin = -284.0f, cyMax = 182.0f;
#else
#define COMPASS_OFFSET_DEG 85.0f // fill in after calibrating compass 2
static float cxMin = -181.0f, cxMax = 376.0f, cyMin = -184.0f, cyMax = 368.0f;
// static float cxMin = -186.0f, cxMax = 398.0f, cyMin = -194.0f, cyMax = 388.0f;
// static float cxMin = 1e9, cxMax = -1e9, cyMin = 1e9, cyMax = -1e9;
#endif

static inline bool i2cWrite(uint8_t a, uint8_t reg, uint8_t v)
{
  Wire.beginTransmission(a);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}
static inline bool i2cPing(uint8_t a)
{
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

static inline bool i2cRead8(uint8_t a, uint8_t reg, uint8_t &v)
{
  Wire.beginTransmission(a);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((int)a, 1) != 1)
    return false;
  v = Wire.read();
  return true;
}

static inline bool compassBegin()
{
  uint8_t id = 0;
  if (i2cPing(0x2C) && i2cRead8(0x2C, 0x00, id) && id == 0x80)
  { // QMC5883P
    compassAddr = 0x2C;
    for (int tries = 0; tries < 3; tries++)
    { // same sequence as the experiments that worked
      i2cWrite(0x2C, 0x0A, 0xCF);
      delay(60);
      i2cWrite(0x2C, 0x0A, 0x01);
      delay(60);
      i2cWrite(0x2C, 0x0B, 0x08);
      delay(20);
      i2cWrite(0x2C, 0x0B, 0x80);
      delay(30);
      i2cWrite(0x2C, 0x0B, 0x00);
      delay(30);
      i2cWrite(0x2C, 0x0A, 0xCF);
      delay(60);
      uint8_t c1 = 0;
      i2cRead8(0x2C, 0x0A, c1);
      if (c1 == 0xCF)
        break;
    }
    return true;
  }
  // if (i2cPing(0x2C) && i2cRead8(0x2C, 0x00, id) && id == 0x80)
  // { // QMC5883P (chip id 0x80)
  //   compassAddr = 0x2C;
  //   i2cWrite(0x2C, 0x0B, 0x80);
  //   delay(10);                  // soft reset
  //   i2cWrite(0x2C, 0x29, 0x06); // axis signs (per datasheet driver)
  //   i2cWrite(0x2C, 0x0A, 0xCF);
  //   delay(50); // continuous, 200 Hz
  //   i2cWrite(0x2C, 0x0B, 0x08);
  //   delay(20); // +-8 gauss, set/reset on
  //   return true;
  // }
  // if (i2cPing(0x0D))
  // {
  //   compassAddr = 0x0D;
  //   i2cWrite(0x0D, 0x0B, 0x01);
  //   i2cWrite(0x0D, 0x09, 0x1D);
  //   return true;
  // } // QMC: reset, 200 Hz continuous
  // if (i2cPing(0x1E))
  // {
  //   compassAddr = 0x1E;
  //   i2cWrite(0x1E, 0x00, 0x70);
  //   i2cWrite(0x1E, 0x01, 0x20);
  //   i2cWrite(0x1E, 0x02, 0x00);
  //   return true;
  // } // HMC: 15 Hz continuous
  return false;
}

static inline bool compassReadRaw(int16_t &x, int16_t &y, int16_t &z)
{
  if (!compassAddr)
    return false;
  uint8_t start = (compassAddr == 0x0D) ? 0x00 : (compassAddr == 0x2C) ? 0x01
                                                                       : 0x03;
  Wire.beginTransmission(compassAddr);
  Wire.write(start);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((int)compassAddr, 6) != 6)
    return false;
  uint8_t d[6];
  for (int i = 0; i < 6; i++)
    d[i] = Wire.read();
  if (compassAddr == 0x0D || compassAddr == 0x2C)
  {
    x = (int16_t)(d[0] | d[1] << 8);
    y = (int16_t)(d[2] | d[3] << 8);
    z = (int16_t)(d[4] | d[5] << 8);
  } // X,Y,Z little-endian (QMC5883L and QMC5883P)
  else
  {
    x = (int16_t)(d[0] << 8 | d[1]);
    z = (int16_t)(d[2] << 8 | d[3]);
    y = (int16_t)(d[4] << 8 | d[5]);
  } // X,Z,Y big-endian
  return true;
}

// Call repeatedly while slowly rotating the board through a full circle (flat) to learn the offsets.
static inline void compassCalibrateSample(int16_t x, int16_t y)
{
  if (x < cxMin)
    cxMin = x;
  if (x > cxMax)
    cxMax = x;
  if (y < cyMin)
    cyMin = y;
  if (y > cyMax)
    cyMax = y;
}
// Returns heading in degrees, or -1 on error. Uses calibration offsets if a full circle has been sampled.
static inline float compassHeading()
{
  int16_t rx, ry, rz;
  if (!compassReadRaw(rx, ry, rz))
    return -1;
  float x = rx, y = ry;
  if (cxMax > cxMin && cyMax > cyMin)
  {
    x -= (cxMax + cxMin) / 2;
    y -= (cyMax + cyMin) / 2;
  }
  float h = atan2f(y, x) * 57.2957795f + COMPASS_OFFSET_DEG + DECLINATION_DEG;
  while (h < 0)
    h += 360;
  while (h >= 360)
    h -= 360;
  return h;
}