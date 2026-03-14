#pragma once
#include "MQUnifiedsensor.h"

/**
 * MQEnvShim.h
 * Adds setTemperature()/setHumidity() to MQUnifiedsensor for MQ-4 and MQ-135.
 * IMPORTANT: In your MQUnifiedsensor.cpp, readSensor() ADDS the 'correctionFactor' to the ratio.
 * To apply a multiplicative environmental correction (k), we:
 *   1) read raw ppm with correctionFactor = 0.0
 *   2) return ppm * pow(k, b)
 */

// -------- Correction models (start points; tune with your calibration) --------

// MQ-135 temperature/humidity correction (community curve; clamp to sane range)
static float mq135Correction(float tempC, float humPct) {
  float cf = 0.00035f * tempC * tempC - 0.02718f * tempC + 1.39538f - 0.0018f * (humPct - 33.0f);
  if (cf < 0.6f) cf = 0.6f;
  if (cf > 1.5f) cf = 1.5f;
  return cf;
}

// MQ-4 (CH4) — generally less RH sensitive; very light compensation to start.
// Refine this with your own data if you see drift vs. T/RH.
static float mq4Correction(float tempC, float humPct) {
  float cf = 1.0f;
  if (humPct > 70)      cf *= 1.05f;
  else if (humPct < 30) cf *= 0.95f;
  cf *= (1.0f + 0.001f * (tempC - 25.0f)); // tiny temp tilt
  return cf;
}

// ----------------------- Shims with env setters -----------------------

class MQ4WithEnv : public MQUnifiedsensor {
public:
  using MQUnifiedsensor::MQUnifiedsensor;

  void setTemperature(float t) { _t = t; }
  void setHumidity(float h)    { _h = h; }

  // Apply env compensation multiplicatively on PPM: ppm *= k^b
  float readSensor(bool isMQ303A = false) {
    float raw = MQUnifiedsensor::readSensor(isMQ303A, 0.0f);
    float k   = mq4Correction(_t, _h);
    return raw * pow(k, this->getB());
  }

private:
  float _t = 25.0f;
  float _h = 50.0f;
};

class MQ135WithEnv : public MQUnifiedsensor {
public:
  using MQUnifiedsensor::MQUnifiedsensor;

  void setTemperature(float t) { _t = t; }
  void setHumidity(float h)    { _h = h; }

  float readSensor(bool isMQ303A = false) {
    float raw = MQUnifiedsensor::readSensor(isMQ303A, 0.0f);
    float k   = mq135Correction(_t, _h);
    return raw * pow(k, this->getB());
  }

private:
  float _t = 25.0f;
  float _h = 50.0f;
};
