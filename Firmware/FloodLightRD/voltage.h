#pragma once
#include <Arduino.h>
#include "pins.h"

// ---------- Voltage measurement ----------
const float DIV_RATIOv = 5.7;      // battery divider
const float DIV_RATIOs = 11.1;     // solar divider
float vref = 1.084;                // internal reference, calibrate with a multimeter
const uint8_t SAMPLES = 16;

float readVoltage() {
  analogReference(INTERNAL);
  analogRead(vPin);
  delayMicroseconds(500);

  uint32_t sum = 0;
  for (uint8_t i = 0; i < SAMPLES; i++) {
    sum += analogRead(vPin);
  }
  float adc = sum / (float)SAMPLES;

  float vPinVolts = adc * vref / 1023.0;
  return vPinVolts * DIV_RATIOv;
}

float solarVoltage() {
  analogReference(INTERNAL);
  analogRead(sPin);
  delayMicroseconds(500);

  uint32_t sum = 0;
  for (uint8_t i = 0; i < SAMPLES; i++) {
    sum += analogRead(sPin);
  }
  float adc = sum / (float)SAMPLES;

  float vPinVolts = adc * vref / 1023.0;
  return vPinVolts * DIV_RATIOs;
}