#pragma once
#include <Arduino.h>
#include "pins.h"

// ---------- NTC temperature ----------
const float SERIES_RESISTOR = 10000.0;
const float NOMINAL_RESISTANCE = 10000.0;
const float NOMINAL_TEMP = 25.0;
const float BETA = 3950.0;

int temp()
{
  analogReference(DEFAULT);
  int adc = analogRead(ntcPin);

  if (adc <= 0 || adc >= 1023) {
    Serial.println("NTC reading out of range");
    delay(1000);
    return;
  }
  float ntcResistance = SERIES_RESISTOR * (1023.0 / adc - 1.0);
  float steinhart;
  steinhart = ntcResistance / NOMINAL_RESISTANCE;
  steinhart = log(steinhart);
  steinhart /= BETA;
  steinhart += 1.0 / (NOMINAL_TEMP + 273.15);
  steinhart = 1.0 / steinhart;
  steinhart -= 273.15;

  return steinhart;
}