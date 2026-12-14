#pragma once
#include <Arduino.h>
#include "pins.h"
#include "charger.h"

// ---------- Charge / battery level indicator (4 LEDs) ----------
// Uses charger.h's knownVbat (rested voltage), never the live charging voltage.
const float    V_BLINK     = 2.95;                 // LED1 starts blinking
const float    V_LED_ON[4] = {3.1, 3.4, 3.7, 4.0}; // LED1..LED4 become solid
const uint16_t SWEEP_MS    = 400;                  // charging animation speed
const uint16_t BLINK_MS    = 500;                  // blink speed

const uint8_t ledPins[4] = {led1, led2, led3, led4};

uint8_t       sweepStep = 0;
bool          blinkOn   = false;
unsigned long lastSweep = 0;
unsigned long lastBlink = 0;

// Number of solid LEDs for a battery voltage (0..4)
uint8_t solidCount(float v) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (v >= V_LED_ON[i]) n = i + 1;
  }
  return n;
}

void ledsShow(uint8_t mask) {
  for (uint8_t i = 0; i < 4; i++) {
    digitalWrite(ledPins[i], (mask >> i) & 1);
  }
}

void chargeLedInit() {
  for (uint8_t i = 0; i < 4; i++) pinMode(ledPins[i], OUTPUT);
  ledsShow(0);
}

void chargeLedUpdate() {
  unsigned long now = millis();

  // shared blink clock
  if (now - lastBlink >= BLINK_MS) {
    lastBlink = now;
    blinkOn = !blinkOn;
  }

  uint8_t n    = solidCount(knownVbat);
  uint8_t cur  = (n > 0) ? n - 1 : 0;   // LED index of the current level
  uint8_t mask = 0;

  if (chargerFull()) {
    // Battery full: LED1-3 solid, LED4 blinks
    mask = 0b0111;
    if (blinkOn) mask |= 0b1000;
  }
  else if (chargerActive()) {
    // Charging (including the 1 s rest check, so the animation never stops):
    // LEDs below the current level stay solid, then cur -> LED4 lights step by step
    if (now - lastSweep >= SWEEP_MS) {
      lastSweep = now;
      sweepStep = (sweepStep + 1) % (5 - cur);
    }
    uint8_t k = sweepStep % (5 - cur);
    mask = (1 << cur) - 1;
    if (k <= 3 - cur) {
      mask |= ((1 << (cur + k + 1)) - 1) & ~((1 << cur) - 1);
    }
  }
  else {
    // Not charging: show battery level as solid LEDs
    if (n > 0) {
      mask = (1 << n) - 1;
    } else if (knownVbat >= V_BLINK && blinkOn) {
      mask = 0b0001;                       // low battery: LED1 blinks
    }
  }

  ledsShow(mask);
}