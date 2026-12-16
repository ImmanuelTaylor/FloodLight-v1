#pragma once
#include <Arduino.h>
#include "pins.h"
#include "voltage.h"

// ---------- Solar -> battery charger (buck on pin 11, Timer2) ----------
const bool          CHG_INVERT    = false;   // set true if duty 0 = MOSFET ON (inverted stage)
const float         BAT_FULL_REST = 4.10;    // battery is full when the RESTED voltage reaches this
const float         BAT_RESTART   = 3.95;    // restart charging when rested voltage drops to this
const float         CHG_V_LIMIT   = 4.30;    // max voltage allowed WHILE charging
const float         SOLAR_MARGIN  = 0.5;     // solar must exceed battery by this much
const float         HEADROOM      = 0.3;     // volts above battery -> sets max charge current (tune)
const int           CHG_DUTY_MAX  = 200;     // hard duty cap, out of 255
const unsigned long CHARGE_MS     = 60000UL; // charge time before a rest check
const unsigned long SETTLE_MS     = 1000UL;  // MOSFET-off time before reading the real voltage
const unsigned long IDLE_READ_MS  = 1000UL;  // battery read interval when not charging
const unsigned long RETRY_MS      = 5000UL;  // wait before retrying after solar dropped too low

enum ChgState : uint8_t { CHG_IDLE, CHG_CHECK, CHG_CHARGE, CHG_DONE };

ChgState      chgState     = CHG_IDLE;
float         knownVbat    = 0;      // last rested battery voltage (used by the LED indicator)
int           chgDuty      = 0;
unsigned long stateStart   = 0;
unsigned long lastRead     = 0;
unsigned long lockoutUntil = 0;

bool chargerActive() { return chgState == CHG_CHARGE || chgState == CHG_CHECK; }
bool chargerFull()   { return chgState == CHG_DONE; }

void chgWrite(int d) {
  d = constrain(d, 0, 255);
  analogWrite(chgPin, CHG_INVERT ? 255 - d : d);
}

void chgEnter(ChgState s) {
  chgState   = s;
  stateStart = millis();
  lastRead   = millis();
  chgDuty    = 0;
}

void chargerInit() {
  pinMode(chgPin, OUTPUT);
  analogWrite(chgPin, 0);                    // buck MOSFET off at boot
  TCCR2B = (TCCR2B & 0b11111000) | 0x02;     // Timer2 prescaler 8 -> ~3.9 kHz on pins 3 and 11
  knownVbat = readVoltage();                 // MOSFET is off, so this is the real voltage
  chgEnter(CHG_IDLE);
}

void chargeControl() {
  unsigned long now = millis();

  switch (chgState) {

    case CHG_IDLE:
      chgWrite(0);
      if (now - lastRead >= IDLE_READ_MS) {
        lastRead  = now;
        knownVbat = readVoltage();
        if ((long)(now - lockoutUntil) >= 0 &&
            solarVoltage() >= knownVbat + SOLAR_MARGIN) {
          chgEnter(knownVbat >= BAT_FULL_REST ? CHG_DONE : CHG_CHECK);
        }
      }
      break;

    case CHG_CHECK:
      chgWrite(0);                                   // MOSFET off: battery shows its real voltage
      if (now - stateStart >= SETTLE_MS) {
        knownVbat = readVoltage();                   // new known volt
        float vs  = solarVoltage();
        if (knownVbat >= BAT_FULL_REST) {
          chgEnter(CHG_DONE);
        } else if (vs >= knownVbat + SOLAR_MARGIN) {
          chgEnter(CHG_CHARGE);
        } else {
          lockoutUntil = now + RETRY_MS;
          chgEnter(CHG_IDLE);
        }
      }
      break;

    case CHG_CHARGE: {
      float vbat = readVoltage();                    // live value, includes charge-current rise
      float vsol = solarVoltage();

      if (vsol < vbat + SOLAR_MARGIN) {              // solar collapsed under load
        lockoutUntil = now + RETRY_MS;
        chgEnter(CHG_IDLE);
        chgWrite(0);
        break;
      }

      // Output voltage we want: just above the battery, never above the limit
      float vOut = vbat + HEADROOM;
      if (vOut > CHG_V_LIMIT) vOut = CHG_V_LIMIT;

      // Buck: D = Vout / Vsolar  (higher solar -> lower duty)
      int dTarget = (int)(vOut / vsol * 255.0);
      dTarget = constrain(dTarget, 0, CHG_DUTY_MAX);

      // Soft start from the zero-current duty of the known battery voltage
      if (chgDuty <= 0) chgDuty = constrain((int)(knownVbat / vsol * 255.0), 0, dTarget);

      if (chgDuty > dTarget)      chgDuty = dTarget;   // solar rose: cut duty immediately
      else if (chgDuty < dTarget) chgDuty += 1;        // otherwise ramp up gently

      chgWrite(chgDuty);

      // After 1 minute pause the MOSFET and read the real battery voltage
      if (now - stateStart >= CHARGE_MS) chgEnter(CHG_CHECK);
      break;
    }

    case CHG_DONE:
      chgWrite(0);
      if (now - lastRead >= IDLE_READ_MS) {
        lastRead  = now;
        knownVbat = readVoltage();
        if (knownVbat <= BAT_RESTART) chgEnter(CHG_IDLE);
      }
      break;
  }
}