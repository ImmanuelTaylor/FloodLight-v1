#pragma once
#include <Arduino.h>
#include "pins.h"

// ---------- Light control (button + IR share one brightness) ----------
// Button cycle: OFF -> 25 -> 50 -> 75 -> 100 -> OFF ...
const uint8_t  BTN_STEPS = 5;
const uint8_t  stepLevel[BTN_STEPS] = {0, 25, 50, 75, 100};
const uint16_t DEBOUNCE_MS = 50;

int     pwmLevel = 0;      // current brightness in %, the only value that drives the light
uint8_t btnStep  = 0;      // position in the button cycle (0 = start / off)

// button debounce state
bool          btnRaw     = false;
bool          btnStable  = false;
unsigned long btnChanged = 0;

int percent(int pwm)
{
  return (pwm * 255) / 100;
}

void lightInit() {
  pinMode(led1, OUTPUT);
  pinMode(led2, OUTPUT);
  pinMode(led3, OUTPUT);
  pinMode(led4, OUTPUT);
  pinMode(fdlg, OUTPUT);
  pinMode(but, INPUT);

  digitalWrite(led1, LOW);
  digitalWrite(led2, LOW);
  digitalWrite(led3, LOW);
  digitalWrite(led4, LOW);
  analogWrite(fdlg, 0);
}

// Called by the IR remote: overrides the level and restarts the button cycle
void lightSetFromIR(int level) {
  pwmLevel = level;
  btnStep  = 0;            // next button press -> 25%
}

// Called on each button press: button overrides whatever IR set
void lightButtonPressed() {
  btnStep  = (btnStep + 1) % BTN_STEPS;
  pwmLevel = stepLevel[btnStep];
}

void lightControl() {
  // non-blocking debounce
  bool raw = digitalRead(but);
  if (raw != btnRaw) {
    btnRaw     = raw;
    btnChanged = millis();
  }
  if ((millis() - btnChanged) > DEBOUNCE_MS && raw != btnStable) {
    btnStable = raw;
    if (btnStable) lightButtonPressed();   // act on press
  }

  analogWrite(fdlg, percent(pwmLevel));
}