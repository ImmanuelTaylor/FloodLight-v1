#include "pins.h"
#include "voltage.h"
#include "temperature.h"
#include "light.h"
#include "ir_remote.h"
#include "charger.h"
#include "charge_led.h"

const unsigned long CHARGER_STEP_MS = 100;    // charger update rate (same pace as before)
const unsigned long PRINT_MS        = 1000;   // serial status interval

unsigned long lastCharger = 0;
unsigned long lastPrint   = 0;


void setup() {
  Serial.begin(9600);

  pinMode(vPin, INPUT);
  pinMode(sPin, INPUT);

  lightInit();
  irInit();
  chargerInit();      // must come before chargeLedInit()
  chargeLedInit();
}

void loop() {
  unsigned long now = millis();

  irRemote();         // IR can override the light level
  lightControl();     // button + PWM on pin 3

  if (now - lastCharger >= CHARGER_STEP_MS) {
    lastCharger = now;
    chargeControl();  // charger state machine
  }

  chargeLedUpdate();  // LED indicator (non-blocking)

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    Serial.print("Duty: ");    Serial.println(chgDuty);
    Serial.print("temp: ");    Serial.println(temp());
    Serial.print("Battery :"); Serial.println(knownVbat);
    Serial.print("Solar :");   Serial.println(solarVoltage());
    Serial.print("State: ");   Serial.println(chgState);   // 0 IDLE, 1 CHECK, 2 CHARGE, 3 DONE
  }
}