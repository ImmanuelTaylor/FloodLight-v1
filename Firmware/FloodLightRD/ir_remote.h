#pragma once
#define IR_USE_AVR_TIMER1          // must come before the IRremote include
#include <IRremote.hpp>
#include "pins.h"
#include "light.h"

// ---------- IR remote ----------
uint32_t remote = 0;

void irInit() {
  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);
}

void irRemote() {
  if (IrReceiver.decode()) {

    remote = IrReceiver.decodedIRData.command;

    Serial.print("Command: 0x");
    Serial.println(remote, HEX);

    switch (remote) {
      case 0x43:
        lightSetFromIR(100);
        break;

      case 0x0D:
        lightSetFromIR(0);
        break;

      case 0x08:
        lightSetFromIR(50);
        break;

      case 0x5A:
        lightSetFromIR(80);
        break;
    }

    IrReceiver.resume();
  }
}