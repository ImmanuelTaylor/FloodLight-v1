/*
  MPPT synchronous buck charger - final firmware
  ATmega328P, 5 V, 8 MHz (choose the 8 MHz board option so F_CPU is 8000000)
  Solar panel (6-7 V)  ->  1S Li-ion battery (3.0 - 4.2 V)

  Pins (edit below if you wired differently):
    D9   (OC1A) -> IR2104 IN
    D10         -> IR2104 SD   (HIGH = run, 10k pull-down to GND)
    A0          -> panel divider    100k : 10k
    A1          -> battery divider   47k : 10k
    A2          -> ACS712-5A OUT  (ACS712 powered from the same 5 V rail)
    D13         -> status LED (on while charging)

  ADC reference:
    The dividers are made for the 1.1 V internal reference. The ACS712
    output (about 2.5 V) needs the 5 V reference. The code alternates the
    reference every 20 ms: one cycle reads panel + battery (1.1 V ref), the
    next reads the ACS712 (5 V ref). Each reading is therefore taken after
    the reference has had 20 ms to settle.

  ACS712:
    It is ratiometric. Its output and the ADC reference both follow the
    same 5 V rail, so a rail that is not exactly 5.00 V cancels out.
    The zero-current level is measured at power-up with the converter off.
    Calibrate ISENSE_GAIN once against a multimeter.

  Before first use:
    - Upload with the 5 V rail disconnected from the board if USB is plugged in.
    - First run with BENCH_TEST 1 on a bench supply and a 10 ohm / 10 W
      resistor as the load (no battery).
*/

#include <avr/wdt.h>

// Enable only on a bare chip or Optiboot board. Old Nano clone bootloaders
// can hang in a watchdog reset loop.
#define USE_WDT 0

// 1 = bench test: no battery needed, output held at 3.5 V, 1 A limit.
#define BENCH_TEST 0

// ---------------- Pins ----------------
const uint8_t PIN_PWM    = 9;
const uint8_t PIN_SD     = 10;
const uint8_t PIN_VIN    = A1;
const uint8_t PIN_VBAT   = A2;
const uint8_t PIN_ISENSE = A3;
const uint8_t PIN_LED    = 5;

// ---------------- PWM ----------------
const uint16_t PWM_TOP   = F_CPU / 50000UL;           // 8 MHz / 160 = 50 kHz
const uint16_t DUTY_MAX  = (PWM_TOP * 85UL) / 100;    // 85 %  (136 at 8 MHz)
const uint16_t DUTY_MIN  = PWM_TOP / 32;              // about 3 %
const uint8_t  MPPT_STEP = 1;       // duty counts per perturbation

// ---------------- Charger settings ----------------
#if BENCH_TEST
const float V_CV = 3.50;            // bench: hold 3.5 V on a resistor
const float I_MAX = 1.00;
#else
const float V_CV = 4.20;            // constant-voltage target
const float I_MAX = 2.00;           // A. Use 3.0 for a 15 W panel if the BMS allows it
#endif
const float V_RECHARGE = 4.05;      // start charging only below this
const float V_PRECHG   = 3.00;      // below this use the pre-charge current
const float V_DEAD     = 2.50;      // below this do not charge
const float V_LOST     = 2.00;      // battery disconnected while charging
const float V_FAULT    = 4.30;      // hard over-voltage fault
const float I_PRE      = 0.20;      // A, pre-charge current
const float I_TERM     = 0.15;      // A, end-of-charge current
const float I_FAULT    = I_MAX * 1.4f;   // hard over-current fault
const float VIN_MIN    = 4.50;      // panel collapse threshold
const float VIN_START  = 5.50;      // panel must exceed this to start

// ---------------- ADC scaling ----------------
const float VREF_INT    = 1.100;                 // internal reference, volts
const float VBAT_RATIO  = (47.0f + 10.0f) / 10.0f;
const float VIN_RATIO   = (100.0f + 10.0f) / 10.0f;
const float VBAT_GAIN   = 1.000;                 // calibrate against a multimeter
const float VIN_GAIN    = 1.000;
const float ISENSE_GAIN = 1.000;                 // calibrate against a multimeter
// ACS712-05B: 185 mV per amp at 5 V, ratiometric to the ADC reference
const float COUNTS_PER_A = 1023.0f * 0.185f / 5.0f;

enum State { IDLE, CHARGING, DONE, FAULT };
State state = IDLE;

float vin = 0, vbat = 0, ibat = 0;
float zeroCounts = 512.0f;
bool sensorOk = false;
uint8_t phase = 0;                 // 0 = read panel/battery, 1 = read ACS712

uint16_t duty = 0;
float lastP = 0;
int8_t dir = 1;
bool cvMode = false;
uint16_t termCount = 0;
uint32_t retryAt = 0;

// ---------------- Measurements ----------------
float avgADC(uint8_t pin, uint8_t n) {
  analogRead(pin);                       // discard first conversion after a channel change
  uint32_t s = 0;
  for (uint8_t i = 0; i < n; i++) s += analogRead(pin);
  return (float)s / n;
}

// If you already have your own battery-voltage routine, replace the body
// of readVbat() with it. Keep the INTERNAL reference selected inside it.
float readVbat() { return avgADC(PIN_VBAT, 16) * VREF_INT / 1023.0f * VBAT_RATIO * VBAT_GAIN; }
float readVin()  { return avgADC(PIN_VIN, 16)  * VREF_INT / 1023.0f * VIN_RATIO  * VIN_GAIN; }

// Zero-current level of the ACS712 (call only while the converter is off)
void calibrateZero() {
  analogReference(DEFAULT);
  delay(300);
  float s = 0;
  for (uint8_t k = 0; k < 8; k++) {
    s += avgADC(PIN_ISENSE, 32);
    delay(5);
  }
  zeroCounts = s / 8.0f;
  sensorOk = (zeroCounts > 470.0f && zeroCounts < 555.0f);   // about 2.3 - 2.7 V
}

// ---------------- Converter control ----------------
void stopConverter() {
  digitalWrite(PIN_SD, LOW);        // both gate drivers off
  OCR1A = 0;
  duty = 0;
}

void stepDuty(int16_t d) {
  int16_t nd = (int16_t)duty + d;
  if (nd < (int16_t)DUTY_MIN) nd = DUTY_MIN;
  if (nd > (int16_t)DUTY_MAX) nd = DUTY_MAX;
  duty = (uint16_t)nd;
  OCR1A = duty;
}

void startConverter() {
  float d = (vbat > V_DEAD) ? PWM_TOP * vbat / vin : DUTY_MIN;   // ideal duty = Vout / Vin
  if (d < DUTY_MIN) d = DUTY_MIN;
  if (d > DUTY_MAX) d = DUTY_MAX;
  duty = (uint16_t)d;
  OCR1A = duty;
  digitalWrite(PIN_SD, HIGH);
  cvMode = false;
  lastP = 0;
  dir = 1;
  termCount = 0;
  state = CHARGING;
}

bool batteryReady() {
#if BENCH_TEST
  return vbat < V_RECHARGE;
#else
  return (vbat > V_DEAD && vbat < V_RECHARGE);
#endif
}

void charge(uint32_t now) {
  static uint32_t tMppt = 0;

#if !BENCH_TEST
  if (vbat < V_LOST) {                      // battery not connected
    stopConverter();
    state = IDLE;
    retryAt = now + 5000;
    return;
  }
#endif

  float ilim = (vbat < V_PRECHG) ? I_PRE : I_MAX;
  bool mpptTick = (now - tMppt >= 100);
  if (mpptTick) tMppt = now;

  if (vbat > V_CV) {                        // constant voltage
    cvMode = true;
    stepDuty(-1);
    lastP = 0;
  } else if (ibat > ilim) {                 // constant current
    stepDuty(-2);
    lastP = 0;
  } else if (vin < VIN_MIN) {               // panel collapsing
    stepDuty(-3);
    lastP = 0;
    if (duty <= DUTY_MIN) {
      stopConverter();
      state = IDLE;
      retryAt = now + 5000;
    }
  } else if (cvMode) {                      // hold the CV level
    if (vbat < V_CV - 0.02f) stepDuty(+1);
  } else if (mpptTick) {                    // perturb and observe
    float p = vbat * ibat;
    if (p < lastP) dir = -dir;
    lastP = p;
    stepDuty(dir * MPPT_STEP);
  }

  // End of charge: low current held in CV for 30 s (control runs every 40 ms)
  if (cvMode && ibat < I_TERM) {
    if (++termCount > 750) {
      stopConverter();
      state = DONE;
    }
  } else {
    termCount = 0;
  }
}

void control(uint32_t now) {
  switch (state) {
    case FAULT:
      stopConverter();
      if (vin < 3.0) state = IDLE;          // panel dark: clear at next sunrise
      break;
    case IDLE:
      stopConverter();
      if (now >= retryAt && vin > VIN_START && batteryReady()) startConverter();
      break;
    case DONE:
      stopConverter();
      if (vbat < V_RECHARGE) state = IDLE;
      break;
    case CHARGING:
      charge(now);
      break;
  }
}

void setup() {
  pinMode(PIN_SD, OUTPUT);
  digitalWrite(PIN_SD, LOW);                // converter off first
  pinMode(PIN_PWM, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED,HIGH);

  // Timer1: fast PWM, TOP = ICR1, no prescaler, output on OC1A (D9)
  TCCR1A = _BV(COM1A1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
  ICR1 = PWM_TOP - 1;
  OCR1A = 0;

  Serial.begin(9600);                      // 38400 is accurate at 8 MHz
  Serial.print(F("F_CPU=")); Serial.print(F_CPU);
  Serial.print(F("  PWM kHz=")); Serial.println(F_CPU / PWM_TOP / 1000UL);
  calibrateZero();
  if (!sensorOk) Serial.println(F("ACS712 not reading near 2.5 V - check wiring"));

  analogReference(INTERNAL);                // start on the 1.1 V reference
  delay(30);                                // let AREF settle
  phase = 0;

#if USE_WDT
  wdt_enable(WDTO_250MS);
#endif
}

void loop() {
#if USE_WDT
  wdt_reset();
#endif

  static uint32_t tLoop = 0, tPrint = 0;
  uint32_t now = millis();
  if (now - tLoop < 20) return;
  tLoop = now;

  if (!sensorOk) { stopConverter(); return; }

  if (phase == 0) {
    // Panel and battery, 1.1 V reference
    vin  = readVin();
    vbat = readVbat();
    analogReference(DEFAULT);               // settles during the next 20 ms
    phase = 1;

    if (state != FAULT && vbat > V_FAULT) {
      stopConverter();
      state = FAULT;
    }
    return;
  }

  // ACS712, 5 V reference
  float rawI = avgADC(PIN_ISENSE, 32);
  analogReference(INTERNAL);                // settles during the next 20 ms
  phase = 0;

  // Track slow zero drift while the converter is off
  if (state != CHARGING && fabs(rawI - zeroCounts) < 10.0f)
    zeroCounts += 0.02f * (rawI - zeroCounts);

  ibat = (rawI - zeroCounts) / COUNTS_PER_A * ISENSE_GAIN;

  if (state != FAULT && (vbat > V_FAULT || ibat > I_FAULT)) {
    stopConverter();
    state = FAULT;
  }

  control(now);
  digitalWrite(PIN_LED, state == CHARGING);

  if (now - tPrint >= 500) {
    tPrint = now;
    Serial.print(F("Vin="));   Serial.print(vin, 2);
    Serial.print(F(" Vbat=")); Serial.print(vbat, 3);
    Serial.print(F(" I="));    Serial.print(ibat, 3);
    Serial.print(F(" P="));    Serial.print(vbat * ibat, 2);
    Serial.print(F(" duty=")); Serial.print(duty);
    Serial.print(F(" zero=")); Serial.print(zeroCounts, 1);
    Serial.print(F(" state=")); Serial.println((int)state);
  }
}