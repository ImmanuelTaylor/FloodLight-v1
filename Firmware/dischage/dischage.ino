
#include <EEPROM.h>

#define fdlg 3
#define ntcPin A0
#define vPin A1

// ---------- Settings ----------
const float SERIES_RESISTOR   = 10000.0;
const float NOMINAL_RESISTANCE = 10000.0;
const float NOMINAL_TEMP      = 25.0;
const float BETA              = 3950.0;

const float DIV_RATIOv = 5.7;     // battery voltage divider ratio
const float vref       = 1.084;   // internal reference (calibrate)
const uint8_t SAMPLES  = 16;

const float    BAT_STOP_V      = 3.0;                 // stop output and logging at this voltage
const uint16_t LOG_INTERVAL_MIN = 6;                  // record every 6 minutes

// ---------- EEPROM layout ----------
const uint16_t EE_COUNT      = 0;    // uint16 record count (addr 0-1)
const uint16_t EE_DONE       = 2;    // uint8 stop flag (addr 2)
const uint16_t EE_REC_START  = 4;    // records start here
const uint8_t  REC_SIZE      = 6;    // int16 temp, uint16 bat (mV), uint16 tim (min)
const uint16_t EE_MAX_RECORDS = (1024 - EE_REC_START) / REC_SIZE;   // 170

// ---------- State ----------
uint16_t logCount = 0;
bool     logDone  = false;
uint16_t nextLogMin = LOG_INTERVAL_MIN;   // next record time in minutes
uint16_t baseMin = 0;                     // minutes already elapsed before this boot
unsigned long bootMs = 0;                 // millis() at power-up

// ---------- Time (millis-based minute counter) ----------
uint32_t runMinutes() {
  return baseMin + (millis() - bootMs) / 60000UL;
}

// ---------- Sensors ----------
int temp() {
  analogReference(DEFAULT);
  int adc = analogRead(ntcPin);

  if (adc <= 0 || adc >= 1023) {
    return -999;   // out of range
  }

  float ntcResistance = SERIES_RESISTOR * (1023.0 / adc - 1.0);
  float steinhart = ntcResistance / NOMINAL_RESISTANCE;
  steinhart = log(steinhart);
  steinhart /= BETA;
  steinhart += 1.0 / (NOMINAL_TEMP + 273.15);
  steinhart = 1.0 / steinhart;
  steinhart -= 273.15;

  return (int)steinhart;
}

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

// ---------- EEPROM logging ----------
void logInit() {
  EEPROM.get(EE_COUNT, logCount);
  if (logCount > EE_MAX_RECORDS) logCount = 0;     // blank EEPROM reads 0xFFFF
  logDone = (EEPROM.read(EE_DONE) == 1);

  if (logCount > 0) {
    // Resume time from the last saved record so a reset does not restart the clock
    uint16_t addr = EE_REC_START + (logCount - 1) * REC_SIZE;
    uint16_t lastTim;
    EEPROM.get(addr + 4, lastTim);
    baseMin = lastTim;
    nextLogMin = lastTim + LOG_INTERVAL_MIN;
  } else {
    baseMin = 0;
    nextLogMin = LOG_INTERVAL_MIN;
  }
  bootMs = millis();
}

void logRecord(float vBat) {
  if (logCount >= EE_MAX_RECORDS) {
    logDone = true;
    EEPROM.update(EE_DONE, 1);
    return;
  }

  int16_t  t  = (int16_t)temp();
  uint16_t mv = (uint16_t)(vBat * 1000.0);
  uint16_t tim = nextLogMin;
  uint16_t addr = EE_REC_START + logCount * REC_SIZE;

  EEPROM.put(addr, t);
  EEPROM.put(addr + 2, mv);
  EEPROM.put(addr + 4, tim);

  logCount++;
  EEPROM.put(EE_COUNT, logCount);
}

void dumpLog() {
  Serial.println(F("--- log start ---"));
  for (uint16_t i = 0; i < logCount; i++) {
    uint16_t addr = EE_REC_START + i * REC_SIZE;
    int16_t  t;
    uint16_t mv, tim;
    EEPROM.get(addr, t);
    EEPROM.get(addr + 2, mv);
    EEPROM.get(addr + 4, tim);

    Serial.print(F("temp:")); Serial.print(t);
    Serial.print(F(",bat:")); Serial.print(mv / 1000.0, 2);
    Serial.print(F(",tim:")); Serial.println(tim);
  }
  Serial.println(F("--- log end ---"));
}

void clearLog() {
  logCount = 0;
  logDone  = false;
  baseMin  = 0;
  nextLogMin = LOG_INTERVAL_MIN;
  bootMs = millis();
  EEPROM.put(EE_COUNT, logCount);
  EEPROM.update(EE_DONE, 0);
  Serial.println(F("Log cleared, new run started"));
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(9600);
  pinMode(fdlg, OUTPUT);
  logInit();
}

void loop() {
  uint32_t nowMin = runMinutes();
  float vBat = readVoltage();

  if (!logDone) {
    if (vBat <= BAT_STOP_V) {
      logDone = true;
      EEPROM.update(EE_DONE, 1);
    } else if (nowMin >= nextLogMin) {
      logRecord(vBat);
      nextLogMin += LOG_INTERVAL_MIN;
    }
  }

  // 100% while running, 0% once the battery reaches the stop voltage
  analogWrite(fdlg, logDone ? 0 : 255);

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') dumpLog();
    else if (c == 'c' || c == 'C') clearLog();
  }

  delay(500);
}