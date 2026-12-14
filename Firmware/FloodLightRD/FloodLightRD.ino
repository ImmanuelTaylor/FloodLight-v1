#define IR_USE_AVR_TIMER1
#include <IRremote.hpp> 


#define led1 5
#define led2 6
#define led3 7
#define led4 8
#define but  2
#define fdlg 3
#define ntcPin A0
#define IR_RECEIVE_PIN  4
#define vPin A1
#define sPin A2


int a,pwmLevel = 0;
const float SERIES_RESISTOR = 10000.0;
const float NOMINAL_RESISTANCE = 10000.0;
const float NOMINAL_TEMP = 25.0;
const float BETA = 3950.0;

const float DIV_RATIOv = 5.7;
const float DIV_RATIOs = 11.1;
float vref = 1.084;
const uint8_t SAMPLES = 16;

uint32_t remote = 0;


int percent(int pwm)
{
  return (pwm * 255) / 100;
}

void setup() {
 Serial.begin(9600);
 pinMode(led1,OUTPUT);
 pinMode(led2,OUTPUT);
 pinMode(led3,OUTPUT);
 pinMode(led4,OUTPUT);
 pinMode(fdlg,OUTPUT);
 pinMode(but,INPUT);
 pinMode(vPin,INPUT);
 pinMode(sPin,INPUT);
 
 IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);
 
 digitalWrite(led1,LOW);
 digitalWrite(led2,LOW);
 digitalWrite(led3,LOW);
 digitalWrite(led4,LOW);
 analogWrite(fdlg,0);
}


void loop() {
  int val = digitalRead(but);
  Serial.print("temp: ");
  Serial.println(temp());
  Serial.print("Battery :");
  Serial.println(readVoltage());
  Serial.print("Solar :");
  Serial.println(solarVoltage());
  delay(100);
  irRemote();

  if(val == 1)
  {
    delay(200);
    val = digitalRead(but);
    if(val == 0)
    {
      a += 1;
    }
  }

  switch (a) {
    case 1:
      pwmLevel = 25;
      break;

    case 2:
      pwmLevel = 50;
      break;

    case 3:
      pwmLevel = 75;
      break;

    case 4:
      pwmLevel = 100;
      break;

    case 5:
      pwmLevel = 0;
      a=0;
      break;

    default:
      break;
  }

  analogWrite(fdlg, percent(pwmLevel));
}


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



void irRemote() {
  if (IrReceiver.decode()) {

    remote = IrReceiver.decodedIRData.command;

    Serial.print("Command: 0x");
    Serial.println(remote, HEX);

    switch (remote) {
      case 0x43:
        pwmLevel = 100;
        break;

      case 0x0D:
        pwmLevel = 0;
        break;

      case 0x08:
        pwmLevel = 50;
        break;

      case 0x5A:
        pwmLevel = 80;
        break;
    }

    IrReceiver.resume();
  }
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