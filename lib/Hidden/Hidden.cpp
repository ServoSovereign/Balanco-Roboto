#include "Hidden.h"

static const uint8 sclPin    = 22;
static const uint8 sdaPin    = 21;
static const uint8 enablePin = 13;
static const uint8 stepRPin  = 19;
static const uint8 dirRPin   = 18;
static const uint8 stepLPin  = 27;
static const uint8 dirLPin   = 14;
static const uint8 buzzerPin = 32;
static const uint8 ms1RPin = 17;
static const uint8 ms2RPin = 16;
static const uint8 ms3RPin = 4;
static const uint8 ms1LPin = 33;
static const uint8 ms2LPin = 25;
static const uint8 ms3LPin = 26;

static const uint16 delayPerStep = 100;
static const uint16 stepsPerRevolution = 1600;
static const uint32 baudRate  = 115200;

volatile bool isStepperMoving  = false;
volatile uint16 steps;

void initDriver(){
  Serial.begin(baudRate);

  pinMode(enablePin,OUTPUT);
  pinMode(stepRPin, OUTPUT);
  pinMode(dirRPin,  OUTPUT);
  pinMode(stepLPin, OUTPUT);
  pinMode(dirLPin,  OUTPUT);
  pinMode(buzzerPin, OUTPUT);

  pinMode(ms1RPin, OUTPUT);
  pinMode(ms2RPin, OUTPUT);
  pinMode(ms3RPin, OUTPUT);
  pinMode(ms1LPin, OUTPUT);
  pinMode(ms2LPin, OUTPUT);
  pinMode(ms3LPin, OUTPUT);

  digitalWrite(buzzerPin, LOW);
  digitalWrite(enablePin, LOW);
  digitalWrite(dirRPin, HIGH);
  digitalWrite(dirLPin, LOW);

  setMicrostepBoth(HIGH, HIGH, LOW);

  Serial.println("1. Driver OK");
}

void setMicrostepBoth(bool ms1, bool ms2, bool ms3) {
  digitalWrite(ms1RPin, ms1);
  digitalWrite(ms2RPin, ms2);
  digitalWrite(ms3RPin, ms3);

  digitalWrite(ms1LPin, ms1);
  digitalWrite(ms2LPin, ms2);
  digitalWrite(ms3LPin, ms3);
}

void moveStepper(int32 numberOfSteps) {
  for(int i = 0; i < numberOfSteps; i++) {
    digitalWrite(stepRPin, HIGH);
    digitalWrite(stepLPin, HIGH);
    delayMicroseconds(delayPerStep);
    digitalWrite(stepRPin, LOW);
    digitalWrite(stepLPin, LOW);
    delayMicroseconds(delayPerStep);

    if (i % 1000 == 0) {
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }
}

void setDirection(bool isRight){
    
}

void stepperControl(void * parameter) {
  for (;;) {
    if (isStepperMoving) {
      moveStepper(steps);
      isStepperMoving = false;
    } 
    else
      vTaskDelay(1);
  }
}