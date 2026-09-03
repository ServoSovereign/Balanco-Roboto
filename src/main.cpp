#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <Wire.h>
#include <math.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "soc/gpio_struct.h" 

typedef uint8_t       uint8;
typedef uint16_t      uint16;
typedef uint32_t      uint32;
typedef int8_t        int8;
typedef int16_t       int16;
typedef int32_t       int32;
typedef TaskHandle_t  taskHandleType;
typedef TickType_t    tickType;
typedef hw_timer_t    hwTimerType;

static int16  stepsRate;
static uint16 stepsPerRevolution;
static uint16 minTimerDelayUs;

static const bool isMotorMaxSpeedOn    = true;
static const bool isSerialDebugOn      = true;

static const uint8 sdaPin     = 21;
static const uint8 sclPin     = 22;
static const uint8 enablePin  = 13;
static const uint8 stepRPin   = 19;
static const uint8 dirRPin    = 18;
static const uint8 stepLPin   = 27;
static const uint8 dirLPin    = 14;
static const uint8 buzzerPin  = 32;
static const uint8 ms1RPin    = 17;
static const uint8 ms2RPin    = 16;
static const uint8 ms3RPin    = 4;
static const uint8 ms1LPin    = 33;
static const uint8 ms2LPin    = 25;
static const uint8 ms3LPin    = 26;

static const uint8  microSteppingMode = 8;
static const uint8  minTimerFrequency = 10;
static const uint16 maxTimerFrequency = 2000;
static const uint16 maxTimerDelayUs   = 50000;
static const uint32 baudRate          = 115200;
static const uint32 stepPinMask       = (1UL << stepRPin) | (1UL << stepLPin);

static hwTimerType* motorTimer = nullptr;
static volatile bool motorStepOutputHigh = false;
static volatile uint32 stepCounter = 0;

//Motor functions
void initDriver();
void calcMicroStepsMode();
void setMicrostepBoth(bool ms1, bool ms2, bool ms3);
void setDriverForward();
void setDriverBackward();

void initHardwareTimer();
float clampTimerFrequency(float stepsPerSec);
uint16 getTimerDelayUs(float frequency);
void setTimerDelayUs(uint16 delayUs);
void runTimer();

//Debug functions
void serialPrint(const char* MESSAGE);

void setup(){
  delay(3000);
  serialPrint("Initializing: ");

  initDriver();
  initHardwareTimer();

  if(isMotorMaxSpeedOn){
    setDriverForward();
    setTimerDelayUs(minTimerDelayUs);
    return;
  }
}

void loop(){
  static uint32 lastMillis = 0;
  static uint32 lastCount = 0;

  if (millis() - lastMillis >= 1000) {
    uint32 currentCount = stepCounter;
    uint32 stepsThisSecond = currentCount - lastCount;

    Serial.print("Steps/sec thực tế: ");
    Serial.print(stepsThisSecond);
    Serial.print("  |  Lý thuyết: ");
    Serial.println(1000000.0 / (2.0 * minTimerDelayUs));

    lastCount = currentCount;
    lastMillis = millis();
  }
}

void initDriver(){
  Serial.begin(baudRate);

  pinMode(enablePin, OUTPUT);
  pinMode(stepRPin,  OUTPUT);
  pinMode(dirRPin,   OUTPUT);
  pinMode(stepLPin,  OUTPUT);
  pinMode(dirLPin,   OUTPUT);
  pinMode(buzzerPin, OUTPUT);

  pinMode(ms1RPin, OUTPUT);
  pinMode(ms2RPin, OUTPUT);
  pinMode(ms3RPin, OUTPUT);
  pinMode(ms1LPin, OUTPUT);
  pinMode(ms2LPin, OUTPUT);
  pinMode(ms3LPin, OUTPUT);

  digitalWrite(buzzerPin, LOW);
  digitalWrite(enablePin, LOW);

  calcMicroStepsMode();

  serialPrint("1. Driver OK");
}

void calcMicroStepsMode(){
  switch (microSteppingMode) {
    case 1:
      stepsPerRevolution = 200;
      setMicrostepBoth(LOW, LOW, LOW);
      break;
    case 2:
      stepsPerRevolution = 400;
      setMicrostepBoth(HIGH, LOW, LOW);
      break;
    case 4:
      minTimerDelayUs = 500;
      stepsPerRevolution = 800;
      setMicrostepBoth(LOW, HIGH, LOW);
      break;
    case 8:
      minTimerDelayUs = 200;
      stepsPerRevolution = 1600;
      setMicrostepBoth(HIGH, HIGH, LOW);
      break;
    case 16:
      stepsPerRevolution = 3200;
      setMicrostepBoth(HIGH, HIGH, HIGH);
      break;
  }
  return;
}

void setMicrostepBoth(bool ms1, bool ms2, bool ms3){
  digitalWrite(ms1RPin, ms1);
  digitalWrite(ms2RPin, ms2);
  digitalWrite(ms3RPin, ms3);
  digitalWrite(ms1LPin, ms1);
  digitalWrite(ms2LPin, ms2);
  digitalWrite(ms3LPin, ms3);
}

void setDriverForward(){
  digitalWrite(dirRPin, LOW);
  digitalWrite(dirLPin, HIGH);
}

void setDriverBackward(){
  digitalWrite(dirRPin, HIGH);
  digitalWrite(dirLPin, LOW);
}

void serialPrint(const char* MESSAGE){
  if (isSerialDebugOn)
    Serial.println(MESSAGE);
  else
    return;
}

void initHardwareTimer(){
  motorTimer = timerBegin(1000000);              // 1MHz => mỗi tick = 1us
  timerAttachInterrupt(motorTimer, &runTimer);
}

float clampTimerFrequency(float stepsPerSec){
  float stepsRate = fabsf(stepsPerSec);

  if(stepsRate > maxTimerFrequency)
    stepsRate = maxTimerFrequency;
  if(stepsRate < minTimerFrequency)
    stepsRate = minTimerFrequency;

  return stepsRate;
}

uint16 getTimerDelayUs(float frequency){
  uint32 delayUs;
  
  if(frequency <= 0.0f)
    return maxTimerDelayUs;

  delayUs = static_cast<uint32>(roundf(500000.0f/frequency));

  if (delayUs > maxTimerDelayUs)
    delayUs = maxTimerDelayUs;

  return static_cast<uint16>(delayUs);
}

void setTimerDelayUs(uint16 delayUs){
  motorStepOutputHigh = false;
  GPIO.out_w1tc = stepPinMask;
  timerAlarm(motorTimer, delayUs, true, 0);
  return;
}

void IRAM_ATTR runTimer(){
  if(motorStepOutputHigh)
    GPIO.out_w1tc = stepPinMask; // Set LOW
  else{
    GPIO.out_w1ts = stepPinMask; // Set HIGH
    stepCounter++;   
  }
  motorStepOutputHigh = !motorStepOutputHigh;
}