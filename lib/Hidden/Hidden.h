#pragma once
#include <Arduino.h>

typedef uint8_t uint8;
typedef uint16_t uint16;
typedef uint32_t uint32;
typedef int8_t int8;
typedef int16_t int16;
typedef int32_t int32;

extern volatile bool isStepperMoving;
extern volatile uint16 steps;

//Functions: Motor
void initDriver();
void setMicrostepBoth(bool ms1, bool ms2, bool ms3);
void moveStepper(int32 numberOfSteps);
void setDirection(bool isRight);
void stepperControl(void *param);

//Functions: MPU

//Functions:

//Functions: RTOS

