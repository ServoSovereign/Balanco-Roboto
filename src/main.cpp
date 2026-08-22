#include <Arduino.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <Wire.h>

typedef uint8_t   uint8;
typedef uint16_t  uint16;
typedef uint32_t  uint32;
typedef int8_t    int8;
typedef int16_t   int16;
typedef int32_t   int32;

typedef TaskHandle_t  taskHandleType;
typedef TickType_t    tickType;
typedef QueueHandle_t queueHandleType;

struct sensorData {
  float angleX;
};
struct motorCommand {
  int32 stepsPerSecond;
};

static const bool isMPUTestOn       = false;
static const bool isMotorMaxSpeedOn = false;
static const bool isSerialDebugOn   = true;
static const uint8 sdaPin = 21;
static const uint8 sclPin = 22;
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

// ============================================================
// MPU / DMP (i2cdevlib)
// ============================================================
static MPU6050     mpu;
static bool        dmpReady = false;
static uint8       devStatus;
static uint16      packetSize;
static uint8       fifoBuffer[64];
static Quaternion  q;
static VectorFloat gravity;
static float       ypr[3]; // [0]=yaw [1]=pitch [2]=roll, radian

// Drift offset (bù lệch góc sau khi calib DMP)
static float xAngleDriftOffset = 0.0f;
static float yAngleDriftOffset = 0.0f;
static float zAngleDriftOffset = 0.0f;
static const uint16 driftCalibrationSamples = 100;

// ============================================================
// Chu kỳ task (RTOS)
// ============================================================
static const uint8 mpuTaskPeriod = 10; // Milliseconds
static const uint8 pidTaskPeriod = 10; // Milliseconds

// ============================================================
// Cấu hình động cơ / driver
// ============================================================
static const uint8  microSteppingMode = 8;
static const uint16 maximumStepRate   = 4000; // Steps per second
static const uint32 baudRate          = 115200;

static uint16 stepsPerRevolution;

// ============================================================
// Cấu hình PID
// ============================================================
static const float pidSetpoint               = 0.0f; // Calibrate here
static const float pidDeadbandDegrees        = 0.05f;
static const float pidKp                     = 13.0f;
static const float pidKi                     = 0.0f;
static const float pidKd                     = 1.5f;
static const float pidIntegralLimit          = 100.0f;
static const float pidDerivativeFilterAlpha  = 0.2f;
static const float pidOutputMinimum          = -100.0f;
static const float pidOutputMaximum          = 100.0f;

static float pidIntegral            = 0.0f;
static float pidPreviousError       = 0.0f;
static float pidFilteredDerivative  = 0.0f;

// ============================================================
// Biến debug / telemetry (đọc qua Serial)
// ============================================================
volatile float debugAngleX           = 0.0f;
volatile float debugError             = 0.0f;
volatile float debugPTerm             = 0.0f;
volatile float debugITerm             = 0.0f;
volatile float debugDTerm             = 0.0f;
volatile int32 debugStepRate         = 0;

static hw_timer_t* motorTimer = nullptr;
static volatile bool motorStepOutputHigh = false;
static const uint32 stepPinMask = (1UL << stepRPin) | (1UL << stepLPin);

// ============================================================
// RTOS: queue
// ============================================================
queueHandleType angleQueue;
queueHandleType motorQueue;

// ============================================================
// Function prototypes
// ============================================================
// MPU functions
void  initMPU();
bool  updateMPUReadings();
float readAngleXMPU();
float readAngleYMPU();
float readAngleZMPU();
void  sensorDriftCompensator();
void  readMPUTask(void *param);

// PID functions
float calcPID(float dt, float angleX);
int32 convertToStepRate(float controllerOutput);
void  calcPIDTask(void *param);

// Motor functions
void initDriver();
void setMicrostepBoth(bool ms1, bool ms2, bool ms3);
void setDriverForward();
void setDriverBackward();
void calcStepsMicrosteppingMode();
void IRAM_ATTR onMotorTimer();
void runMotorTask(void *param);

// RTOS / Serial functions
void initRTOS();
void serialPrint(const char* MESSAGE);
void serialPrintPIDAngle();
void serialPrintStatus();

// ============================================================
// setup / loop
// ============================================================
void setup() {
  initDriver();
  initMPU();
  initRTOS();

  xTaskCreatePinnedToCore(readMPUTask , "MPU"  , 4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(calcPIDTask , "PID"  , 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(runMotorTask, "Motor", 4096, NULL, 1, NULL, 1);

  //  xTaskCreatePinnedToCore(function,"NAME",Size,NULL,PRIORITY,&HANDLE,CORE);
}

void loop() {
  static unsigned long lastSerialPrintTime = 0;
  const unsigned long currentTime = millis();

  if (currentTime - lastSerialPrintTime >= 100) {
    lastSerialPrintTime = currentTime;
    serialPrintStatus();
  }
}

// ============================================================
// MPU functions
// ============================================================
void initMPU() {
  Wire.begin(sdaPin, sclPin);
  Wire.setClock(400000);

  mpu.initialize();
  serialPrint(mpu.testConnection() ? "1a. MPU6050 OK" : "1a. MPU6050 FAILED");

  devStatus = mpu.dmpInitialize();

  // Chỉnh lại các offset này bằng sketch "IMU_Zero" của i2cdevlib để có kết quả
  // chính xác nhất cho từng cảm biến vật lý.
  mpu.setXAccelOffset(-3760);
  mpu.setYAccelOffset(-739);
  mpu.setZAccelOffset(772);
  mpu.setXGyroOffset(78);
  mpu.setYGyroOffset(-32);
  mpu.setZGyroOffset(19);

  if (devStatus == 0) {
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    mpu.setDMPEnabled(true);
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
    serialPrint("1b. DMP OK");
  } else {
    serialPrint("1b. DMP init FAILED");
  }

  sensorDriftCompensator();
}

bool updateMPUReadings() {
  if (!dmpReady)
    return false;

  if (!mpu.dmpGetCurrentFIFOPacket(fifoBuffer))
    return false;

  mpu.dmpGetQuaternion(&q, fifoBuffer);
  mpu.dmpGetGravity(&gravity, &q);
  mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

  return true;
}

float readAngleXMPU() {
  return (ypr[2] * 180.0f / PI) - xAngleDriftOffset;
}

float readAngleYMPU() {
  return (ypr[1] * 180.0f / PI) - yAngleDriftOffset;
}

float readAngleZMPU() {
  return (ypr[0] * 180.0f / PI) - zAngleDriftOffset;
}

void sensorDriftCompensator() {
  float xAngleTotal = 0.0f;
  float yAngleTotal = 0.0f;
  float zAngleTotal = 0.0f;
  uint16 validSamples = 0;

  for (uint16 sample = 0; sample < driftCalibrationSamples; ++sample) {
    if (updateMPUReadings()) {
      xAngleTotal += ypr[1] * 180.0f / PI;
      yAngleTotal += ypr[2] * 180.0f / PI;
      zAngleTotal += ypr[0] * 180.0f / PI;
      ++validSamples;
    }
    delay(2);
  }

  if (validSamples == 0)
    return;

  xAngleDriftOffset = xAngleTotal / validSamples;
  yAngleDriftOffset = yAngleTotal / validSamples;
  zAngleDriftOffset = zAngleTotal / validSamples;
}

void readMPUTask(void *param) {
  tickType taskPeriod   = pdMS_TO_TICKS(mpuTaskPeriod);
  tickType lastWakeTime = xTaskGetTickCount();

  while (true) {
    if (updateMPUReadings()) {
      sensorData latestSensorData;
      latestSensorData.angleX = readAngleXMPU();
      debugAngleX = latestSensorData.angleX;
      xQueueOverwrite(angleQueue, &latestSensorData);
    }

    vTaskDelayUntil(&lastWakeTime, taskPeriod);
  }
}

// ============================================================
// PID functions
// ============================================================
float calcPID(float dt, float angleX) {
  if (dt <= 0.0f) {
    debugError = 0.0f;
    debugPTerm = 0.0f;
    debugITerm = 0.0f;
    debugDTerm = 0.0f;
    return 0.0f;
  }
  const float error = pidSetpoint - angleX;
  debugError = error;

  if (fabsf(error) <= pidDeadbandDegrees) {
    pidIntegral = 0.0f;
    pidPreviousError = error;
    pidFilteredDerivative = 0.0f;
    debugPTerm = 0.0f;
    debugITerm = 0.0f;
    debugDTerm = 0.0f;
    return 0.0f;
  }

  const float rawDerivative = (error - pidPreviousError) / dt;

  pidFilteredDerivative += pidDerivativeFilterAlpha *
    (rawDerivative - pidFilteredDerivative);

  const float proposedIntegral = pidIntegral + (error * dt);
  const float unsaturatedOutput =
    (pidKp * error) +
    (pidKi * proposedIntegral) +
    (pidKd * pidFilteredDerivative);

  const bool outputSaturatedHigh =
    unsaturatedOutput > pidOutputMaximum;
  const bool outputSaturatedLow =
    unsaturatedOutput < pidOutputMinimum;
  const bool errorWouldIncreaseSaturation =
    (outputSaturatedHigh && error > 0.0f) ||
    (outputSaturatedLow && error < 0.0f);

  if (!errorWouldIncreaseSaturation)
    pidIntegral = constrain(proposedIntegral, -pidIntegralLimit, pidIntegralLimit);

  pidPreviousError = error;

  debugPTerm = pidKp * error;
  debugITerm = pidKi * pidIntegral;
  debugDTerm = pidKd * pidFilteredDerivative;

  return constrain(
    debugPTerm + debugITerm + debugDTerm,
    pidOutputMinimum,
    pidOutputMaximum
  );
}

int32 convertToStepRate(float controllerOutput) {
  const float limitedOutput = constrain(
    controllerOutput,
    pidOutputMinimum,
    pidOutputMaximum
  );

  const float stepRate =
    (limitedOutput / pidOutputMaximum) * maximumStepRate;

  return static_cast<int32>(lroundf(stepRate));
}

void calcPIDTask(void *param) {
  const tickType taskPeriod = pdMS_TO_TICKS(pidTaskPeriod);
  tickType  taskLastActive  = xTaskGetTickCount();
  const float dt = static_cast<float>(pidTaskPeriod) / 1000.0f;
  sensorData latestSensorData = {0.0f};

  while (true) {
    xQueueReceive(angleQueue, &latestSensorData, 0);

    motorCommand latestMotorCommand;
    const float controllerOutput = calcPID(dt, latestSensorData.angleX);
    latestMotorCommand.stepsPerSecond = convertToStepRate(controllerOutput);
    debugStepRate = latestMotorCommand.stepsPerSecond;
    xQueueOverwrite(motorQueue, &latestMotorCommand);

    vTaskDelayUntil(&taskLastActive, taskPeriod);
  }
}

// ============================================================
// Motor functions
// ============================================================
void initDriver() {
  Serial.begin(baudRate);

  pinMode(enablePin, OUTPUT);
  pinMode(stepRPin,  OUTPUT);
  pinMode(dirRPin,   OUTPUT);
  pinMode(stepLPin,  OUTPUT);
  pinMode(dirLPin,   OUTPUT);
  pinMode(buzzerPin, OUTPUT);

  motorTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(motorTimer, &onMotorTimer, true);
  timerAlarmWrite(motorTimer, 1000, true);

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

  calcStepsMicrosteppingMode();

  serialPrint("1. Driver OK");
}

void setMicrostepBoth(bool ms1, bool ms2, bool ms3) {
  digitalWrite(ms1RPin, ms1);
  digitalWrite(ms2RPin, ms2);
  digitalWrite(ms3RPin, ms3);
  digitalWrite(ms1LPin, ms1);
  digitalWrite(ms2LPin, ms2);
  digitalWrite(ms3LPin, ms3);
}

void setDriverForward() {
  digitalWrite(dirRPin, LOW);
  digitalWrite(dirLPin, HIGH);
}

void setDriverBackward() {
  digitalWrite(dirRPin, HIGH);
  digitalWrite(dirLPin, LOW);
}

void calcStepsMicrosteppingMode() {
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
      stepsPerRevolution = 800;
      setMicrostepBoth(LOW, HIGH, LOW);
      break;
    case 8:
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

void IRAM_ATTR onMotorTimer() {
  motorStepOutputHigh = !motorStepOutputHigh;
  if (motorStepOutputHigh)
    GPIO.out_w1ts = stepPinMask;
  else
    GPIO.out_w1tc = stepPinMask;
}

void runMotorTask(void *parameter) {
  motorCommand latestMotorCommand = {0};

  while (true) {
    xQueueReceive(motorQueue, &latestMotorCommand, portMAX_DELAY);

    const int32 stepRate = latestMotorCommand.stepsPerSecond;

    if (stepRate == 0) {
      timerAlarmDisable(motorTimer);
      motorStepOutputHigh = false;
      GPIO.out_w1tc = stepPinMask;
      continue;
    }

    if (stepRate > 0)
      setDriverForward();
    else
      setDriverBackward();

    motorStepOutputHigh = false;
    GPIO.out_w1tc = stepPinMask;

    const uint32 halfPeriod = 1000000UL / (2UL * abs(stepRate));
    timerAlarmWrite(motorTimer, halfPeriod > 0 ? halfPeriod : 1, true);
    timerAlarmEnable(motorTimer);
  }
}

// ============================================================
// Serial / RTOS helpers
// ============================================================
void serialPrint(const char* MESSAGE) {
  if (isSerialDebugOn)
    Serial.println(MESSAGE);
  else
    return;
}

void serialPrintPIDAngle() {
  if (!isSerialDebugOn)
    return;

  Serial.printf("%.2f\n", static_cast<double>(debugAngleX));
}

void serialPrintStatus() {
  if (!isSerialDebugOn)
    return;

  Serial.printf(
    "Angle: %.2f | Error: %.2f | (P: %.2f I: %.2f D: %.2f) | Speed: %ld step/s\n",
    static_cast<double>(debugAngleX),
    static_cast<double>(debugError),
    static_cast<double>(debugPTerm),
    static_cast<double>(debugITerm),
    static_cast<double>(debugDTerm),
    static_cast<long>(debugStepRate)
  );
}

void initRTOS() {
  angleQueue = xQueueCreate(1, sizeof(sensorData));
  motorQueue = xQueueCreate(1, sizeof(motorCommand));
}