#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <Wire.h>
#include <math.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "soc/gpio_struct.h" 
#include <WiFi.h>
#include <WebServer.h>

typedef uint8_t       uint8;
typedef uint16_t      uint16;
typedef uint32_t      uint32;
typedef int8_t        int8;
typedef int16_t       int16;
typedef int32_t       int32;
typedef TaskHandle_t  taskHandleType;
typedef TickType_t    tickType;
typedef hw_timer_t    hwTimerType;
typedef SemaphoreHandle_t mutexHandleType;

const char webUiHtml[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>WebTuner</title>
<style>
  body { font-family: sans-serif; max-width: 480px; margin: 20px auto; padding: 0 16px; }
  h2 { margin-bottom: 4px; }
  .row { margin: 18px 0; }
  label { display: flex; justify-content: space-between; font-weight: bold; }
  input[type=range] { width: 100%; }
  #current { background: #f2f2f2; padding: 12px; border-radius: 8px; font-family: monospace; white-space: pre; }
  button { padding: 10px 20px; font-size: 16px; margin-right: 10px; border: none; border-radius: 6px; cursor: pointer; }
  #sendBtn { background: #2e7d32; color: white; }
  #resetBtn { background: #c62828; color: white; }
  #status { margin-top: 10px; font-style: italic; color: #555; }
</style>
</head>
<body>
  <h2>WebTuner</h2>

  <div class="row">
    <label>REFERENCE <span id="referenceVal">0.00</span></label>
    <input type="range" id="reference" min="-10" max="10" step="0.01" value="0">
  </div>

  <div class="row">
    <label>KP <span id="kpVal">0.0</span></label>
    <input type="range" id="kp" min="0" max="30" step="0.1" value="0">
  </div>

  <div class="row">
    <label>KI <span id="kiVal">0.0</span></label>
    <input type="range" id="ki" min="0" max="30" step="0.1" value="0">
  </div>

  <div class="row">
    <label>KD <span id="kdVal">0.00</span></label>
    <input type="range" id="kd" min="0" max="10" step="0.01" value="0">
  </div>

  <div class="row">
    <label>filterTau <span id="filterTauVal">0.00</span></label>
    <input type="range" id="filterTau" min="0" max="1" step="0.01" value="0">
  </div>

  <div class="row">
    <label>velGain <span id="velGainVal">0.000</span></label>
    <input type="range" id="velGain" min="0" max="0.05" step="0.001" value="0">
  </div>

  <button id="sendBtn" onclick="sendParams()">SEND</button>
  <button id="resetBtn" onclick="resetMPU()">RESET</button>
  <div id="status"></div>

  <h3>Current (đã nạp)</h3>
  <div id="current">--</div>

<script>
  const ids = ["reference", "kp", "ki", "kd", "filterTau", "velGain"];
  const decimals = { reference: 2, kp: 1, ki: 1, kd: 2, filterTau: 2, velGain: 3 };

  ids.forEach(id => {
    const slider = document.getElementById(id);
    const label  = document.getElementById(id + "Val");
    slider.addEventListener("input", () => {
      label.textContent = parseFloat(slider.value).toFixed(decimals[id]);
    });
  });

  function showCurrent(data) {
    document.getElementById("current").textContent =
      "REFERENCE : " + data.reference.toFixed(2) + "\n" +
      "KP        : " + data.kp.toFixed(2) + "\n" +
      "KI        : " + data.ki.toFixed(2) + "\n" +
      "KD        : " + data.kd.toFixed(3) + "\n" +
      "filterTau : " + data.filterTau.toFixed(3) + "\n" +
      "velGain   : " + data.velGain.toFixed(3);
  }

  function loadCurrent() {
    fetch("/params")
      .then(r => r.json())
      .then(data => {
        showCurrent(data);
        document.getElementById("reference").value = data.reference;
        document.getElementById("kp").value = data.kp;
        document.getElementById("ki").value = data.ki;
        document.getElementById("kd").value = data.kd;
        document.getElementById("filterTau").value = data.filterTau;
        document.getElementById("velGain").value = data.velGain;
        ids.forEach(id => {
          document.getElementById(id + "Val").textContent =
            parseFloat(document.getElementById(id).value).toFixed(decimals[id]);
        });
      });
  }

  function sendParams() {
    const body = new URLSearchParams();
    ids.forEach(id => body.append(id, document.getElementById(id).value));

    document.getElementById("status").textContent = "Đang gửi...";
    fetch("/apply", { method: "POST", body: body })
      .then(r => r.json())
      .then(data => {
        showCurrent(data);
        document.getElementById("status").textContent = "Đã nạp xong.";
      })
      .catch(() => {
        document.getElementById("status").textContent = "Lỗi khi gửi.";
      });
  }

  function resetMPU() {
    document.getElementById("status").textContent = "Đang reset MPU, chờ 10 giây...";
    document.getElementById("sendBtn").disabled = true;
    document.getElementById("resetBtn").disabled = true;

    fetch("/reset", { method: "POST" })
      .then(r => r.json())
      .then(data => {
        showCurrent(data);
        document.getElementById("status").textContent = "Reset xong.";
      })
      .catch(() => {
        document.getElementById("status").textContent = "Lỗi khi reset.";
      })
      .finally(() => {
        document.getElementById("sendBtn").disabled = false;
        document.getElementById("resetBtn").disabled = false;
      });
  }

  loadCurrent();
</script>
</body>
</html>
)rawliteral";

float   angleYaw  = 0.0f;
float   angleRoll = 0.0f;
float   anglePitch= 0.0f;
float   derivativeFilterTau = 0.02f;
//PID
float   REFERENCE = 0.00f;
float   KP  = 8.0f;
float   KI  = 0.0f;
float   KD  = 0.0f;
float   pidError  = 0.0f;
float   lastError = 0.0f;
float   integralSum=0.0f;
float   filteredDerivative = 0.0f;
uint32  lastPIDmicros = 0;

static uint16 stepsPerRevolution;
static uint16 minTimerDelayUs;

static const char*  wifiSsid     = "NguyenSonMPC";
static const char*  wifiPassword = "";

static const bool   isMotorMaxSpeedOn   = false;
static const bool   isSerialDebugOn     = true;
static const bool   isSetupDelayOn      = true;
static const bool   isDriverVrTestOn    = false;

static const float  offsetAnglePitch  = 3.18f;
static const float  offsetAngleYaw    = 0.00f;
static const float  offsetAngleRoll   = 0.00f;
static const float  turnOffAngle      = 30.0f;
static const float  maxIntegralWindup = 500.0f;
static const float  pidGainScale      = 50.0f;

static const uint8  sclPin     = 22;
static const uint8  sdaPin     = 21;
static const uint8  stepRPin   = 26;
static const uint8  dirRPin    = 25;
static const uint8  stepLPin   = 33;
static const uint8  dirLPin    = 32;
static const uint8  ms1RPin    = 2;
static const uint8  ms2RPin    = 4;
static const uint8  ms3RPin    = 16;
static const uint8  ms1LPin    = 17;
static const uint8  ms2LPin    = 18;
static const uint8  ms3LPin    = 19;

static const uint8  microSteppingMode = 8;
static const uint8  minTimerFrequency = 60;
static const uint16 maxTimerFrequency = 5000;
static const uint32 baudRate          = 115200;
static const uint32 stepRPinMask      = (1UL << stepRPin);
static const uint32 stepLPinMask      = (1UL << (stepLPin - 32));

static hwTimerType* motorTimer = nullptr;
static volatile bool motorStepOutputHigh = false;

//MPU ONLY
MPU6050 mpu;
bool    dmpReady = false;
uint8   devStatus;
uint16  packetSize;
static  uint8_t fifoBuffer[64];
static  Quaternion q;
static  VectorFloat gravity;
static  float ypr[3];

//RTOS ONLY
static const uint8 controlTaskPeriodMs = 20;
static const float fixedPidDt = controlTaskPeriodMs / 1000.0f;

static volatile float   sharedPitch              = 0.0f; // ghi bởi mpuTask, đọc bởi pidTask
static volatile float   sharedPidFrequency       = 0.0f;
static volatile float   sharedClampedFrequency   = 0.0f; // FRE
static volatile uint16  sharedDelayUs            = 0;    // DLY

static volatile uint32  mpuTaskExecUs   = 0; // TSK1
static volatile uint32  pidTaskExecUs   = 0; // TSK2
static volatile uint32  motorTaskExecUs = 0; // TSK3

static mutexHandleType  angleDataMutex   = NULL; // mới
static mutexHandleType  pidDataMutex     = NULL;
static taskHandleType   mpuTaskHandle    = NULL; // mới
static taskHandleType   pidTaskHandle    = NULL; // mới
static taskHandleType   motorTaskHandle  = NULL;
WebServer server(80);

//
static volatile float sharedVelocityEstimate = 0.0f; // vận tốc ước lượng, lọc mượt từ tần số step
static const float velocityFilterAlpha  = 0.00f; // lọc chậm — coi như trung bình vài giây
static float velocityFeedbackGain       = 0.000f; // độ (góc) trên mỗi (step/s) trôi — cần tune
//

//
void initRTOS();
void mpuTask(void *param);   // thay cho mpuPidTask
void pidTask(void *param);   // mới
void motorTask(void *param);
//

//Motor functions
void    initDriver();
void    calcMicroStepsMode();
void    setMicrostepBoth(bool ms1, bool ms2, bool ms3);
void    setDriverForward();
void    setDriverBackward();
void    initHardwareTimer();
float   clampTimerFrequency(float frequency);
uint16  getTimerDelayUs(float frequency);
void    setTimerDelayUs(uint16 delayUs);
void    runTimer();

//MPU6050 functions
void    initMPU();
bool    updateMPUAngles();

//PID functions
float PID(float dt, float pitch, float velocityEstimate);

//Web functions
void   initWiFi();
void   initWebServer();
void   handleRoot();
void   handleGetParams();
void   handleApply();
void   handleReset();
String buildParamsJson();

//Debug functions
void    serialPrint(const char* MESSAGE);

void setup(){
  serialPrint("Starting up:");

  initDriver();
  initHardwareTimer();
  initMPU();

  if(isSetupDelayOn){
    serialPrint("Wait 10 seconds to calibrate MPU:");
    delay(10000);
  }

  initRTOS();
  initWiFi();      // thêm
  initWebServer(); // thêm
}

void loop(){
  server.handleClient(); // thêm — bắt buộc, nếu thiếu web sẽ không phản hồi

  static unsigned long lastPrintTime = 0;
  unsigned long currentTime = millis();

  if (currentTime - lastPrintTime >= 100) {
    lastPrintTime = currentTime;

    float rawFreq = 0.0f;
    if (xSemaphoreTake(pidDataMutex, portMAX_DELAY) == pdTRUE) {
      rawFreq = sharedPidFrequency;
      xSemaphoreGive(pidDataMutex);
    }

  Serial.printf(
    "PIT: %+6.2f | ERR: %+6.2f | PID: %+8.2f | FRE: %+7.2f | DLY: %5u | TSK1: %4lu us | TSK2: %4lu us | TSK3: %4lu us\n",
    static_cast<double>(anglePitch),
    static_cast<double>(pidError),
    static_cast<double>(rawFreq),
    static_cast<double>(sharedClampedFrequency),
    static_cast<unsigned int>(sharedDelayUs),
    (unsigned long)mpuTaskExecUs,
    (unsigned long)pidTaskExecUs,
    (unsigned long)motorTaskExecUs);
  }

  vTaskDelay(pdMS_TO_TICKS(10));
}

void initDriver(){
  Serial.begin(baudRate);

  pinMode(stepRPin,  OUTPUT);
  pinMode(dirRPin,   OUTPUT);
  pinMode(stepLPin,  OUTPUT);
  pinMode(dirLPin,   OUTPUT);

  pinMode(ms1RPin, OUTPUT);
  pinMode(ms2RPin, OUTPUT);
  pinMode(ms3RPin, OUTPUT);
  pinMode(ms1LPin, OUTPUT);
  pinMode(ms2LPin, OUTPUT);
  pinMode(ms3LPin, OUTPUT);

  setDriverForward();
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
      minTimerDelayUs = 200;
      stepsPerRevolution = 800;
      setMicrostepBoth(LOW, HIGH, LOW);
      break;
    case 8:
      minTimerDelayUs = 100;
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
  motorTimer = timerBegin(1000000); //Hz
  timerAttachInterrupt(motorTimer, &runTimer);
  serialPrint("2. Timer OK");
}

float clampTimerFrequency(float frequency){
  float sign      = (frequency < 0.0f) ? -1.0f : 1.0f;
  float magnitude = fabsf(frequency);

  if (magnitude > maxTimerFrequency)
    magnitude = maxTimerFrequency;
  if (magnitude < minTimerFrequency)
    magnitude = minTimerFrequency;

  return sign * magnitude;
}

uint16 getTimerDelayUs(float frequency){
  float  magnitude = fabsf(frequency);
  uint32 delayUs    = static_cast<uint32>(roundf(500000.0f / magnitude));

  return static_cast<uint16>(delayUs);
}

void setTimerDelayUs(uint16 delayUs){
  motorStepOutputHigh = false;
  GPIO.out_w1tc       = stepRPinMask;
  GPIO.out1_w1tc.val  = stepLPinMask;
  timerAlarm(motorTimer, delayUs, true, 0);
  return;
}

void IRAM_ATTR runTimer(){
  if(motorStepOutputHigh)
  {
    GPIO.out_w1tc       = stepRPinMask; // Set right step pin LOW (GPIO26)
    GPIO.out1_w1tc.val  = stepLPinMask; // Set left step pin LOW (GPIO33)
  }
  else{
    GPIO.out_w1ts       = stepRPinMask; // Set right step pin HIGH (GPIO26)
    GPIO.out1_w1ts.val  = stepLPinMask; // Set left step pin HIGH (GPIO33) 
  }
  motorStepOutputHigh = !motorStepOutputHigh;
}

void initMPU(){
  Wire.begin(sdaPin, sclPin, 400000);
  mpu.initialize();

  if (!mpu.testConnection())
    serialPrint("   ERROR: MPU6050 failed!");

  devStatus = mpu.dmpInitialize();

  mpu.setXAccelOffset(-3848);
  mpu.setYAccelOffset(-750);
  mpu.setZAccelOffset(810);
  mpu.setXGyroOffset(80);
  mpu.setYGyroOffset(-31);
  mpu.setZGyroOffset(49);

  if (devStatus == 0) {
    mpu.setDMPEnabled(true);
    packetSize = mpu.dmpGetFIFOPacketSize();
    dmpReady = true;
    serialPrint("3. MPU6050 DMP OK");
  } else {
    Serial.print("    ERROR: Code: ");
    Serial.println(devStatus);
  }
}

bool updateMPUAngles(){
  if (!dmpReady) return false;

  // Đọc bộ đệm FIFO ĐÚNG 1 LẦN
  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    angleYaw   = ypr[0] * 180.0f / M_PI - offsetAngleYaw;
    anglePitch = ypr[1] * 180.0f / M_PI - offsetAnglePitch;
    angleRoll  = ypr[2] * 180.0f / M_PI - offsetAngleRoll;
    return true; // Có dữ liệu mới
  }
  return false; // Chưa có dữ liệu mới trong FIFO
}

float PID(float dt, float pitch, float velocityEstimate){
  float rawDerivative;
  float alpha;
  float frequency;

  if (dt <= 0.0f) 
    return 0.0f;

  float dynamicReference = REFERENCE - velocityFeedbackGain * velocityEstimate;
  pidError = dynamicReference - pitch;

  // --- Tích phân + Anti-windup ---
  integralSum += pidError * dt;
  if (integralSum > maxIntegralWindup)
    integralSum = maxIntegralWindup;
  else if (integralSum < -maxIntegralWindup)
    integralSum = -maxIntegralWindup;

  // --- Đạo hàm thô + lọc thông thấp bậc 1 ---
  rawDerivative = (pidError - lastError) / dt;
  alpha = dt / (derivativeFilterTau + dt);
  filteredDerivative += alpha * (rawDerivative - filteredDerivative);

  lastError = pidError;
  frequency = pidGainScale*(KP * pidError) + (KI * integralSum) + (KD * filteredDerivative);
  return(frequency);
}

void initRTOS(){
  angleDataMutex = xSemaphoreCreateMutex();
  pidDataMutex   = xSemaphoreCreateMutex();

  xTaskCreatePinnedToCore(mpuTask,   "MPU",   4096, NULL, 2, &mpuTaskHandle,   0);
  xTaskCreatePinnedToCore(pidTask,   "PID",   4096, NULL, 2, &pidTaskHandle,   0);
  xTaskCreatePinnedToCore(motorTask, "Motor", 4096, NULL, 2, &motorTaskHandle, 1);

  serialPrint("4. RTOS tasks OK");
}

void mpuTask(void *param){
  tickType taskPeriod   = pdMS_TO_TICKS(controlTaskPeriodMs);
  tickType lastWakeTime = xTaskGetTickCount();

  while(true){
    uint32 startUs = micros();

    if (updateMPUAngles()) {
      if (xSemaphoreTake(angleDataMutex, portMAX_DELAY) == pdTRUE) {
        sharedPitch = anglePitch;
        xSemaphoreGive(angleDataMutex);
      }
      xTaskNotifyGive(pidTaskHandle); // có dữ liệu mới -> báo PID tính ngay
    }

    mpuTaskExecUs = micros() - startUs;

    vTaskDelayUntil(&lastWakeTime, taskPeriod); // chỉ task này giữ nhịp 10ms cố định
  }
}

void pidTask(void *param){
  while(true){
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // đợi MPU báo, không tự chạy theo đồng hồ riêng

    uint32 startUs = micros();
    float pitchSnapshot    = 0.0f; // <-- thiếu dòng này
    float velocitySnapshot = sharedVelocityEstimate; // volatile float, đọc trực tiếp không cần mutex
    if (xSemaphoreTake(angleDataMutex, portMAX_DELAY) == pdTRUE) {
      pitchSnapshot = sharedPitch;
      xSemaphoreGive(angleDataMutex);
    }

    float freq = PID(fixedPidDt, pitchSnapshot, velocitySnapshot);

    if (xSemaphoreTake(pidDataMutex, portMAX_DELAY) == pdTRUE) {
      sharedPidFrequency = freq;
      xSemaphoreGive(pidDataMutex);
    }

    pidTaskExecUs = micros() - startUs;

    xTaskNotifyGive(motorTaskHandle); // tính xong -> báo Motor chạy ngay
  }
}

void motorTask(void *param){
  while(true){
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // đợi PID báo

    uint32 startUs = micros();

    float rawFrequency = 0.0f;
    if (xSemaphoreTake(pidDataMutex, portMAX_DELAY) == pdTRUE) {
      rawFrequency = sharedPidFrequency;
      xSemaphoreGive(pidDataMutex);
    }

    float clampedFrequency = clampTimerFrequency(rawFrequency);
    static float velocityFilterState = 0.0f;
    velocityFilterState += velocityFilterAlpha * (clampedFrequency - velocityFilterState);
    sharedVelocityEstimate = velocityFilterState;
    if (clampedFrequency >= 0.0f)
      setDriverForward();
    else
      setDriverBackward();

    uint16 delayUs = getTimerDelayUs(clampedFrequency);
    setTimerDelayUs(delayUs);

    sharedClampedFrequency = clampedFrequency;
    sharedDelayUs          = delayUs;

    motorTaskExecUs = micros() - startUs;
  }
}

String buildParamsJson(){
  String json = "{";
  json += "\"reference\":" + String(REFERENCE, 2) + ",";
  json += "\"kp\":" + String(KP, 2) + ",";
  json += "\"ki\":" + String(KI, 2) + ",";
  json += "\"kd\":" + String(KD, 3) + ",";
  json += "\"filterTau\":" + String(derivativeFilterTau, 3) + ",";
  json += "\"velGain\":" + String(velocityFeedbackGain, 4);
  json += "}";
  return json;
}

void handleRoot(){
  server.send_P(200, "text/html", webUiHtml);
}

void handleGetParams(){
  server.send(200, "application/json", buildParamsJson());
}

void handleApply(){
  if (server.hasArg("reference"))
    REFERENCE = constrain(server.arg("reference").toFloat(), -10.0f, 10.0f);

  if (server.hasArg("kp"))
    KP = constrain(server.arg("kp").toFloat(), 0.0f, 30.0f);

  if (server.hasArg("ki"))
    KI = constrain(server.arg("ki").toFloat(), 0.0f, 30.0f);

  if (server.hasArg("kd"))
    KD = constrain(server.arg("kd").toFloat(), 0.0f, 10.0f);

  if (server.hasArg("filterTau"))
    derivativeFilterTau = constrain(server.arg("filterTau").toFloat(), 0.0f, 1.0f);

  if (server.hasArg("velGain"))
    velocityFeedbackGain = constrain(server.arg("velGain").toFloat(), 0.0f, 0.05f);

  serialPrint("Params updated via web");
  server.send(200, "application/json", buildParamsJson());
}

void handleReset(){
  vTaskSuspend(mpuTaskHandle);
  vTaskSuspend(pidTaskHandle);
  vTaskSuspend(motorTaskHandle);

  // Dừng động cơ an toàn trong lúc reset
  motorStepOutputHigh = false;
  GPIO.out_w1tc      = stepRPinMask;
  GPIO.out1_w1tc.val = stepLPinMask;

  serialPrint("Resetting MPU...");
  initMPU();

  serialPrint("Wait 10 seconds after reset:");
  delay(10000);

  // Xóa bộ nhớ PID để tránh giật khi resume
  integralSum        = 0.0f;
  lastError          = 0.0f;
  filteredDerivative = 0.0f;

  vTaskResume(mpuTaskHandle);
  vTaskResume(pidTaskHandle);
  vTaskResume(motorTaskHandle);

  server.send(200, "application/json", buildParamsJson());
}

void initWiFi(){
  WiFi.mode(WIFI_STA);
  WiFi.begin(wifiSsid, wifiPassword);

  serialPrint("Connecting to WiFi...");
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    Serial.print(".");
  }

  Serial.println();
  Serial.print("5. WiFi OK, IP: ");
  Serial.println(WiFi.localIP());
}

void initWebServer(){
  server.on("/", HTTP_GET, handleRoot);
  server.on("/params", HTTP_GET, handleGetParams);
  server.on("/apply", HTTP_POST, handleApply);
  server.on("/reset", HTTP_POST, handleReset);
  server.begin();
  serialPrint("6. WebServer OK");
}