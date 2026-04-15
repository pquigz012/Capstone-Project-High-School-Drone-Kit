#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ============================================================
// WiFi AP
// ============================================================
const char* AP_SSID = "quadcopter";
const char* AP_PASS = "drone1234";

WebServer server(80);

// ============================================================
// MOTOR CONFIG
// Motor order:
// 0 = Front Left  (FL)
// 1 = Front Right (FR)
// 2 = Rear Right  (RR)
// 3 = Rear Left   (RL)
// Pins: FL=18, FR=32, RR=14, RL=26
// ============================================================
static const int  MOTOR_PIN[4]     = {18, 32, 14, 26};
static const bool MOTOR_ENABLED[4] = {true, true, true, true};

// LEDC PWM config for newer ESP32 Arduino core
static const int LEDC_FREQ_HZ    = 32000;
static const int LEDC_RESOLUTION = 8;       // 0..255

// ============================================================
// EASY TUNING SECTION
// ============================================================

// Per-motor power scalers
// Order: FL, FR, RR, RL
float MOTOR_SCALE[4] = {
  1.00f,  // FL
  1.00f,  // FR
  1.25f,  // RR
  1.8f   // RL
};

// PWM / motor behavior
static const int PWM_MAX       = 255;
static const int PWM_MIN_SPOOL = 70;
static const int PWM_IDLE      = 80;

// IMU
static const uint8_t MPU_ADDR = 0x68;

// MPU6050 DLPF setting
static const uint8_t MPU_DLPF = 0x03;

// Loop timing
static const uint32_t LOOP_HZ = 500;
static const uint32_t LOOP_US = 1000000UL / LOOP_HZ;

// Accel blend runs at half loop rate
static const uint8_t ANGLE_LOOP_DIV = 2;

// Input mapping
static const float MAX_ANGLE_DEG      = 12.0f;
static const float MAX_YAW_RATE_DPS   = 120.0f;
static const float MAX_ANGLE_RATE_DPS = 180.0f;

// Complementary filter
static const float ACCEL_BLEND = 0.02f;
static const float ACCEL_GATE_BAND = 0.30f;

// Failsafe
static const uint32_t CTRL_TIMEOUT_MS = 400;

// Mixer authority
static const float MIX_AUTHORITY = 0.50f;

// Integrators enabled above this throttle
static const float INTEG_ENABLE_THR = 0.10f;

// Derivative LPF
static const float DERIV_LPF_ALPHA = 0.70f;

// Expo
static const float INPUT_EXPO = 0.30f;

// Optional trim offsets
float ROLL_TRIM_DEG  = 0.0f;
float PITCH_TRIM_DEG = 0.0f;

// Battery voltage compensation
static const bool  BATT_COMPENSATION_ENABLE = false;
static const int   BATT_PIN                 = 34;
static const float BATT_VDIV_RATIO          = 2.0f;
static const float BATT_NOMINAL_V           = 4.2f;
static const float BATT_MIN_V               = 3.0f;

// ---------------- PID gains ----------------

// Outer angle loop
float ANGLE_KP_ROLL  = 5.0f,  ANGLE_KI_ROLL  = 0.0f,  ANGLE_KD_ROLL  = 0.0f;
float ANGLE_KP_PITCH = 5.0f,  ANGLE_KI_PITCH = 0.0f,  ANGLE_KD_PITCH = 0.0f;

// Inner rate loop
float RATE_KP_ROLL   = 0.90f, RATE_KI_ROLL   = 0.12f, RATE_KD_ROLL   = 0.010f;
float RATE_KP_PITCH  = 0.90f, RATE_KI_PITCH  = 0.12f, RATE_KD_PITCH  = 0.010f;
float RATE_KP_YAW    = 0.30f, RATE_KI_YAW    = 0.08f, RATE_KD_YAW    = 0.000f;

// Limits
float ANGLE_I_LIMIT   = 25.0f;
float RATE_I_LIMIT    = 80.0f;
float ANGLE_OUT_LIMIT = MAX_ANGLE_RATE_DPS;
float RATE_OUT_LIMIT  = 100.0f;

// Enable yaw stabilization
bool ENABLE_YAW_CONTROL = true;

// ============================================================
// TYPES
// ============================================================
struct PID {
  float kp, ki, kd;
  float integ;
  float prevError;
  float deriv;
  float iLimit;
  float outLimit;
};

struct Vec3f {
  float x, y, z;
};

struct ControlInput {
  float throttle;
  float roll;
  float pitch;
  float yaw;
};

struct AttitudeState {
  float rollDeg;
  float pitchDeg;
  float gyroRollDps;
  float gyroPitchDps;
  float gyroYawDps;
};

struct PIDSnapshot {
  float arI, arO;
  float apI, apO;
  float rrI, rrD, rrO;
  float rpI, rpD, rpO;
  float ryI, ryD, ryO;
};

// ============================================================
// GLOBALS
// ============================================================
PID pidAngleRoll  {0,0,0, 0,0,0, 0,0};
PID pidAnglePitch {0,0,0, 0,0,0, 0,0};
PID pidRateRoll   {0,0,0, 0,0,0, 0,0};
PID pidRatePitch  {0,0,0, 0,0,0, 0,0};
PID pidRateYaw    {0,0,0, 0,0,0, 0,0};

AttitudeState att      = {0,0,0,0,0};
Vec3f         accel    = {0,0,0};
Vec3f         gyro     = {0,0,0};
Vec3f         gyroBias = {0,0,0};

PIDSnapshot pidSnap = {};

SemaphoreHandle_t inputMutex = NULL;
ControlInput sharedInput     = {0,0,0,0};
uint32_t     sharedInputMs   = 0;
bool         sharedArmed     = false;

// Local copies for flight loop
ControlInput latestInput = {0,0,0,0};
uint32_t     lastInputMs = 0;
bool         armed       = false;

uint32_t imuFailCount     = 0;
uint32_t lastLoopUs       = 0;
uint8_t  angleLoopCounter = 0;

// ============================================================
// HTML CONTROL PAGE
// ============================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Quadcopter Control</title>
  <style>
    body { font-family: Arial, sans-serif; margin: 18px; background: #f5f5f5; }
    .card { background: white; border-radius: 12px; padding: 16px; margin-bottom: 16px; box-shadow: 0 2px 8px rgba(0,0,0,0.1); }
    h2, h3 { margin-top: 0; }
    .row { margin-bottom: 14px; }
    label { display: block; margin-bottom: 6px; font-weight: bold; }
    input[type=range] { width: 100%; }
    .btnrow { display: flex; gap: 12px; flex-wrap: wrap; }
    button { padding: 12px 18px; border: none; border-radius: 10px; font-size: 16px; cursor: pointer; }
    .arm    { background: #2e7d32; color: white; }
    .stop   { background: #c62828; color: white; }
    .center { background: #1565c0; color: white; }
    .readout { font-family: monospace; background: #eee; padding: 10px; border-radius: 8px; white-space: pre; }
  </style>
</head>
<body>
  <div class="card">
    <h2>Quadcopter Control</h2>
    <p>Throttle is manual. Roll/pitch are self-level targets. Yaw is rate command.</p>
    <div class="btnrow">
      <button class="arm"    onclick="armQuad()">ARM</button>
      <button class="stop"   onclick="stopQuad()">STOP</button>
      <button class="center" onclick="centerAxes()">Center Roll/Pitch/Yaw</button>
    </div>
  </div>

  <div class="card">
    <div class="row">
      <label>Throttle: <span id="tVal">0</span>%</label>
      <input type="range" min="0" max="100" value="0" id="throttle" oninput="updateValues()">
    </div>
    <div class="row">
      <label>Roll: <span id="rVal">0</span>%</label>
      <input type="range" min="-100" max="100" value="0" id="roll" oninput="updateValues()">
    </div>
    <div class="row">
      <label>Pitch: <span id="pVal">0</span>%</label>
      <input type="range" min="-100" max="100" value="0" id="pitch" oninput="updateValues()">
    </div>
    <div class="row">
      <label>Yaw: <span id="yVal">0</span>%</label>
      <input type="range" min="-100" max="100" value="0" id="yaw" oninput="updateValues()">
    </div>
  </div>

  <div class="card">
    <h3>IMU / State</h3>
    <div class="readout" id="stateBox">Loading...</div>
  </div>

  <div class="card">
    <h3>PID Debug</h3>
    <div class="readout" id="pidBox">Loading...</div>
  </div>

<script>
function norm(v) { return (parseInt(v,10)/100).toFixed(2); }

function updateValues() {
  document.getElementById('tVal').textContent  = document.getElementById('throttle').value;
  document.getElementById('rVal').textContent  = document.getElementById('roll').value;
  document.getElementById('pVal').textContent  = document.getElementById('pitch').value;
  document.getElementById('yVal').textContent  = document.getElementById('yaw').value;
}

function sendCtrl() {
  const t = norm(document.getElementById('throttle').value);
  const r = norm(document.getElementById('roll').value);
  const p = norm(document.getElementById('pitch').value);
  const y = norm(document.getElementById('yaw').value);
  fetch(`/ctrl?t=${t}&r=${r}&p=${p}&y=${y}`).catch(()=>{});
}

function armQuad()  { fetch('/arm',  {method:'POST'}).catch(()=>{}); }

function stopQuad() {
  fetch('/stop', {method:'POST'}).catch(()=>{});
  ['throttle','roll','pitch','yaw'].forEach(id => document.getElementById(id).value = 0);
  updateValues();
}

function centerAxes() {
  ['roll','pitch','yaw'].forEach(id => document.getElementById(id).value = 0);
  updateValues();
}

async function pollState() {
  try {
    const j = await (await fetch('/imu')).json();
    document.getElementById('stateBox').textContent =
      `armed=${j.armed}  imuFails=${j.imuFails}\n` +
      `roll=${j.roll.toFixed(2)} deg    pitch=${j.pitch.toFixed(2)} deg\n` +
      `gx=${j.gx.toFixed(2)} dps  gy=${j.gy.toFixed(2)} dps  gz=${j.gz.toFixed(2)} dps\n` +
      `batt=${j.batt.toFixed(2)} V`;
  } catch(e) {}
}

async function pollPID() {
  try {
    const j = await (await fetch('/pid')).json();
    document.getElementById('pidBox').textContent =
      `-- Angle Loop --\n` +
      `roll   integ=${j.arI.toFixed(2)}  out=${j.arO.toFixed(2)}\n` +
      `pitch  integ=${j.apI.toFixed(2)}  out=${j.apO.toFixed(2)}\n` +
      `-- Rate Loop --\n` +
      `roll   integ=${j.rrI.toFixed(2)}  deriv=${j.rrD.toFixed(2)}  out=${j.rrO.toFixed(2)}\n` +
      `pitch  integ=${j.rpI.toFixed(2)}  deriv=${j.rpD.toFixed(2)}  out=${j.rpO.toFixed(2)}\n` +
      `yaw    integ=${j.ryI.toFixed(2)}  deriv=${j.ryD.toFixed(2)}  out=${j.ryO.toFixed(2)}`;
  } catch(e) {}
}

updateValues();
setInterval(sendCtrl,  50);
setInterval(pollState, 150);
setInterval(pollPID,   200);
</script>
</body>
</html>
)rawliteral";

// ============================================================
// UTILS
// ============================================================
static inline float clampf(float x, float lo, float hi) {
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline int clampi(int x, int lo, int hi) {
  return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline float maxf(float a, float b) {
  return (a > b) ? a : b;
}

float applyExpo(float input, float expo) {
  return input * (1.0f - expo) + (input * fabsf(input)) * expo;
}

void resetPID(PID &p) {
  p.integ = 0.0f;
  p.prevError = 0.0f;
  p.deriv = 0.0f;
}

void resetAllPIDs() {
  resetPID(pidAngleRoll);
  resetPID(pidAnglePitch);
  resetPID(pidRateRoll);
  resetPID(pidRatePitch);
  resetPID(pidRateYaw);
}

float updatePID(PID &p, float error, float dt, bool integEnable = true) {
  if (integEnable) {
    p.integ += error * dt;
    p.integ = clampf(p.integ, -p.iLimit, p.iLimit);
  }

  float rawDeriv = (error - p.prevError) / dt;
  p.deriv = DERIV_LPF_ALPHA * p.deriv + (1.0f - DERIV_LPF_ALPHA) * rawDeriv;
  p.prevError = error;

  float out = p.kp * error + p.ki * p.integ + p.kd * p.deriv;
  return clampf(out, -p.outLimit, p.outLimit);
}

void loadPIDGains() {
  pidAngleRoll.kp = ANGLE_KP_ROLL;
  pidAngleRoll.ki = ANGLE_KI_ROLL;
  pidAngleRoll.kd = ANGLE_KD_ROLL;
  pidAngleRoll.iLimit = ANGLE_I_LIMIT;
  pidAngleRoll.outLimit = ANGLE_OUT_LIMIT;

  pidAnglePitch.kp = ANGLE_KP_PITCH;
  pidAnglePitch.ki = ANGLE_KI_PITCH;
  pidAnglePitch.kd = ANGLE_KD_PITCH;
  pidAnglePitch.iLimit = ANGLE_I_LIMIT;
  pidAnglePitch.outLimit = ANGLE_OUT_LIMIT;

  pidRateRoll.kp = RATE_KP_ROLL;
  pidRateRoll.ki = RATE_KI_ROLL;
  pidRateRoll.kd = RATE_KD_ROLL;
  pidRateRoll.iLimit = RATE_I_LIMIT;
  pidRateRoll.outLimit = RATE_OUT_LIMIT;

  pidRatePitch.kp = RATE_KP_PITCH;
  pidRatePitch.ki = RATE_KI_PITCH;
  pidRatePitch.kd = RATE_KD_PITCH;
  pidRatePitch.iLimit = RATE_I_LIMIT;
  pidRatePitch.outLimit = RATE_OUT_LIMIT;

  pidRateYaw.kp = RATE_KP_YAW;
  pidRateYaw.ki = RATE_KI_YAW;
  pidRateYaw.kd = RATE_KD_YAW;
  pidRateYaw.iLimit = RATE_I_LIMIT;
  pidRateYaw.outLimit = RATE_OUT_LIMIT;
}

// ============================================================
// MOTOR OUTPUT
// ============================================================
void initMotors() {
  for (int i = 0; i < 4; i++) {
    ledcAttach(MOTOR_PIN[i], LEDC_FREQ_HZ, LEDC_RESOLUTION);
    ledcWrite(MOTOR_PIN[i], 0);
  }
}

void writeMotorRaw(uint8_t idx, int pwm) {
  pwm = clampi(pwm, 0, PWM_MAX);
  if (!MOTOR_ENABLED[idx]) pwm = 0;
  ledcWrite(MOTOR_PIN[idx], pwm);
}

void stopAllMotors() {
  for (int i = 0; i < 4; i++) writeMotorRaw(i, 0);
}

void mixAndWrite(float throttle01, float rollCorr, float pitchCorr, float yawCorr) {
  const float MIX_SCALE = MIX_AUTHORITY / RATE_OUT_LIMIT;

  float rc = rollCorr  * MIX_SCALE;
  float pc = pitchCorr * MIX_SCALE;
  float yc = yawCorr   * MIX_SCALE;

  float m[4];
  m[0] = throttle01 + rc + pc + yc;  // FL
  m[1] = throttle01 - rc + pc - yc;  // FR
  m[2] = throttle01 - rc - pc + yc;  // RR
  m[3] = throttle01 + rc - pc - yc;  // RL

  float maxM = m[0];
  for (int i = 1; i < 4; i++) {
    if (m[i] > maxM) maxM = m[i];
  }

  if (maxM > 1.0f) {
    float inv = 1.0f / maxM;
    for (int i = 0; i < 4; i++) m[i] *= inv;
  }

  for (int i = 0; i < 4; i++) {
    m[i] *= MOTOR_SCALE[i];
    float v = clampf(m[i], 0.0f, 1.0f);
    int pwm = (int)(v * PWM_MAX);
    if (pwm > 0 && pwm < PWM_MIN_SPOOL) pwm = PWM_MIN_SPOOL;
    writeMotorRaw(i, pwm);
  }
}

// ============================================================
// MPU6050
// ============================================================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuReadRaw(int16_t &ax, int16_t &ay, int16_t &az,
                int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

void initMPU() {
  mpuWrite(0x6B, 0x00);
  mpuWrite(0x1B, 0x08);
  mpuWrite(0x1C, 0x10);
  mpuWrite(0x1A, MPU_DLPF);

  uint8_t div = (uint8_t)((1000UL / LOOP_HZ) - 1);
  mpuWrite(0x19, div);

  delay(100);
}

void calibrateGyro() {
  const int N = 800;
  float sx = 0, sy = 0, sz = 0;

  for (int i = 0; i < N; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) {
      sx += (float)gx / 65.5f;
      sy += (float)gy / 65.5f;
      sz += (float)gz / 65.5f;
    }
    delay(2);
  }

  gyroBias.x = sx / N;
  gyroBias.y = sy / N;
  gyroBias.z = sz / N;
}

bool updateIMU(float dt) {
  int16_t ax, ay, az, gx, gy, gz;
  if (!mpuReadRaw(ax, ay, az, gx, gy, gz)) return false;

  accel.x = (float)ax / 4096.0f;
  accel.y = (float)ay / 4096.0f;
  accel.z = (float)az / 4096.0f;

  gyro.x = (float)gx / 65.5f - gyroBias.x;
  gyro.y = (float)gy / 65.5f - gyroBias.y;
  gyro.z = (float)gz / 65.5f - gyroBias.z;

  att.gyroRollDps  = gyro.x;
  att.gyroPitchDps = gyro.y;
  att.gyroYawDps   = gyro.z;

  att.rollDeg  += gyro.x * dt;
  att.pitchDeg += gyro.y * dt;

  angleLoopCounter++;
  if (angleLoopCounter >= ANGLE_LOOP_DIV) {
    angleLoopCounter = 0;

    float accelRoll  = atan2f(accel.y, accel.z) * 57.29578f;
    float accelPitch = atan2f(-accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z)) * 57.29578f;

    float mag = sqrtf(accel.x * accel.x + accel.y * accel.y + accel.z * accel.z);
    float blend = (fabsf(mag - 1.0f) < ACCEL_GATE_BAND) ? ACCEL_BLEND : 0.0f;

    att.rollDeg  = (1.0f - blend) * att.rollDeg  + blend * accelRoll;
    att.pitchDeg = (1.0f - blend) * att.pitchDeg + blend * accelPitch;
  }

  return true;
}

// ============================================================
// BATTERY VOLTAGE
// ============================================================
float readBattVoltage() {
  if (!BATT_COMPENSATION_ENABLE) return BATT_NOMINAL_V;
  float raw = (float)analogRead(BATT_PIN) * (3.3f / 4095.0f);
  return raw * BATT_VDIV_RATIO;
}

// ============================================================
// INPUT
// ============================================================
void syncInputFromShared() {
  if (xSemaphoreTake(inputMutex, 0) == pdTRUE) {
    latestInput = sharedInput;
    lastInputMs = sharedInputMs;
    armed = sharedArmed;
    xSemaphoreGive(inputMutex);
  }
}

// ============================================================
// FLIGHT CONTROL
// ============================================================
void flightControlStep(float dt) {
  syncInputFromShared();

  bool stale = (millis() - lastInputMs) > CTRL_TIMEOUT_MS;
  if (!armed || stale) {
    stopAllMotors();
    resetAllPIDs();
    return;
  }

  float expoRoll  = applyExpo(latestInput.roll,  INPUT_EXPO);
  float expoPitch = applyExpo(latestInput.pitch, INPUT_EXPO);
  float expoYaw   = applyExpo(latestInput.yaw,   INPUT_EXPO);

  float throttle = clampf(latestInput.throttle, 0.0f, 1.0f);

  if (BATT_COMPENSATION_ENABLE) {
    float batt = readBattVoltage();
    float scale = BATT_NOMINAL_V / maxf(batt, BATT_MIN_V);
    throttle = clampf(throttle * scale, 0.0f, 1.0f);
  }

  if (throttle > 0.0f) {
    float idle = (float)PWM_IDLE / (float)PWM_MAX;
    throttle = idle + throttle * (1.0f - idle);
  }

  bool integEnable = (latestInput.throttle > INTEG_ENABLE_THR);

  float rollMeas  = att.rollDeg  - ROLL_TRIM_DEG;
  float pitchMeas = att.pitchDeg - PITCH_TRIM_DEG;

  float targetRollDeg  =  expoRoll  * MAX_ANGLE_DEG;
  float targetPitchDeg = -expoPitch * MAX_ANGLE_DEG;
  float targetYawRate  =  expoYaw   * MAX_YAW_RATE_DPS;

  float rollAngleErr  = targetRollDeg  - rollMeas;
  float pitchAngleErr = targetPitchDeg - pitchMeas;

  float targetRollRate  = updatePID(pidAngleRoll,  rollAngleErr,  dt, integEnable);
  float targetPitchRate = updatePID(pidAnglePitch, pitchAngleErr, dt, integEnable);

  targetRollRate  = clampf(targetRollRate,  -MAX_ANGLE_RATE_DPS, MAX_ANGLE_RATE_DPS);
  targetPitchRate = clampf(targetPitchRate, -MAX_ANGLE_RATE_DPS, MAX_ANGLE_RATE_DPS);

  float rollRateErr  = targetRollRate  - att.gyroRollDps;
  float pitchRateErr = targetPitchRate - att.gyroPitchDps;
  float yawRateErr   = targetYawRate   - att.gyroYawDps;

  float rollCorr  = updatePID(pidRateRoll,  rollRateErr,  dt, integEnable);
  float pitchCorr = updatePID(pidRatePitch, pitchRateErr, dt, integEnable);
  float yawCorr   = ENABLE_YAW_CONTROL ? updatePID(pidRateYaw, yawRateErr, dt, integEnable) : 0.0f;

  pidSnap.arI = pidAngleRoll.integ;   pidSnap.arO = targetRollRate;
  pidSnap.apI = pidAnglePitch.integ;  pidSnap.apO = targetPitchRate;
  pidSnap.rrI = pidRateRoll.integ;    pidSnap.rrD = pidRateRoll.deriv;   pidSnap.rrO = rollCorr;
  pidSnap.rpI = pidRatePitch.integ;   pidSnap.rpD = pidRatePitch.deriv;  pidSnap.rpO = pitchCorr;
  pidSnap.ryI = pidRateYaw.integ;     pidSnap.ryD = pidRateYaw.deriv;    pidSnap.ryO = yawCorr;

  mixAndWrite(throttle, rollCorr, pitchCorr, yawCorr);
}

// ============================================================
// WEB TASK
// ============================================================
void webTask(void *param) {
  for (;;) {
    server.handleClient();
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}

// ============================================================
// WEB HANDLERS
// ============================================================
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleCtrl() {
  float t = 0, r = 0, p = 0, y = 0;

  if (xSemaphoreTake(inputMutex, portMAX_DELAY) == pdTRUE) {
    t = sharedInput.throttle;
    r = sharedInput.roll;
    p = sharedInput.pitch;
    y = sharedInput.yaw;
    xSemaphoreGive(inputMutex);
  }

  if (server.hasArg("t")) t = server.arg("t").toFloat();
  if (server.hasArg("r")) r = server.arg("r").toFloat();
  if (server.hasArg("p")) p = server.arg("p").toFloat();
  if (server.hasArg("y")) y = server.arg("y").toFloat();

  if (xSemaphoreTake(inputMutex, portMAX_DELAY) == pdTRUE) {
    sharedInput.throttle = clampf(t,  0.0f, 1.0f);
    sharedInput.roll     = clampf(r, -1.0f, 1.0f);
    sharedInput.pitch    = clampf(p, -1.0f, 1.0f);
    sharedInput.yaw      = clampf(y, -1.0f, 1.0f);
    sharedInputMs        = millis();
    xSemaphoreGive(inputMutex);
  }

  server.send(200, "text/plain", "OK");
}

void handleArm() {
  if (xSemaphoreTake(inputMutex, portMAX_DELAY) == pdTRUE) {
    sharedInput = {0,0,0,0};
    sharedArmed = true;
    sharedInputMs = millis();
    xSemaphoreGive(inputMutex);
  }

  resetAllPIDs();
  server.send(200, "text/plain", "ARMED");
}

void handleStop() {
  if (xSemaphoreTake(inputMutex, portMAX_DELAY) == pdTRUE) {
    sharedArmed = false;
    sharedInput = {0,0,0,0};
    sharedInputMs = millis();
    xSemaphoreGive(inputMutex);
  }

  resetAllPIDs();
  stopAllMotors();
  server.send(200, "text/plain", "STOPPED");
}

void handleIMU() {
  char json[256];
  snprintf(json, sizeof(json),
    "{\"armed\":%d,\"roll\":%.2f,\"pitch\":%.2f,"
    "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
    "\"batt\":%.2f,\"imuFails\":%lu}",
    armed ? 1 : 0,
    att.rollDeg - ROLL_TRIM_DEG,
    att.pitchDeg - PITCH_TRIM_DEG,
    att.gyroRollDps, att.gyroPitchDps, att.gyroYawDps,
    readBattVoltage(), (unsigned long)imuFailCount);
  server.send(200, "application/json", json);
}

void handlePID() {
  char json[512];
  snprintf(json, sizeof(json),
    "{\"arI\":%.2f,\"arO\":%.2f,"
    "\"apI\":%.2f,\"apO\":%.2f,"
    "\"rrI\":%.2f,\"rrD\":%.2f,\"rrO\":%.2f,"
    "\"rpI\":%.2f,\"rpD\":%.2f,\"rpO\":%.2f,"
    "\"ryI\":%.2f,\"ryD\":%.2f,\"ryO\":%.2f}",
    pidSnap.arI, pidSnap.arO,
    pidSnap.apI, pidSnap.apO,
    pidSnap.rrI, pidSnap.rrD, pidSnap.rrO,
    pidSnap.rpI, pidSnap.rpD, pidSnap.rpO,
    pidSnap.ryI, pidSnap.ryD, pidSnap.ryO);
  server.send(200, "application/json", json);
}

// ============================================================
// FLIGHT TASK
// ============================================================
void flightTask(void *param) {
  lastLoopUs = micros();

  for (;;) {
    uint32_t now = micros();
    if ((uint32_t)(now - lastLoopUs) < LOOP_US) {
      taskYIELD();
      continue;
    }

    float dt = (now - lastLoopUs) * 1e-6f;
    lastLoopUs += LOOP_US;
    dt = clampf(dt, 0.0005f, 0.05f);

    if (!updateIMU(dt)) {
      imuFailCount++;
      if (xSemaphoreTake(inputMutex, 0) == pdTRUE) {
        sharedArmed = false;
        xSemaphoreGive(inputMutex);
      }
      armed = false;
      stopAllMotors();
      resetAllPIDs();
      continue;
    }

    flightControlStep(dt);

    static uint32_t lastPrint = 0;
    if (millis() - lastPrint > 100) {
      lastPrint = millis();
      Serial.printf(
        "armed=%d roll=%.2f pitch=%.2f gx=%.2f gy=%.2f gz=%.2f imuFails=%lu\n",
        armed ? 1 : 0,
        att.rollDeg - ROLL_TRIM_DEG,
        att.pitchDeg - PITCH_TRIM_DEG,
        att.gyroRollDps, att.gyroPitchDps, att.gyroYawDps,
        (unsigned long)imuFailCount
      );
    }
  }
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  inputMutex = xSemaphoreCreateMutex();

  initMotors();
  stopAllMotors();

  Wire.begin();
  Wire.setClock(1000000);

  initMPU();

  Serial.println("Keep quad still — calibrating gyro...");
  calibrateGyro();
  Serial.println("Gyro calibration done.");

  delay(300);
  // Uncomment to auto-zero attitude on boot:
  // ROLL_TRIM_DEG  = att.rollDeg;
  // PITCH_TRIM_DEG = att.pitchDeg;

  loadPIDGains();
  resetAllPIDs();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  server.on("/",     handleRoot);
  server.on("/ctrl", HTTP_GET,  handleCtrl);
  server.on("/arm",  HTTP_POST, handleArm);
  server.on("/stop", HTTP_POST, handleStop);
  server.on("/imu",  HTTP_GET,  handleIMU);
  server.on("/pid",  HTTP_GET,  handlePID);
  server.begin();

  sharedInputMs = millis();

  xTaskCreatePinnedToCore(webTask,    "webTask",    8192, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(flightTask, "flightTask", 4096, NULL, 2, NULL, 1);
}

void loop() {
  vTaskDelay(1000 / portTICK_PERIOD_MS);
}