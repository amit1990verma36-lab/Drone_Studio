/*
 * Drone_BLE_Only.ino
 * ==================
 * ESP32-C3 SuperMini Quadcopter Flight Controller — FINAL 1S 1200mAh BLE VERSION
 * (NO BMP280, NO WiFi on FC! Camera runs standalone ESP32-CAM-FPV Wi-Fi AP.)
 *
 * 100% compatible with Drone_Studio BLE mode (Nordic UART Service)
 * PROPS HATA KAR HI BENCH TEST & CALIBRATION KAREIN!
 *
 * Arduino IDE Setup:
 *   - Board:   "ESP32C3 Dev Module" (Core 2.x ya 3.x dono supported!)
 *   - USB CDC On Boot: "Enabled" (Serial Monitor ke liye!)
 *   - Library: KOI EXTRA LIBRARY INSTALL NAHI KARNI!
 *              (Built-in Wire, Preferences, BLEDevice, BLEServer, BLEUtils, BLE2902)
 *   - POWER RULE: 5V pin par external 5V Boost ya USB-C — dono ek saath KABHI mat lagao!
 *
 * ESP32-C3 SuperMini Pinout (1S 1200mAh LiPo • NO BMP280):
 *   M1 FR (CW)  = GPIO 0  (N-MOSFET Gate + 10k pull-down)
 *   M2 FL (CCW) = GPIO 1  (N-MOSFET Gate + 10k pull-down)
 *   M3 RR (CCW) = GPIO 3  (N-MOSFET Gate + 10k pull-down)
 *   M4 RL (CW)  = GPIO 10 (N-MOSFET Gate + 10k pull-down)
 *   MPU-6050    = SDA GPIO 6, SCL GPIO 7 (addr 0x68, 3.3V)
 *   1S LiPo ADC = GPIO 4  (100k + 100k divider -> ratio 2.00, max 2.10V!)
 *   Status LED  = GPIO 8  (Onboard blue LED, active LOW)
 *   BOOT Button = GPIO 9  (FREE — untouched!)
 */

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ===================== BLE CONFIG (Nordic UART) =====================
#define BLE_DEVICE_NAME   "ESPDrone-FC"
#define UART_SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define UART_RX_UUID      "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define UART_TX_UUID      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

// ===================== ESP32-C3 SUPERMINI PIN DEFINITIONS ===========
static const uint8_t PIN_M1      = 0;   // Front-Right (CW)
static const uint8_t PIN_M2      = 1;   // Front-Left  (CCW)
static const uint8_t PIN_M3      = 3;   // Rear-Right  (CCW)
static const uint8_t PIN_M4      = 10;  // Rear-Left   (CW)

static const uint8_t PIN_SDA     = 6;   // MPU-6050 SDA (off strapping pins!)
static const uint8_t PIN_SCL     = 7;   // MPU-6050 SCL (off strapping pins!)
static const uint8_t PIN_BATT    = 4;   // ADC1_CH4 (BLE safe!)
static const uint8_t PIN_LED     = 8;   // Onboard blue LED (active LOW)

// 1S 1200mAh LiPo divider: (100k + 100k) / 100k = 2.00 (4.2V full -> 2.10V ADC)
static const float BATT_DIVIDER_RATIO = 2.00f;
static const float BATT_MIN_DETECT_V  = 2.50f;
static const float BATT_WARN_V        = 3.55f;
static const float BATT_CRIT_V        = 3.35f;

// 1S Brushed Coreless Motor MOSFET PWM (16 kHz, 10-bit = 0..1023)
static const uint32_t MOTOR_FREQ = 16000;
static const uint8_t  MOTOR_RES  = 10;
static const uint16_t MOTOR_MAX  = (1U << MOTOR_RES) - 1;  // 1023
static const uint16_t MOTOR_IDLE = 90;  // gentle spin threshold (~9%)

static const uint8_t MOTOR_PINS[4] = {PIN_M1, PIN_M2, PIN_M3, PIN_M4};
static const uint8_t MOTOR_CHS[4]  = {0, 1, 2, 3};

// ===================== I2C SENSOR (MPU-6050 ONLY; NO BMP280) ========
static uint8_t mpuAddr = 0x68;
static bool mpuReady = false;

// ===================== FLIGHT CONFIG & PID ==========================
static const float MAX_ANGLE_DEG       = 30.0f;
static const float MAX_YAW_DPS         = 150.0f;
static const float MAX_RATE_DPS        = 220.0f;
static const uint32_t PID_DT_US        = 4000;   // 250 Hz loop
static const uint32_t FAILSAFE_LAND_MS = 1200;
static const uint32_t FAILSAFE_KILL_MS = 6000;

struct PidParams {
  float rp, ri, rd;   // Roll & Pitch rate PID
  float yp, yi, yd;   // Yaw rate PID
  float ka;           // Outer Angle P
};

// Default = Drone_Studio "Balanced" preset
PidParams pid = {0.60f, 0.80f, 0.003f, 1.50f, 0.50f, 0.000f, 4.00f};

// ===================== GLOBAL STATE =================================
Preferences prefs;

BLEServer *pServer = nullptr;
BLECharacteristic *pTxChar = nullptr;
volatile bool deviceConnected = false;
bool oldDeviceConnected = false;

portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
static const size_t RX_BUF_SIZE = 512;
char rxBuf[RX_BUF_SIZE];
volatile size_t rxHead = 0, rxTail = 0;

char lineBuf[128];
size_t lineLen = 0;

// Incoming stick commands (from C:thr,roll,pitch,yaw)
int cmdThr = 0;       // 0..1000
int cmdRoll = 0;      // -500..500
int cmdPitch = 0;     // -500..500
int cmdYaw = 0;       // -500..500
uint32_t lastCmdMs = 0;

// Flight states
bool armed = false;
bool landingMode = false;
bool linkFail = false;
float landThr = 0.0f;
float battVolts = 0.0f;

// IMU state
float gxOff = 0, gyOff = 0, gzOff = 0;
float rollOff = 0, pitchOff = 0;
float estRoll = 0, estPitch = 0;
float gyroX = 0, gyroY = 0, gyroZ = 0;

// PID runtime memory
float iRoll = 0, iPitch = 0, iYaw = 0;
float prevRollErr = 0, prevPitchErr = 0, prevYawErr = 0;
float dRollFilt = 0, dPitchFilt = 0, dYawFilt = 0;

// Motor test state (sirf DISARMED mein!)
int testMotorIdx = -1;
uint16_t testMotorDuty = 0;
uint32_t testEndMs = 0;

// Timers
uint32_t lastPidUs = 0;
uint32_t lastBattMs = 0;
uint32_t lastAttTxMs = 0;
uint32_t lastStatTxMs = 0;
uint32_t lastLowBattMsgMs = 0;
uint32_t lastLedMs = 0;
bool ledState = false;

// ===================== 1S MOSFET PWM HELPERS ========================
void writeMotorDuty(uint8_t idx, uint16_t duty) {
  if (idx >= 4) return;
  duty = min(duty, MOTOR_MAX);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PINS[idx], duty);
#else
  ledcWrite(MOTOR_CHS[idx], duty);
#endif
}

void writeAllMotors(uint16_t duty) {
  for (uint8_t i = 0; i < 4; i++) writeMotorDuty(i, duty);
}

void setupMotors() {
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PINS[i], MOTOR_FREQ, MOTOR_RES);
#else
    ledcSetup(MOTOR_CHS[i], MOTOR_FREQ, MOTOR_RES);
    ledcAttachPin(MOTOR_PINS[i], MOTOR_CHS[i]);
#endif
  }
  writeAllMotors(0);
}

void resetPidIntegrators() {
  iRoll = iPitch = iYaw = 0.0f;
  prevRollErr = prevPitchErr = prevYawErr = 0.0f;
  dRollFilt = dPitchFilt = dYawFilt = 0.0f;
}

// ===================== BLE HELPERS ==================================
void bleSendLine(const char *msg) {
  if (!deviceConnected || !pTxChar) return;
  String out = String(msg) + "\n";
  size_t len = out.length();
  for (size_t i = 0; i < len; i += 20) {
    size_t n = min((size_t)20, len - i);
    pTxChar->setValue((uint8_t *)(out.c_str() + i), n);
    pTxChar->notify();
    if (i + 20 < len) delay(2);
  }
}

void sendStatus() {
  char msg[24];
  snprintf(msg, sizeof(msg), "S:%d,0,%d", armed ? 1 : 0, linkFail ? 1 : 0);
  bleSendLine(msg);
}

void sendError(const char *text) {
  char msg[96];
  snprintf(msg, sizeof(msg), "E:%.90s", text);
  bleSendLine(msg);
  Serial.printf("[FC] %s\n", text);
}

void disarmNow(const char *reason) {
  armed = false;
  landingMode = false;
  cmdThr = 0;
  resetPidIntegrators();
  writeAllMotors(0);
  sendStatus();
  if (reason && reason[0]) sendError(reason);
}

// ===================== NVS PID STORAGE ==============================
void savePid() {
  prefs.begin("drone", false);
  prefs.putBytes("pid", &pid, sizeof(pid));
  prefs.end();
}

void loadPid() {
  prefs.begin("drone", true);
  if (prefs.getBytesLength("pid") == sizeof(pid)) {
    PidParams tmp;
    prefs.getBytes("pid", &tmp, sizeof(tmp));
    if (isfinite(tmp.rp) && isfinite(tmp.ri) && isfinite(tmp.rd) &&
        isfinite(tmp.yp) && isfinite(tmp.yi) && isfinite(tmp.yd) &&
        isfinite(tmp.ka) && tmp.rp >= 0 && tmp.yp >= 0 && tmp.ka >= 0) {
      pid = tmp;
    }
  }
  prefs.end();
}

// ===================== I2C LOW-LEVEL ================================
bool i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom(addr, len);
  if (got != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// ===================== MPU-6050 DRIVER ==============================
bool initMPU6050() {
  uint8_t candidates[2] = {0x68, 0x69};
  for (uint8_t c = 0; c < 2; c++) {
    uint8_t who = 0;
    if (i2cReadBytes(candidates[c], 0x75, &who, 1) && (who == 0x68 || who == 0x70 || who == 0x71)) {
      mpuAddr = candidates[c];
      i2cWriteByte(mpuAddr, 0x6B, 0x01);  // Wake, PLL with X gyro
      delay(50);
      i2cWriteByte(mpuAddr, 0x1A, 0x03);  // DLPF ~44Hz
      i2cWriteByte(mpuAddr, 0x1B, 0x08);  // Gyro +/- 500 dps
      i2cWriteByte(mpuAddr, 0x1C, 0x10);  // Accel +/- 8g
      Serial.printf("[I2C] MPU-6050 ready at 0x%02X (WHO=0x%02X)\n", mpuAddr, who);
      return true;
    }
  }
  Serial.println("[I2C] ERROR: MPU-6050 not found!");
  return false;
}

bool readMPU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  uint8_t raw[14];
  if (!i2cReadBytes(mpuAddr, 0x3B, raw, 14)) return false;

  int16_t rawAx = (int16_t)((raw[0] << 8) | raw[1]);
  int16_t rawAy = (int16_t)((raw[2] << 8) | raw[3]);
  int16_t rawAz = (int16_t)((raw[4] << 8) | raw[5]);
  int16_t rawGx = (int16_t)((raw[8] << 8) | raw[9]);
  int16_t rawGy = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t rawGz = (int16_t)((raw[12] << 8) | raw[13]);

  ax = rawAx / 4096.0f;
  ay = rawAy / 4096.0f;
  az = rawAz / 4096.0f;
  gx = (rawGx / 65.5f) - gxOff;
  gy = (rawGy / 65.5f) - gyOff;
  gz = (rawGz / 65.5f) - gzOff;
  return true;
}

void calibrateSensors() {
  if (!mpuReady) {
    sendError("CAL fail: MPU-6050 missing");
    return;
  }
  Serial.println("[CAL] Keep drone FLAT & STILL...");
  gxOff = gyOff = gzOff = 0;
  rollOff = pitchOff = 0;

  double sumGx = 0, sumGy = 0, sumGz = 0;
  double sumR = 0, sumP = 0;
  const int SAMPLES = 250;
  int valid = 0;

  for (int i = 0; i < SAMPLES; i++) {
    float ax, ay, az, gx, gy, gz;
    if (readMPU(ax, ay, az, gx, gy, gz)) {
      sumGx += gx; sumGy += gy; sumGz += gz;
      sumR += atan2f(ay, az) * 57.29578f;
      sumP += atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
      valid++;
    }
    delay(4);
  }

  if (valid > 50) {
    gxOff = (float)(sumGx / valid);
    gyOff = (float)(sumGy / valid);
    gzOff = (float)(sumGz / valid);
    rollOff = (float)(sumR / valid);
    pitchOff = (float)(sumP / valid);
    estRoll = estPitch = 0.0f;
  }

  Serial.printf("[CAL] Done! gOff=(%.2f,%.2f,%.2f) rOff=%.2f pOff=%.2f\n",
                gxOff, gyOff, gzOff, rollOff, pitchOff);
}

// ===================== BLE CALLBACKS ================================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override {
    (void)s;
    deviceConnected = true;
    linkFail = false;
    lastCmdMs = millis();
    Serial.println("[BLE] Client connected");
  }
  void onDisconnect(BLEServer *s) override {
    (void)s;
    deviceConnected = false;
    if (armed) {
      if (cmdThr >= 120) {
        linkFail = true;
        landingMode = true;
        landThr = (float)cmdThr;
        Serial.println("[BLE] Link lost airborne — auto LAND failsafe!");
      } else {
        armed = false;
        landingMode = false;
        cmdThr = 0;
        writeAllMotors(0);
        Serial.println("[BLE] Link lost on ground — DISARMED");
      }
    } else {
      testMotorIdx = -1;
      writeAllMotors(0);
    }
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    const auto val = pChar->getValue();
    size_t len = val.length();
    const char *data = val.c_str();
    if (len == 0) return;

    portENTER_CRITICAL(&rxMux);
    for (size_t i = 0; i < len; i++) {
      size_t next = (rxHead + 1) % RX_BUF_SIZE;
      if (next != rxTail) {
        rxBuf[rxHead] = data[i];
        rxHead = next;
      }
    }
    portEXIT_CRITICAL(&rxMux);
  }
};

void setupBLE() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(247);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService *pService = pServer->createService(UART_SERVICE_UUID);

  pTxChar = pService->createCharacteristic(
    UART_TX_UUID,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pTxChar->addDescriptor(new BLE2902());

  BLECharacteristic *pRxChar = pService->createCharacteristic(
    UART_RX_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  pRxChar->setCallbacks(new RxCallbacks());

  pService->start();

  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(UART_SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] Advertising as: " BLE_DEVICE_NAME);
}

// ===================== COMMAND PARSER ===============================
void handleCommand(char *cmd) {
  while (*cmd == ' ' || *cmd == '\t') cmd++;
  size_t len = strlen(cmd);
  while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\r' || cmd[len - 1] == '\n')) {
    cmd[--len] = '\0';
  }
  if (len == 0) return;

  // Control stick packet: C:thr,roll,pitch,yaw
  if (cmd[0] == 'C' && cmd[1] == ':') {
    int t = 0, r = 0, p = 0, y = 0;
    if (sscanf(cmd + 2, "%d,%d,%d,%d", &t, &r, &p, &y) == 4) {
      cmdThr   = constrain(t, 0, 1000);
      cmdRoll  = constrain(r, -500, 500);
      cmdPitch = constrain(p, -500, 500);
      cmdYaw   = constrain(y, -500, 500);
      lastCmdMs = millis();
      if (linkFail) {
        linkFail = false;
        landingMode = false;
        sendStatus();
      }
    }
    return;
  }

  if (strcmp(cmd, "KILL") == 0) {
    testMotorIdx = -1;
    disarmNow("KILL executed — motors cut!");
    return;
  }

  if (strcmp(cmd, "DISARM") == 0) {
    disarmNow(nullptr);
    return;
  }

  if (strcmp(cmd, "ARM") == 0) {
    if (armed) return;
    if (!mpuReady) { sendError("ARM blocked: MPU-6050 missing"); return; }
    if (cmdThr > 80) { sendError("ARM blocked: Throttle > 8%"); return; }
    if (fabsf(estRoll) > 25.0f || fabsf(estPitch) > 25.0f) {
      sendError("ARM blocked: Drone flat rakho!");
      return;
    }
    if (battVolts > BATT_MIN_DETECT_V && battVolts < BATT_CRIT_V) {
      sendError("ARM blocked: Critical 1S LiPo < 3.35V!");
      return;
    }
    testMotorIdx = -1;
    resetPidIntegrators();
    landingMode = false;
    linkFail = false;
    lastCmdMs = millis();
    armed = true;
    sendStatus();
    if (battVolts < BATT_MIN_DETECT_V) sendError("USB mode (no 1S LiPo detected)");
    return;
  }

  if (strcmp(cmd, "LAND") == 0) {
    if (armed) {
      if (cmdThr >= 120) {
        landingMode = true;
        landThr = (float)cmdThr;
        sendStatus();
      } else {
        disarmNow("Already near ground — DISARMED");
      }
    }
    return;
  }

  // BMP280 removed in final 1S C3 setup
  if (cmd[0] == 'A' && cmd[1] == 'H' && cmd[2] == ':') {
    if (cmd[3] == '1') sendError("ALT HOLD unavailable: BMP280 removed");
    sendStatus();
    return;
  }

  if (cmd[0] == 'P' && cmd[2] == ':') {
    float p = 0, i = 0, d = 0;
    if (cmd[1] == 'R' && sscanf(cmd + 3, "%f,%f,%f", &p, &i, &d) == 3) {
      pid.rp = constrain(p, 0.0f, 5.0f);
      pid.ri = constrain(i, 0.0f, 5.0f);
      pid.rd = constrain(d, 0.0f, 0.05f);
      return;
    }
    if (cmd[1] == 'Y' && sscanf(cmd + 3, "%f,%f,%f", &p, &i, &d) == 3) {
      pid.yp = constrain(p, 0.0f, 8.0f);
      pid.yi = constrain(i, 0.0f, 5.0f);
      pid.yd = constrain(d, 0.0f, 0.05f);
      return;
    }
    if (cmd[1] == 'A') {
      pid.ka = constrain((float)atof(cmd + 3), 0.0f, 12.0f);
      return;
    }
  }

  if (strcmp(cmd, "SAVE") == 0) {
    savePid();
    sendError("PID saved to C3 flash");
    return;
  }

  if (strcmp(cmd, "CAL") == 0) {
    if (armed) { sendError("CAL blocked: pehle DISARM karein"); return; }
    calibrateSensors();
    sendError("CAL complete!");
    return;
  }

  // Motor test: T:<1..4>:<pct> (DISARMED only, max 25%)
  if (cmd[0] == 'T' && cmd[1] == ':') {
    if (armed) { sendError("Motor test blocked: ARMED!"); return; }
    int m = 0, pct = 0;
    if (sscanf(cmd + 2, "%d:%d", &m, &pct) == 2 && m >= 1 && m <= 4) {
      pct = constrain(pct, 0, 25);
      testMotorIdx = m - 1;
      testMotorDuty = (uint16_t)((pct / 100.0f) * MOTOR_MAX);
      testEndMs = millis() + 800;
      writeAllMotors(0);
      writeMotorDuty(testMotorIdx, testMotorDuty);
      Serial.printf("[TEST] M%d at %d%% (duty=%u)\n", m, pct, testMotorDuty);
    }
    return;
  }

  Serial.printf("[CMD] Unknown: %s\n", cmd);
}

void processBleRx() {
  char c;
  while (true) {
    bool hasByte = false;
    portENTER_CRITICAL(&rxMux);
    if (rxTail != rxHead) {
      c = rxBuf[rxTail];
      rxTail = (rxTail + 1) % RX_BUF_SIZE;
      hasByte = true;
    }
    portEXIT_CRITICAL(&rxMux);

    if (!hasByte) break;

    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleCommand(lineBuf);
      lineLen = 0;
    } else if (c != '\r') {
      if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
      else lineLen = 0;
    }
  }
}

// ===================== 250 Hz FLIGHT CONTROL LOOP ===================
void runFlightLoop(float dt) {
  float ax, ay, az, gx, gy, gz;
  if (mpuReady && readMPU(ax, ay, az, gx, gy, gz)) {
    gyroX = gx;
    gyroY = gy;
    gyroZ = gz;

    float accRoll  = atan2f(ay, az) * 57.29578f - rollOff;
    float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f - pitchOff;

    estRoll  = 0.98f * (estRoll + gx * dt)  + 0.02f * accRoll;
    estPitch = 0.98f * (estPitch + gy * dt) + 0.02f * accPitch;
  }

  if (!armed) {
    if (testMotorIdx >= 0 && millis() >= testEndMs) {
      writeAllMotors(0);
      testMotorIdx = -1;
    }
    return;
  }

  uint32_t nowMs = millis();
  if (nowMs - lastCmdMs > FAILSAFE_KILL_MS) {
    disarmNow("Failsafe KILL: link lost > 6s");
    return;
  }
  if (!landingMode && (nowMs - lastCmdMs > FAILSAFE_LAND_MS)) {
    if (cmdThr >= 120) {
      linkFail = true;
      landingMode = true;
      landThr = (float)cmdThr;
      sendStatus();
      sendError("Link lost — auto LAND");
    } else {
      disarmNow("Link lost on ground — DISARMED");
      return;
    }
  }

  float baseThr = (float)cmdThr;
  float tgtRollAng  = (cmdRoll  / 500.0f) * MAX_ANGLE_DEG;
  float tgtPitchAng = (cmdPitch / 500.0f) * MAX_ANGLE_DEG;
  float tgtYawRate  = (cmdYaw   / 500.0f) * MAX_YAW_DPS;

  if (landingMode) {
    tgtRollAng = 0.0f;
    tgtPitchAng = 0.0f;
    tgtYawRate = 0.0f;
    landThr -= 140.0f * dt;
    if (landThr <= 60.0f) {
      disarmNow("Auto LAND complete");
      return;
    }
    baseThr = landThr;
  }

  // Crash tilt cutoff (> 65 deg)
  if (fabsf(estRoll) > 65.0f || fabsf(estPitch) > 65.0f) {
    disarmNow("Crash cutoff: tilt > 65 deg");
    return;
  }

  // Idle ground cutoff (no integral windup)
  if (!landingMode && baseThr < 60.0f) {
    resetPidIntegrators();
    writeAllMotors(0);
    return;
  }

  float tgtRollRate  = constrain(pid.ka * (tgtRollAng  - estRoll),  -MAX_RATE_DPS, MAX_RATE_DPS);
  float tgtPitchRate = constrain(pid.ka * (tgtPitchAng - estPitch), -MAX_RATE_DPS, MAX_RATE_DPS);

  float rErr = tgtRollRate  - gyroX;
  float pErr = tgtPitchRate - gyroY;
  float yErr = tgtYawRate   - gyroZ;

  if (baseThr > 180.0f) {
    iRoll  = constrain(iRoll  + rErr * dt, -120.0f, 120.0f);
    iPitch = constrain(iPitch + pErr * dt, -120.0f, 120.0f);
    iYaw   = constrain(iYaw   + yErr * dt, -100.0f, 100.0f);
  }

  float dRollRaw  = (rErr - prevRollErr)  / dt;
  float dPitchRaw = (pErr - prevPitchErr) / dt;
  float dYawRaw   = (yErr - prevYawErr)   / dt;
  dRollFilt  = 0.7f * dRollFilt  + 0.3f * dRollRaw;
  dPitchFilt = 0.7f * dPitchFilt + 0.3f * dPitchRaw;
  dYawFilt   = 0.7f * dYawFilt   + 0.3f * dYawRaw;

  prevRollErr  = rErr;
  prevPitchErr = pErr;
  prevYawErr   = yErr;

  float uRoll  = constrain(pid.rp * rErr + pid.ri * iRoll  + constrain(pid.rd * dRollFilt,  -80.0f, 80.0f), -250.0f, 250.0f);
  float uPitch = constrain(pid.rp * pErr + pid.ri * iPitch + constrain(pid.rd * dPitchFilt, -80.0f, 80.0f), -250.0f, 250.0f);
  float uYaw   = constrain(pid.yp * yErr + pid.yi * iYaw   + constrain(pid.yd * dYawFilt,   -60.0f, 60.0f), -200.0f, 200.0f);

  // Quad-X Motor Mixer (1S brushed MOSFET duty: MOTOR_IDLE..MOTOR_MAX)
  float thrDuty = (float)MOTOR_IDLE + (baseThr / 1000.0f) * (float)(MOTOR_MAX - MOTOR_IDLE);
  writeMotorDuty(0, (uint16_t)constrain(thrDuty - uRoll + uPitch - uYaw, 0.0f, (float)MOTOR_MAX));
  writeMotorDuty(1, (uint16_t)constrain(thrDuty + uRoll + uPitch + uYaw, 0.0f, (float)MOTOR_MAX));
  writeMotorDuty(2, (uint16_t)constrain(thrDuty - uRoll - uPitch + uYaw, 0.0f, (float)MOTOR_MAX));
  writeMotorDuty(3, (uint16_t)constrain(thrDuty + uRoll - uPitch - uYaw, 0.0f, (float)MOTOR_MAX));
}

// ===================== PERIODIC TELEMETRY & LED =====================
void updateSlowTasks(uint32_t nowMs) {
  // Status LED on GPIO 8 (active LOW)
  uint32_t blinkPeriod = armed ? 120 : (deviceConnected ? 1000 : 400);
  if (nowMs - lastLedMs >= blinkPeriod) {
    lastLedMs = nowMs;
    if (deviceConnected && !armed) {
      digitalWrite(PIN_LED, LOW);  // solid ON when BLE connected & disarmed
    } else {
      ledState = !ledState;
      digitalWrite(PIN_LED, ledState ? LOW : HIGH);
    }
  }

  // 1S 1200mAh LiPo battery ADC @ 2Hz
  if (nowMs - lastBattMs >= 500) {
    lastBattMs = nowMs;
    uint32_t mv = analogReadMilliVolts(PIN_BATT);
    float v = (mv / 1000.0f) * BATT_DIVIDER_RATIO;
    battVolts = (battVolts < 0.3f) ? v : (0.8f * battVolts + 0.2f * v);

    if (deviceConnected) {
      char msg[16];
      snprintf(msg, sizeof(msg), "B:%.2f", battVolts);
      bleSendLine(msg);
    }
    if (battVolts > BATT_MIN_DETECT_V && battVolts < BATT_WARN_V && (nowMs - lastLowBattMsgMs > 15000)) {
      lastLowBattMsgMs = nowMs;
      sendError(battVolts < BATT_CRIT_V ? "CRITICAL 1S LiPo < 3.35V — LAND!" : "Low 1S LiPo < 3.55V");
    }
  }

  // Attitude telemetry @ 12.5Hz
  if (deviceConnected && (nowMs - lastAttTxMs >= 80)) {
    lastAttTxMs = nowMs;
    char msg[24];
    snprintf(msg, sizeof(msg), "A:%.1f,%.1f", estRoll, estPitch);
    bleSendLine(msg);
  }

  // Status telemetry @ 4Hz
  if (deviceConnected && (nowMs - lastStatTxMs >= 250)) {
    lastStatTxMs = nowMs;
    sendStatus();
  }
}

// ===================== SETUP & LOOP =================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Drone Studio ESP32-C3 SuperMini (1S 1200mAh • NO BMP280) ===");

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);  // LED OFF (active LOW)

  setupMotors();
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATT, ADC_11db);

  loadPid();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  mpuReady = initMPU6050();
  if (mpuReady) calibrateSensors();

  setupBLE();
  lastPidUs = micros();
  lastCmdMs = millis();
  Serial.printf("[PID] RP=%.2f RI=%.2f RD=%.3f | YP=%.2f YI=%.2f YD=%.3f | KA=%.2f\n",
                pid.rp, pid.ri, pid.rd, pid.yp, pid.yi, pid.yd, pid.ka);
}

void loop() {
  if (!deviceConnected && oldDeviceConnected) {
    delay(200);
    pServer->startAdvertising();
    Serial.println("[BLE] Restarting advertising");
    oldDeviceConnected = false;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = true;
    sendStatus();
  }

  processBleRx();

  uint32_t nowUs = micros();
  if (nowUs - lastPidUs >= PID_DT_US) {
    float dt = (nowUs - lastPidUs) / 1000000.0f;
    lastPidUs = nowUs;
    dt = constrain(dt, 0.001f, 0.02f);
    runFlightLoop(dt);
  }

  updateSlowTasks(millis());
}
