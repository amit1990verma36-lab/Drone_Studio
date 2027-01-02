/*
 * Drone_BLE_Only.ino
 * ==================
 * ESP32 Quadcopter Flight Controller — SIRF BLE VERSION (NO WiFi!)
 *
 * 100% compatible with Drone_Studio BLE mode (Nordic UART Service)
 * PROPS HATA KAR HI BENCH TEST & CALIBRATION KAREIN!
 *
 * Arduino IDE Setup:
 *   - Board:   "ESP32 Dev Module" (Core 2.x ya 3.x dono supported!)
 *   - Library: KOI EXTRA LIBRARY INSTALL NAHI KARNI!
 *              (Built-in Wire, Preferences, BLEDevice, BLEServer, BLEUtils, BLE2902)
 *
 * Hardware Pinout (Drone_Pin_Table.png ke hisaab se):
 *   M1 FR (CW)  = GPIO 25
 *   M2 FL (CCW) = GPIO 26
 *   M3 RR (CCW) = GPIO 27
 *   M4 RL (CW)  = GPIO 13
 *   MPU-6050    = SDA 21, SCL 22 (addr 0x68, 3.3V)
 *   BMP280      = SDA 21, SCL 22 (addr 0x76/0x77, 3.3V)
 *   3S LiPo ADC = GPIO 34 (33kΩ top + 10kΩ GND divider -> ratio 4.30)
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

// ===================== PIN DEFINITIONS ==============================
static const uint8_t PIN_M1      = 25;  // Front-Right (CW)
static const uint8_t PIN_M2      = 26;  // Front-Left  (CCW)
static const uint8_t PIN_M3      = 27;  // Rear-Right  (CCW)
static const uint8_t PIN_M4      = 13;  // Rear-Left   (CW)

static const uint8_t PIN_SDA     = 21;
static const uint8_t PIN_SCL     = 22;
static const uint8_t PIN_BATT    = 34;  // ADC1_CH6 (safe with BLE)

// Voltage divider: (33k + 10k) / 10k = 4.30
static const float BATT_DIVIDER_RATIO = 4.30f;
static const float BATT_WARN_V        = 10.8f;
static const float BATT_CRIT_V        = 10.2f;

// ESC PWM config: 50Hz standard servo PWM, 14-bit (1000..2000 us)
static const uint32_t ESC_FREQ   = 50;
static const uint8_t  ESC_RES    = 14;  // 0..16383
static const uint16_t ESC_MIN_US = 1000;
static const uint16_t ESC_MAX_US = 2000;
static const uint16_t ESC_IDLE_US = 1080;

static const uint8_t MOTOR_PINS[4] = {PIN_M1, PIN_M2, PIN_M3, PIN_M4};
static const uint8_t MOTOR_CHS[4]  = {0, 1, 2, 3};

// ===================== I2C SENSOR ADDRESSES =========================
static uint8_t mpuAddr = 0x68;
static bool mpuReady = false;
static uint8_t bmpAddr = 0x76;
static bool bmpReady = false;

// BMP280 calibration coefficients
static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;

// ===================== FLIGHT CONFIG & PID ==========================
static const float MAX_ANGLE_DEG = 30.0f;   // max roll/pitch tilt
static const float MAX_YAW_DPS   = 150.0f;  // max yaw rate (deg/s)
static const float MAX_RATE_DPS  = 220.0f;  // angle loop output clamp
static const uint32_t PID_DT_US  = 4000;    // 250 Hz loop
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

// Thread-safe BLE RX ring buffer (Core 0 callback -> Core 1 loop)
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
bool altHold = false;
bool landingMode = false;
bool linkFail = false;
float landThr = 0.0f;
float targetAlt = 0.0f;
float altZeroM = 0.0f;
float curAltM = 0.0f;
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
float iAlt = 0;

// Motor test state (sirf DISARMED mein!)
int testMotorIdx = -1;       // 0..3 ya -1
uint16_t testMotorUs = ESC_MIN_US;
uint32_t testEndMs = 0;

// Timers
uint32_t lastPidUs = 0;
uint32_t lastBmpMs = 0;
uint32_t lastBattMs = 0;
uint32_t lastAttTxMs = 0;
uint32_t lastAltTxMs = 0;
uint32_t lastStatTxMs = 0;
uint32_t lastLowBattMsgMs = 0;

// ===================== ESC PWM HELPERS ==============================
void writeMotorUs(uint8_t idx, uint16_t us) {
  if (idx >= 4) return;
  us = constrain(us, ESC_MIN_US, ESC_MAX_US);
  uint32_t duty = (uint32_t)(((float)us / 20000.0f) * ((1UL << ESC_RES) - 1));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PINS[idx], duty);
#else
  ledcWrite(MOTOR_CHS[idx], duty);
#endif
}

void writeAllMotors(uint16_t us) {
  for (uint8_t i = 0; i < 4; i++) writeMotorUs(i, us);
}

void setupMotors() {
  for (uint8_t i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PINS[i], ESC_FREQ, ESC_RES);
#else
    ledcSetup(MOTOR_CHS[i], ESC_FREQ, ESC_RES);
    ledcAttachPin(MOTOR_PINS[i], MOTOR_CHS[i]);
#endif
  }
  writeAllMotors(ESC_MIN_US);
}

void resetPidIntegrators() {
  iRoll = iPitch = iYaw = iAlt = 0.0f;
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
  snprintf(msg, sizeof(msg), "S:%d,%d,%d", armed ? 1 : 0, altHold ? 1 : 0, linkFail ? 1 : 0);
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
  altHold = false;
  cmdThr = 0;
  resetPidIntegrators();
  writeAllMotors(ESC_MIN_US);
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
      i2cWriteByte(mpuAddr, 0x1A, 0x03);  // DLPF ~44Hz (vibration filter)
      i2cWriteByte(mpuAddr, 0x1B, 0x08);  // Gyro ±500 dps (65.5 LSB/dps)
      i2cWriteByte(mpuAddr, 0x1C, 0x10);  // Accel ±8g (4096 LSB/g)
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

// ===================== BMP280 DRIVER ================================
uint16_t readLE16(const uint8_t *b) { return (uint16_t)b[0] | ((uint16_t)b[1] << 8); }

bool initBMP280() {
  uint8_t candidates[2] = {0x76, 0x77};
  for (uint8_t c = 0; c < 2; c++) {
    uint8_t id = 0;
    if (i2cReadBytes(candidates[c], 0xD0, &id, 1) && (id == 0x58 || id == 0x60)) {
      bmpAddr = candidates[c];
      uint8_t cal[24];
      if (!i2cReadBytes(bmpAddr, 0x88, cal, 24)) continue;

      dig_T1 = readLE16(cal + 0);
      dig_T2 = (int16_t)readLE16(cal + 2);
      dig_T3 = (int16_t)readLE16(cal + 4);
      dig_P1 = readLE16(cal + 6);
      dig_P2 = (int16_t)readLE16(cal + 8);
      dig_P3 = (int16_t)readLE16(cal + 10);
      dig_P4 = (int16_t)readLE16(cal + 12);
      dig_P5 = (int16_t)readLE16(cal + 14);
      dig_P6 = (int16_t)readLE16(cal + 16);
      dig_P7 = (int16_t)readLE16(cal + 18);
      dig_P8 = (int16_t)readLE16(cal + 20);
      dig_P9 = (int16_t)readLE16(cal + 22);

      i2cWriteByte(bmpAddr, 0xF5, 0x14);  // standby 0.5ms, IIR filter 16
      i2cWriteByte(bmpAddr, 0xF4, 0x57);  // temp 2x, press 16x, normal mode
      delay(40);
      Serial.printf("[I2C] BMP280 ready at 0x%02X (ID=0x%02X)\n", bmpAddr, id);
      return true;
    }
  }
  Serial.println("[I2C] WARNING: BMP280 not found — ALT HOLD disabled");
  return false;
}

bool readBMPAltitude(float &altOut) {
  if (!bmpReady) return false;
  uint8_t b[6];
  if (!i2cReadBytes(bmpAddr, 0xF7, b, 6)) return false;

  int32_t adc_P = ((int32_t)b[0] << 12) | ((int32_t)b[1] << 4) | (b[2] >> 4);
  int32_t adc_T = ((int32_t)b[3] << 12) | ((int32_t)b[4] << 4) | (b[5] >> 4);
  if (adc_P == 0x80000 || adc_T == 0x80000) return false;

  float t1 = (adc_T / 16384.0f - dig_T1 / 1024.0f) * dig_T2;
  float t2 = ((adc_T / 131072.0f - dig_T1 / 8192.0f) *
              (adc_T / 131072.0f - dig_T1 / 8192.0f)) * dig_T3;
  float t_fine = t1 + t2;

  double p1 = (double)t_fine / 2.0 - 64000.0;
  double p2 = p1 * p1 * (double)dig_P6 / 32768.0;
  p2 = p2 + p1 * (double)dig_P5 * 2.0;
  p2 = p2 / 4.0 + (double)dig_P4 * 65536.0;
  p1 = ((double)dig_P3 * p1 * p1 / 524288.0 + (double)dig_P2 * p1) / 524288.0;
  p1 = (1.0 + p1 / 32768.0) * (double)dig_P1;
  if (p1 == 0.0) return false;

  double p = 1048576.0 - (double)adc_P;
  p = (p - p2 / 4096.0) * 6250.0 / p1;
  p1 = (double)dig_P9 * p * p / 2147483648.0;
  p2 = p * (double)dig_P8 / 32768.0;
  p = p + (p1 + p2 + (double)dig_P7) / 16.0;

  float hPa = (float)(p / 100.0);
  if (hPa < 300.0f || hPa > 1200.0f) return false;
  altOut = 44330.0f * (1.0f - powf(hPa / 1013.25f, 0.19029495f));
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

  if (bmpReady) {
    float aSum = 0;
    int aCnt = 0;
    for (int i = 0; i < 10; i++) {
      float a;
      if (readBMPAltitude(a)) { aSum += a; aCnt++; }
      delay(15);
    }
    if (aCnt > 0) altZeroM = aSum / aCnt;
    curAltM = 0.0f;
  }

  Serial.printf("[CAL] Done! gOff=(%.2f,%.2f,%.2f) rOff=%.2f pOff=%.2f alt0=%.1fm\n",
                gxOff, gyOff, gzOff, rollOff, pitchOff, altZeroM);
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
        Serial.println("[BLE] Link lost while airborne — auto LAND failsafe!");
      } else {
        armed = false;
        altHold = false;
        landingMode = false;
        cmdThr = 0;
        writeAllMotors(ESC_MIN_US);
        Serial.println("[BLE] Link lost on ground — DISARMED safely");
      }
    } else {
      testMotorIdx = -1;
      writeAllMotors(ESC_MIN_US);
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

  // 1) Control stick packet: C:thr,roll,pitch,yaw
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

  // 2) Emergency KILL (sabse pehle priority)
  if (strcmp(cmd, "KILL") == 0) {
    testMotorIdx = -1;
    disarmNow("KILL executed — motors cut!");
    return;
  }

  // 3) DISARM
  if (strcmp(cmd, "DISARM") == 0) {
    disarmNow(nullptr);
    return;
  }

  // 4) ARM (strict safety checks)
  if (strcmp(cmd, "ARM") == 0) {
    if (armed) return;
    if (!mpuReady) { sendError("ARM blocked: MPU-6050 missing"); return; }
    if (cmdThr > 80) { sendError("ARM blocked: Throttle > 8%"); return; }
    if (fabsf(estRoll) > 25.0f || fabsf(estPitch) > 25.0f) {
      sendError("ARM blocked: Drone flat rakho!");
      return;
    }
    if (battVolts > 5.0f && battVolts < BATT_CRIT_V) {
      sendError("ARM blocked: Critical low battery!");
      return;
    }
    testMotorIdx = -1;
    resetPidIntegrators();
    landingMode = false;
    linkFail = false;
    lastCmdMs = millis();
    armed = true;
    sendStatus();
    if (battVolts < 5.0f) sendError("USB mode (no LiPo detected)");
    return;
  }

  // 5) LAND
  if (strcmp(cmd, "LAND") == 0) {
    if (armed) {
      if (cmdThr >= 120) {
        landingMode = true;
        altHold = false;
        landThr = (float)cmdThr;
        sendStatus();
      } else {
        disarmNow("Already near ground — DISARMED");
      }
    }
    return;
  }

  // 6) Altitude Hold: AH:0 / AH:1
  if (cmd[0] == 'A' && cmd[1] == 'H' && cmd[2] == ':') {
    bool want = (cmd[3] == '1');
    if (want && !bmpReady) {
      altHold = false;
      sendError("BMP280 not found — ALT HOLD unavailable");
    } else {
      altHold = want;
      if (altHold) {
        targetAlt = curAltM;
        iAlt = 0.0f;
      }
    }
    sendStatus();
    return;
  }

  // 7) PID tuning: PR:p,i,d  |  PY:p,i,d  |  PA:ka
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
      float ka = (float)atof(cmd + 3);
      pid.ka = constrain(ka, 0.0f, 12.0f);
      return;
    }
  }

  // 8) Save PID to NVS
  if (strcmp(cmd, "SAVE") == 0) {
    savePid();
    sendError("PID saved to FC flash");
    return;
  }

  // 9) Gyro Calibration (sirf DISARMED mein)
  if (strcmp(cmd, "CAL") == 0) {
    if (armed) { sendError("CAL blocked: pehle DISARM karein"); return; }
    calibrateSensors();
    sendError("CAL complete!");
    return;
  }

  // 10) Motor Test: T:<1..4>:<pct> (sirf DISARMED mein, max 25%)
  if (cmd[0] == 'T' && cmd[1] == ':') {
    if (armed) { sendError("Motor test blocked: ARMED!"); return; }
    int m = 0, pct = 0;
    if (sscanf(cmd + 2, "%d:%d", &m, &pct) == 2 && m >= 1 && m <= 4) {
      pct = constrain(pct, 0, 25);
      testMotorIdx = m - 1;
      testMotorUs = (uint16_t)(ESC_MIN_US + pct * 10);
      testEndMs = millis() + 800;  // 800ms safe pulse
      writeAllMotors(ESC_MIN_US);
      writeMotorUs(testMotorIdx, testMotorUs);
      Serial.printf("[TEST] M%d at %d%% (%u us)\n", m, pct, testMotorUs);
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

    // Complementary filter (98% gyro + 2% accel)
    estRoll  = 0.98f * (estRoll + gx * dt)  + 0.02f * accRoll;
    estPitch = 0.98f * (estPitch + gy * dt) + 0.02f * accPitch;
  }

  // Motor test active (sirf jab DISARMED)
  if (!armed) {
    if (testMotorIdx >= 0 && millis() >= testEndMs) {
      writeAllMotors(ESC_MIN_US);
      testMotorIdx = -1;
    }
    return;
  }

  // Failsafe link watchdog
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

  // Base throttle calculation
  float baseThr = (float)cmdThr;
  float tgtRollAng  = (cmdRoll  / 500.0f) * MAX_ANGLE_DEG;
  float tgtPitchAng = (cmdPitch / 500.0f) * MAX_ANGLE_DEG;
  float tgtYawRate  = (cmdYaw   / 500.0f) * MAX_YAW_DPS;

  if (landingMode) {
    tgtRollAng = 0.0f;
    tgtPitchAng = 0.0f;
    tgtYawRate = 0.0f;
    landThr -= 140.0f * dt;  // gentle descent
    if (landThr <= 60.0f) {
      disarmNow("Auto LAND complete");
      return;
    }
    baseThr = landThr;
  } else if (altHold && bmpReady) {
    // Simple barometer altitude hold trim around throttle
    float altErr = targetAlt - curAltM;
    iAlt = constrain(iAlt + altErr * dt * 20.0f, -120.0f, 120.0f);
    float altOut = constrain(altErr * 65.0f + iAlt, -180.0f, 180.0f);
    baseThr = constrain(baseThr + altOut, 0.0f, 920.0f);
  }

  // Safety tilt cutoff (> 65 deg crash guard)
  if (fabsf(estRoll) > 65.0f || fabsf(estPitch) > 65.0f) {
    disarmNow("Crash cutoff: tilt > 65 deg");
    return;
  }

  // Low throttle idle (no windup on ground)
  if (!landingMode && baseThr < 60.0f) {
    resetPidIntegrators();
    writeAllMotors(ESC_MIN_US);
    return;
  }

  // Cascade Angle -> Rate PID
  float tgtRollRate  = constrain(pid.ka * (tgtRollAng  - estRoll),  -MAX_RATE_DPS, MAX_RATE_DPS);
  float tgtPitchRate = constrain(pid.ka * (tgtPitchAng - estPitch), -MAX_RATE_DPS, MAX_RATE_DPS);

  float rErr = tgtRollRate  - gyroX;
  float pErr = tgtPitchRate - gyroY;
  float yErr = tgtYawRate   - gyroZ;

  // Anti-windup integral (sirf airborne throttle par)
  if (baseThr > 180.0f) {
    iRoll  = constrain(iRoll  + rErr * dt, -120.0f, 120.0f);
    iPitch = constrain(iPitch + pErr * dt, -120.0f, 120.0f);
    iYaw   = constrain(iYaw   + yErr * dt, -100.0f, 100.0f);
  }

  // Filtered derivative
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

  // Quad-X Motor Mixer (Drone_Studio ke saath exact match!)
  //   M1 FR (CW)  GPIO 25 = base - roll + pitch - yaw
  //   M2 FL (CCW) GPIO 26 = base + roll + pitch + yaw
  //   M3 RR (CCW) GPIO 27 = base - roll - pitch + yaw
  //   M4 RL (CW)  GPIO 13 = base + roll - pitch - yaw
  float thrUs = ESC_IDLE_US + (baseThr / 1000.0f) * (ESC_MAX_US - ESC_IDLE_US);
  writeMotorUs(0, (uint16_t)constrain(thrUs - uRoll + uPitch - uYaw, (float)ESC_IDLE_US, (float)ESC_MAX_US));
  writeMotorUs(1, (uint16_t)constrain(thrUs + uRoll + uPitch + uYaw, (float)ESC_IDLE_US, (float)ESC_MAX_US));
  writeMotorUs(2, (uint16_t)constrain(thrUs - uRoll - uPitch + uYaw, (float)ESC_IDLE_US, (float)ESC_MAX_US));
  writeMotorUs(3, (uint16_t)constrain(thrUs + uRoll - uPitch - uYaw, (float)ESC_IDLE_US, (float)ESC_MAX_US));
}

// ===================== PERIODIC TELEMETRY ===========================
void updateSlowTasks(uint32_t nowMs) {
  // BMP280 altitude @ 25Hz
  if (bmpReady && (nowMs - lastBmpMs >= 40)) {
    lastBmpMs = nowMs;
    float rawAlt;
    if (readBMPAltitude(rawAlt)) {
      float rel = rawAlt - altZeroM;
      curAltM = 0.85f * curAltM + 0.15f * rel;
    }
  }

  // 3S LiPo battery ADC @ 2Hz
  if (nowMs - lastBattMs >= 500) {
    lastBattMs = nowMs;
    uint32_t mv = analogReadMilliVolts(PIN_BATT);
    float v = (mv / 1000.0f) * BATT_DIVIDER_RATIO;
    battVolts = (battVolts < 0.5f) ? v : (0.8f * battVolts + 0.2f * v);

    if (deviceConnected) {
      char msg[16];
      snprintf(msg, sizeof(msg), "B:%.2f", battVolts);
      bleSendLine(msg);
    }
    if (battVolts > 5.0f && battVolts < BATT_WARN_V && (nowMs - lastLowBattMsgMs > 15000)) {
      lastLowBattMsgMs = nowMs;
      sendError(battVolts < BATT_CRIT_V ? "CRITICAL LiPo < 10.2V — LAND!" : "Low LiPo < 10.8V");
    }
  }

  // Attitude telemetry @ 12.5Hz
  if (deviceConnected && (nowMs - lastAttTxMs >= 80)) {
    lastAttTxMs = nowMs;
    char msg[24];
    snprintf(msg, sizeof(msg), "A:%.1f,%.1f", estRoll, estPitch);
    bleSendLine(msg);
  }

  // Altitude telemetry @ 5Hz
  if (deviceConnected && bmpReady && (nowMs - lastAltTxMs >= 200)) {
    lastAltTxMs = nowMs;
    char msg[16];
    snprintf(msg, sizeof(msg), "H:%.1f", curAltM);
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
  Serial.println("\n=== Drone Studio BLE-Only Flight Controller ===");

  setupMotors();
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATT, ADC_11db);

  loadPid();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  mpuReady = initMPU6050();
  bmpReady = initBMP280();
  if (mpuReady) calibrateSensors();

  setupBLE();
  lastPidUs = micros();
  lastCmdMs = millis();
  Serial.printf("[PID] RP=%.2f RI=%.2f RD=%.3f | YP=%.2f YI=%.2f YD=%.3f | KA=%.2f\n",
                pid.rp, pid.ri, pid.rd, pid.yp, pid.yi, pid.yd, pid.ka);
}

void loop() {
  // BLE reconnect advertising management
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

  // Exact 250Hz flight control loop
  uint32_t nowUs = micros();
  if (nowUs - lastPidUs >= PID_DT_US) {
    float dt = (nowUs - lastPidUs) / 1000000.0f;
    lastPidUs = nowUs;
    dt = constrain(dt, 0.001f, 0.02f);
    runFlightLoop(dt);
  }

  updateSlowTasks(millis());
}
