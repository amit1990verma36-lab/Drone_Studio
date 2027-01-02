/*
 * ESP32_CAM_FPV.ino
 * =================
 * AI-Thinker ESP32-CAM (OV2640) — FINAL STANDALONE Wi-Fi AP FPV FIRMWARE
 * (NO SIM, NO Internet, NO Tailscale, NO Agora!)
 *
 * Architecture (FINAL):
 *   - Flight Controller (ESP32): BLE ONLY (Drone_BLE_Only.ino)
 *   - ESP32-CAM FPV Module:      Standalone Wi-Fi AP "ESP32-CAM-FPV" (pass: 12345678)
 *   - Phone connects to FC via BLE + connects to ESP32-CAM-FPV via Wi-Fi!
 *   - Live FPV Video: http://192.168.4.1:81/stream
 *   - Capture/Control/Status: http://192.168.4.1/capture , /control , /status
 *
 * Arduino IDE Setup:
 *   - Board:   "AI Thinker ESP32-CAM" (Core 2.x ya 3.x dono supported!)
 *   - Partition Scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
 *   - Libraries: SIRF built-in (WiFi, esp_camera, esp_http_server)
 *   - Power:   5V / 2A-3A stable BEC (3.3V mat dein!)
 */

#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"

// ===================== Wi-Fi AP CONFIG ==============================
// false = Standalone camera AP "ESP32-CAM-FPV" at 192.168.4.1 (FINAL SETUP with BLE FC)
// true  = Join external Wi-Fi AP instead
#define CONNECT_TO_DRONE_AP  false

#define DRONE_AP_SSID  "ESPDrone-FC"
#define DRONE_AP_PASS  "12345678"

#define CAM_AP_SSID    "ESP32-CAM-FPV"
#define CAM_AP_PASS    "12345678"
#define CAM_AP_CHANNEL 6

static const IPAddress CAM_AP_IP(192, 168, 4, 1);
static const IPAddress CAM_STATIC_IP(192, 168, 4, 100);
static const IPAddress CAM_GATEWAY(192, 168, 4, 1);
static const IPAddress CAM_SUBNET(255, 255, 255, 0);

// ===================== AI-THINKER ESP32-CAM PINS ====================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define FLASH_LED_PIN      4
#define FLASH_PWM_CH       4
#define FLASH_PWM_FREQ     5000
#define FLASH_PWM_RES      8

static int flashDuty = 0;
static httpd_handle_t ctrlHttpd = nullptr;
static httpd_handle_t streamHttpd = nullptr;
static uint32_t lastWifiChkMs = 0;

// ===================== MJPEG STREAM CONSTANTS =======================
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY     = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART         = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

void setFlashLed(int duty) {
  flashDuty = constrain(duty, 0, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(FLASH_LED_PIN, flashDuty);
#else
  ledcWrite(FLASH_PWM_CH, flashDuty);
#endif
}

static void addCors(httpd_req_t *req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

// ===================== HTTP HANDLERS ================================
static esp_err_t index_handler(httpd_req_t *req) {
  addCors(req);
  const char *html =
    "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>ESP32-CAM FPV</title><style>body{background:#090b0f;color:#e8edf5;font-family:system-ui;text-align:center;padding:16px}"
    "img{max-width:100%;border-radius:12px;border:1px solid #2a3140}</style></head>"
    "<body><h2 style='color:#edd090'>ESP32-CAM Live FPV</h2>"
    "<img id='v' alt='FPV Stream'>"
    "<script>document.getElementById('v').src='http://'+location.hostname+':81/stream';</script>"
    "<p><a style='color:#edd090' href='/capture'>/capture</a> &bull; <a style='color:#edd090' href='/status'>/status</a></p></body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, strlen(html));
}

static esp_err_t capture_handler(httpd_req_t *req) {
  addCors(req);
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=drone.jpg");
  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t status_handler(httpd_req_t *req) {
  addCors(req);
  sensor_t *s = esp_camera_sensor_get();
  char buf[256];
  snprintf(buf, sizeof(buf),
    "{\"framesize\":%u,\"quality\":%u,\"brightness\":%d,\"contrast\":%d,\"special_effect\":%u,\"hmirror\":%u,\"vflip\":%u,\"flash\":%d}",
    s->status.framesize, s->status.quality, s->status.brightness, s->status.contrast,
    s->status.special_effect, s->status.hmirror, s->status.vflip, flashDuty);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, strlen(buf));
}

static esp_err_t control_handler(httpd_req_t *req) {
  addCors(req);
  char q[128] = {0};
  char var[32] = {0};
  char valStr[32] = {0};

  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
      httpd_query_key_value(q, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(q, "val", valStr, sizeof(valStr)) != ESP_OK) {
    httpd_resp_send_404(req);
    return ESP_FAIL;
  }

  int val = atoi(valStr);
  sensor_t *s = esp_camera_sensor_get();
  int res = 0;

  if (!strcmp(var, "framesize"))      res = s->set_framesize(s, (framesize_t)val);
  else if (!strcmp(var, "quality"))   res = s->set_quality(s, constrain(val, 10, 63));
  else if (!strcmp(var, "brightness"))res = s->set_brightness(s, constrain(val, -2, 2));
  else if (!strcmp(var, "contrast"))  res = s->set_contrast(s, constrain(val, -2, 2));
  else if (!strcmp(var, "special_effect")) res = s->set_special_effect(s, constrain(val, 0, 6));
  else if (!strcmp(var, "hmirror"))   res = s->set_hmirror(s, val ? 1 : 0);
  else if (!strcmp(var, "vflip"))     res = s->set_vflip(s, val ? 1 : 0);
  else if (!strcmp(var, "flash"))     { setFlashLed(val); res = 0; }
  else {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown var");
    return ESP_FAIL;
  }

  if (res != 0) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_sendstr(req, "OK");
}

static esp_err_t stream_handler(httpd_req_t *req) {
  addCors(req);
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  char partBuf[64];
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      res = ESP_FAIL;
      break;
    }
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) {
      int hlen = snprintf(partBuf, sizeof(partBuf), STREAM_PART, fb->len);
      res = httpd_resp_send_chunk(req, partBuf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    }
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
    yield();
  }
  return res;
}

static void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;

  httpd_uri_t idxUri  = { "/",        HTTP_GET, index_handler,   nullptr };
  httpd_uri_t capUri  = { "/capture", HTTP_GET, capture_handler, nullptr };
  httpd_uri_t statUri = { "/status",  HTTP_GET, status_handler,  nullptr };
  httpd_uri_t ctrlUri = { "/control", HTTP_GET, control_handler, nullptr };

  if (httpd_start(&ctrlHttpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(ctrlHttpd, &idxUri);
    httpd_register_uri_handler(ctrlHttpd, &capUri);
    httpd_register_uri_handler(ctrlHttpd, &statUri);
    httpd_register_uri_handler(ctrlHttpd, &ctrlUri);
  }

  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81;
  scfg.ctrl_port = 32769;
  httpd_uri_t streamUri = { "/stream", HTTP_GET, stream_handler, nullptr };

  if (httpd_start(&streamHttpd, &scfg) == ESP_OK) {
    httpd_register_uri_handler(streamHttpd, &streamUri);
  }
}

bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0       = Y2_GPIO_NUM;
  c.pin_d1       = Y3_GPIO_NUM;
  c.pin_d2       = Y4_GPIO_NUM;
  c.pin_d3       = Y5_GPIO_NUM;
  c.pin_d4       = Y6_GPIO_NUM;
  c.pin_d5       = Y7_GPIO_NUM;
  c.pin_d6       = Y8_GPIO_NUM;
  c.pin_d7       = Y9_GPIO_NUM;
  c.pin_xclk     = XCLK_GPIO_NUM;
  c.pin_pclk     = PCLK_GPIO_NUM;
  c.pin_vsync    = VSYNC_GPIO_NUM;
  c.pin_href     = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn     = PWDN_GPIO_NUM;
  c.pin_reset    = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    c.frame_size   = FRAMESIZE_VGA;    // 640x480 balanced low-latency
    c.jpeg_quality = 14;
    c.fb_count     = 2;
    c.grab_mode    = CAMERA_GRAB_LATEST;
  } else {
    c.frame_size   = FRAMESIZE_QVGA;   // 320x240 fallback
    c.jpeg_quality = 16;
    c.fb_count     = 1;
  }

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("[CAM] Init failed: 0x%x\n", err);
    return false;
  }
  return true;
}

void setupWiFi() {
  WiFi.setSleep(false);  // Low latency FPV!
#if CONNECT_TO_DRONE_AP
  WiFi.mode(WIFI_STA);
  WiFi.config(CAM_STATIC_IP, CAM_GATEWAY, CAM_SUBNET);
  WiFi.begin(DRONE_AP_SSID, DRONE_AP_PASS);
  Serial.printf("[WiFi] Connecting to Drone AP '%s'...", DRONE_AP_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WiFi] Connected! Stream: http://%s:81/stream\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("[WiFi] Drone AP not ready yet — retrying in background...");
  }
#else
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(CAM_AP_IP, CAM_AP_IP, CAM_SUBNET);
  WiFi.softAP(CAM_AP_SSID, CAM_AP_PASS, CAM_AP_CHANNEL, 0, 2);
  Serial.printf("[WiFi] Standalone AP: %s | Stream: http://192.168.4.1:81/stream\n", CAM_AP_SSID);
#endif
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32-CAM Direct Local Wi-Fi FPV ===");

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(FLASH_LED_PIN, FLASH_PWM_FREQ, FLASH_PWM_RES);
#else
  ledcSetup(FLASH_PWM_CH, FLASH_PWM_FREQ, FLASH_PWM_RES);
  ledcAttachPin(FLASH_LED_PIN, FLASH_PWM_CH);
#endif
  setFlashLed(0);

  if (!initCamera()) {
    delay(3000);
    ESP.restart();
  }

  setupWiFi();
  startServers();
  Serial.println("[HTTP] Control :80 & MJPEG Stream :81/stream READY");
}

void loop() {
#if CONNECT_TO_DRONE_AP
  uint32_t now = millis();
  if (now - lastWifiChkMs >= 4000) {
    lastWifiChkMs = now;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WiFi] Reconnecting to Drone AP...");
      WiFi.reconnect();
    }
  }
#endif
  delay(50);
}
