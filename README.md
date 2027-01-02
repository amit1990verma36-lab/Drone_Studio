# Drone Studio (`Drone_Studio`)

Luxury ESP32 Quadcopter Flight Deck & PWA (`index.html`), hosted on GitHub Pages:
https://amit1990verma36-lab.github.io/Drone_Studio/

## Final Architecture (BLE Flight Controller + Standalone ESP32-CAM Wi-Fi AP)
```text
Phone (Drone_Studio) ──[BLE: ESPDrone-FC]──────────────> ESP32 Flight Controller (no Wi-Fi)
Phone (Drone_Studio) ──[Wi-Fi: ESP32-CAM-FPV / 12345678]─> ESP32-CAM (http://192.168.4.1:81/stream)
```

- **Flight Controller Firmware:** [`firmware/Drone_BLE_Only.ino`](firmware/Drone_BLE_Only.ino)
  - BLE-only Nordic UART (`ESPDrone-FC`, `6e400001-b5a3-f393-e0a9-e50e24dcca9e`).
  - Runs 250 Hz cascaded Angle → Rate PID loop, MPU-6050, BMP280, 3S LiPo divider (`GPIO 34`), NVS PID save, motor test, and auto-LAND failsafe.
  - No extra Arduino libraries needed!
- **Camera Module Firmware:** [`firmware/ESP32_CAM_FPV.ino`](firmware/ESP32_CAM_FPV.ino)
  - For **AI-Thinker ESP32-CAM (OV2640)** — uses only built-in ESP32 libraries (`WiFi`, `esp_camera`, `esp_http_server`).
  - Broadcasts its own local Wi-Fi AP **`ESP32-CAM-FPV`** (password `12345678`, static IP **`192.168.4.1`**) — no SIM, no internet, no Tailscale, no Agora.
  - Serves `/stream` (`:81`), `/capture`, `/control`, and `/status` with CORS headers.

## ESP32 Flight Controller Pinout (`Drone_wiring`)
| Component | ESP32 Pin |
| --- | --- |
| M1 FR (CW) | `GPIO 25` |
| M2 FL (CCW) | `GPIO 26` |
| M3 RR (CCW) | `GPIO 27` |
| M4 RL (CW) | `GPIO 13` |
| MPU-6050 (`0x68`) + BMP280 (`0x76/77`) | `GPIO 21 (SDA)`, `GPIO 22 (SCL)`, `3V3`, `GND` |
| 3S LiPo Voltage Divider (`33kΩ + 10kΩ`) | `GPIO 34` (ADC1) |
| ESP32 + ESP32-CAM Power | `5V 2A–3A BEC` (`VIN` / `5V`) |

## Protocol Reference
- **Outgoing:** `C:thr,roll,pitch,yaw`, `ARM`, `DISARM`, `KILL`, `LAND`, `AH:0|1`, `PR:p,i,d`, `PY:p,i,d`, `PA:ka`, `SAVE`, `CAL`, `T:1..4:10`
- **Incoming:** `A:roll,pitch`, `H:alt`, `B:volts`, `S:armed,altHold,linkFail`, `E:message`
