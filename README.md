# Drone Studio (`Drone_Studio`)

Luxury **ESP32-C3 SuperMini** Quadcopter Flight Deck & PWA (`index.html`), hosted on GitHub Pages:
https://amit1990verma36-lab.github.io/Drone_Studio/

## Final Architecture (ESP32-C3 SuperMini • 1S 1200mAh LiPo • NO BMP280 • Standalone ESP32-CAM Wi-Fi AP)
```text
Phone (Drone_Studio) ──[BLE: ESPDrone-FC]──────────────────> ESP32-C3 SuperMini FC (1S 1200mAh, MPU-6050 only)
Phone (Drone_Studio) ──[Wi-Fi: ESP32-CAM-FPV / 12345678]──> ESP32-CAM (http://192.168.4.1:81/stream)
```

- **Flight Controller Firmware:** [`firmware/Drone_BLE_Only.ino`](firmware/Drone_BLE_Only.ino)
  - Board: `ESP32C3 Dev Module`, **USB CDC On Boot: Enabled**, NO extra libraries needed.
  - 250 Hz Angle → Rate PID loop, BLE Nordic UART (`ESPDrone-FC`), onboard blue LED indicator (`GPIO 8`), auto-LAND failsafe.
  - **BMP280 removed** — MPU-6050 (`0x68`) only.
  - **1S 1200mAh LiPo (`3.7V nom / 4.2V full`)** — warns `< 3.55V`, critical land `< 3.35V`.
  - **Motors:** 4× brushed coreless motors (720/8520) via **logic-level N-MOSFET + `1N5819` flyback diode + `10kΩ` gate pull-down** (`16 kHz / 10-bit` PWM).
- **Camera Module Firmware:** [`firmware/ESP32_CAM_FPV.ino`](firmware/ESP32_CAM_FPV.ino)
  - AI-Thinker ESP32-CAM (`OV2640`) broadcasting **`ESP32-CAM-FPV`** / `12345678` at static IP **`192.168.4.1`** (`http://192.168.4.1:81/stream`).
- **Wiring Diagram:** [`wiring/Drone_Wiring_Diagram.png`](wiring/Drone_Wiring_Diagram.png)

## ESP32-C3 SuperMini Pinout
| Component | C3 SuperMini / Rail Pin | Notes |
| --- | --- | --- |
| M1 FR (CW) N-MOSFET | `GPIO 0` | + `10kΩ` to GND + `1N5819` diode |
| M2 FL (CCW) N-MOSFET | `GPIO 1` | + `10kΩ` to GND + `1N5819` diode |
| M3 RR (CCW) N-MOSFET | `GPIO 3` | + `10kΩ` to GND + `1N5819` diode |
| M4 RL (CW) N-MOSFET | `GPIO 10` | + `10kΩ` to GND + `1N5819` diode |
| MPU-6050 (`0x68`) | `SDA G6`, `SCL G7`, `3.3V`, `GND` | Off strapping pins! |
| 1S LiPo Divider (`100kΩ + 100kΩ`) | `GPIO 4` (ADC1_CH4) | `4.2V` → `2.10V` max (BLE safe) |
| 5V 2A Boost Converter | `C3 5V + CAM 5V` | Steps 1S up to clean 5V! (Never plug USB-C + 5V together!) |
| Status LED (onboard) | `GPIO 8` | Active LOW |
| Common Ground | All boards + 1S LiPo `−` | Star ground |
