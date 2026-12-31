# Drone Studio (`Drone_Studio`)

Luxury ESP32 Quadcopter Flight Deck & PWA (`index.html`), hosted on GitHub Pages:
https://amit1990verma36-lab.github.io/Drone_Studio/

## What Was Fixed & Added
- **Removed stray C++ wrapper** (`const char PAGE_HTML[] PROGMEM = R"rawliteral(...`) that broke HTML `<!DOCTYPE>` and rendered raw code in Chrome.
- **Flight Safety Upgrades:**
  - Bounded BLE queue — `KILL` and `DISARM` flush pending `C:` control packets and transmit immediately.
  - Throttle-zero lock before `ARM` (`> 8%` blocked unless zeroed first).
  - Motor test (`T:1..4:10`) locked while `ARMED`, with visible `PROPS HATAO!` warning.
  - `visibilitychange` failsafe sends `LAND` **only** when connected **and** armed; `blur` centers Roll/Pitch stick safely.
  - Fixed Android touch joystick freeze (`pointerId` tracking instead of `e.buttons`) + added `lostpointercapture`.
  - WebSocket newline normalization, duplicate socket/timer leak fix, and proper **Disconnect** buttons.
- **New Features:**
  - **Artificial Horizon (Attitude Indicator SVG)** + **Live Motor Mixer Visualizer (M1–M4 CW/CCW)** + **Sim Mode** for offline stick practice.
  - **FPV & HUD Tab:** Editable ESP32-CAM MJPEG URL, live HUD overlay toggle (attitude, battery, armed badge), snapshot & timestamped flight event log.
  - **PID & Cal Tab:** Validated Roll/Pitch/Yaw PID + Angle P, built-in presets (`Beginner`, `Balanced`, `Sport`), local preset save/load, FC `SAVE`, and Gyro `CAL`.
  - **Wiring & 3D Tab:** Interactive 3D quadcopter wiring diagram (orbit, zoom, explode, clickable components) matching `Drone_wiring` (`ESP32 FC`, `ESP32-CAM`, `MPU-6050`, `BMP280`, `3S LiPo`, `5V BEC`, `33kΩ+10kΩ` Divider, `M1–M4`).
  - **Full PWA:** `manifest.json`, `sw.js`, `icon-192.png`, `icon-512.png`, and Chrome `Install App` button.

## ESP32 Flight Controller Pinout (`Drone_wiring`)
| Component | ESP32 Pin |
| --- | --- |
| M1 FR (CW) | `GPIO 25` |
| M2 FL (CCW) | `GPIO 26` |
| M3 RR (CCW) | `GPIO 27` |
| M4 RL (CW) | `GPIO 13` |
| MPU-6050 (`0x68`) + BMP280 (`0x76/77`) | `GPIO 21 (SDA)`, `GPIO 22 (SCL)`, `3V3`, `GND` |
| 3S LiPo Voltage Divider (`33kΩ + 10kΩ`) | `GPIO 34` (ADC) |
| ESP32 + ESP32-CAM Power | `5V 2A–3A BEC` (`VIN` / `5V`) |

## Protocol Reference
- **Outgoing:** `C:thr,roll,pitch,yaw`, `ARM`, `DISARM`, `KILL`, `LAND`, `AH:0|1`, `PR:p,i,d`, `PY:p,i,d`, `PA:ka`, `SAVE`, `CAL`, `T:1..4:10`
- **Incoming:** `A:roll,pitch`, `H:alt`, `B:volts`, `S:armed,altHold,linkFail`, `E:message`

> If embedding `index.html` inside Arduino firmware again, wrap the clean file contents inside `const char PAGE_HTML[] PROGMEM = R"rawliteral( ... )rawliteral";` in your `.ino`/`.h` header — never commit the C++ wrapper directly into `index.html`.
