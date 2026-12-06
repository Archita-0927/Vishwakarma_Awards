# RESQ-Sense Rover (Vishwakarma Awards 2026-27)

**Team ID:** `VK26-AU-PAI-0056`  
**Track:** Physical AI for Resilience and Inclusion  
**Institute:** Jaypee Institute of Information Technology (JIIT), Noida  

Firmware, hardware wiring, and test documentation for **RESQ-Sense**, an AI-assisted multimodal survivor-detection and verification rover built for post-disaster search and rescue in collapsed rubble and void spaces.

Camera-only or audio-only tools often miss survivors or trigger false alarms in dust, darkness, and ambient noise. RESQ-Sense sends a compact tracked rover into hazardous spaces to combine motion, vibration, sound, distance, and camera data into a location-level survivor-confidence score while keeping responders outside the danger zone.

---

## System Architecture

RESQ-Sense splits real-time low-level control/sensing and higher-level compute/vision across two controllers:

* **ESP8266 (NodeMCU 1.0, ESP-12E):** Runs `rover_esp8266.ino` at `115200` baud over USB serial. It samples the ADXL345 accelerometer, digital vibration sensor, and analog sound sensor, streams CSV telemetry at roughly 20 lines/sec (~50 ms intervals), drives left and right track PWM outputs (`D3`–`D6`), and enforces a **500 ms firmware watchdog** that halts motors (`PWM = 0`) if commands stop.
* **Raspberry Pi 5:** Acts as the host compute unit connected to the CSI camera ribbon cable, VL53L0X Time-of-Flight (ToF) distance sensor over I2C bus 1, and the NodeMCU over USB serial for telemetry ingestion, person detection, ranging, and drive control.
* **Drive & Mechanical System:** Uses a 3D-printed PETG tracked chassis ($208 \times 150 \times 58$ mm, ~2.7 kg, ~1,160 g filament and ~270 g resin across 5 STL parts in the repository) driven by four 12 V Johnson DC gear motors (two per track side in parallel) through two **BTS7960** high-current motor drivers.

---

## Hardware

| Subsystem / Part | Specification & Notes |
|---|---|
| **Chassis & Tracks** | 3D-printed PETG tracked chassis, sprockets, and track links ($208 \times 150 \times 58$ mm, ~2.7 kg); STL files in repo |
| **Host Compute** | Raspberry Pi 5 powered by a dedicated 22.5 W USB-C supply |
| **Microcontroller** | NodeMCU ESP8266 (ESP-12E) — **3.3 V logic only** (not 5 V tolerant) |
| **Motor Drivers** | 2 × BTS7960 motor drivers (one per side); `R_EN` and `L_EN` tied static high to 3.3 V |
| **Drive Motors** | 4 × 12 V Johnson DC gear motors (2 per side wired in parallel) |
| **Motor Power** | 12 V LiPo battery routed through a **20 A inline fuse** |
| **Accelerometer** | ADXL345 module on I2C (`0x53`), connected to ESP8266 |
| **Vibration Sensor** | Digital output (`DO`), connected to ESP8266 |
| **Sound Sensor** | Analog output (`AO`), connected to ESP8266 (`DO` left unconnected) |
| **ToF Distance Sensor** | VL53L0X on I2C (`0x29`), connected to Raspberry Pi 5 I2C bus 1 |
| **Vision Sensor** | Raspberry Pi CSI camera module |
| **Thermal IR Sensor** | Planned for upcoming integration |

---

## Software Setup

### 1. ESP8266 Firmware (`rover_esp8266.ino`)
1. Install **Arduino IDE 2.x**.
2. Open **Preferences** and add the following URL to *Additional boards manager URLs*:
   ```text
   [http://arduino.esp8266.com/stable/package_esp8266com_index.json](http://arduino.esp8266.com/stable/package_esp8266com_index.json)
