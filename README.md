# Smart GSM & GPS-Based Vehicle Tracking, Accident Detection and Safety System Using IoT

**Course:** CSE402 — Internet of Things Lab (Autumn 2026)  
**Institution:** Department of Computer Science and Engineering, University of Information Technology and Sciences (UITS), Dhaka, Bangladesh  
**Team:** Rifah Nanjiba Borno, Fayruz Humayra, Israt Jahan  

---

## Overview

This repository documents an ESP32-based Internet of Things (IoT) prototype for vehicle tracking, suspected accident detection, theft monitoring, geofencing, remote motor control, and offline telemetry buffering on a two-wheel-drive (2WD) robotic car platform. Telemetry is exchanged with **ThingsBoard** over MQTT, while a **Cloudflare Worker** bridges ThingsBoard and a custom Progressive Web App (PWA) dashboard[cite: 14, 15, 18, 20].

> **Prototype Note:** This project is demonstrated on a small-scale 2WD robotic prototype (`Firmware v1.1.3`) and is not a validated automotive safety or real-vehicle immobilization system[cite: 14, 17].

---

## System Architecture

The system is organized into three main layers[cite: 15]:

1. **Perception & Control Layer:** **ESP32 DevKit V1** reads location/speed data from a **NEO-6M GPS** module (via UART and `TinyGPSPlus`) and 3-axis acceleration from an **MPU6050** sensor (via I2C), while driving DC motors through a relay-free **L298N** driver and indicating status via a buzzer (with NPN transistor) and red/green LEDs[cite: 15, 16, 17].
2. **Network & Storage Layer:** Uses **Wi-Fi** as the primary cloud channel and supports **SIM800L** GSM/GPRS for SMS alerts and cellular communication. JSON telemetry is published over MQTT (`PubSubClient`); failed publications are buffered locally in ESP32 **LittleFS** (`/pending.log`, capped around **200 KB**) and flushed (up to 3 records per successful publish) once connectivity resumes, while persistent configuration is stored in NVS via `Preferences`[cite: 15, 17].
3. **Application Layer:** **ThingsBoard** handles telemetry, shared attributes, and Remote Procedure Calls (RPC). A **Cloudflare Worker** authenticates dashboard sessions, retrieves telemetry, updates shared attributes, and forwards RPC commands to a custom HTML/CSS/JS web dashboard (5-second polling; 30-second periodic device telemetry)[cite: 15, 17].

---

## Key Features & Detection Logic

- **Accident Detection:** Computes total acceleration magnitude $g_{\text{total}} = \sqrt{a_x^2 + a_y^2 + a_z^2}$ (sampled roughly every 50 ms). Exceeding the default **2.5 g** threshold twice within **400 ms** triggers a **15-second confirmation countdown** with buzzer and red LED alerts. If not cancelled via safety confirmation or dashboard reset before timeout, the firmware records an accident event, halts motor movement, and attempts an emergency SMS (including a Google Maps link when a valid GPS fix `< 5 s` old is available)[cite: 15].
- **Theft Detection & Geofencing:** When the theft guard is armed in an idle alert state, persistent motor activity, acceleration deviation $|g_{\text{total}} - 1| > 0.45\text{ g}$, or GPS speed $> 3\text{ km/h}$ over **1.5 seconds** triggers a theft alert (60-second repeat cooldown). Moving outside the configured **150 m** radius (computed via the Haversine formula) with a valid GPS fix triggers a geofence alert (120-second repeat cooldown)[cite: 15].
- **Remote Motor Control & Commands:** Supports forward, backward, left, right, stop (auto-stops after 4 seconds without a new driving command), and motor cut-off/resume via ThingsBoard RPC and SMS commands (`CUTOFF`, `RESUME`, `LOC`, `ARM`, `DISARM`, `SAFE`)[cite: 17].

---

## Hardware & Pin Configuration

### Major Components

- **Controller:** ESP32 DevKit V1
- **Sensors & Comms:** NEO-6M GPS module, MPU6050 accelerometer/gyroscope, SIM800L GSM/GPRS module
- **Actuators & Chassis:** L298N motor driver, 2WD chassis and DC gear motors, buzzer + NPN transistor, red & green LEDs, optional buttons
- **Power:** 2S 18650 Li-ion battery pack, 2S BMS, power switch, two LM2596 buck regulators (5 V and ~4.1 V), 1000 µF capacitor, voltage divider / current-limiting resistors[cite: 16, 17]

### ESP32 GPIO Mapping

| Device / Signal | ESP32 GPIO |
| :--- | :---: |
| GPS RX / TX | `17 / 16` |
| GSM RX / TX | `26 / 27` |
| MPU6050 SDA / SCL | `21 / 22` |
| L298N IN1 / IN2 | `12 / 13` |
| L298N IN3 / IN4 | `14 / 25` |
| Buzzer | `4` |
| Green LED | `32` |
| Red LED | `2` |
| Safety Button (optional) | `34` |
| Arm Button (optional) | `35`[cite: 16] |

---

## Evaluation Summary & Limitations

- **Verified in Documented Tests:** Firmware compiled cleanly (`1,058,728` bytes program storage, `50,912` bytes global variables); MPU6050 initialized (`WHO_AM_I = 0x70`, reading `1.16–1.18 g`, dashboard `1.17 g`); Wi-Fi (`-60 dBm`) and ThingsBoard MQTT connected; shared attribute updates (`150 m` geofence, `2.5 g` accident threshold, `30 s` telemetry interval) and LittleFS offline buffer flushing (3 buffered records flushed; pending log reduced from `2,408` to `1,892` bytes) were observed; dashboard displayed status, controls, and 6 timeline events[cite: 17, 18, 19].
- **Pending Validation & Limitations:** Indoor testing did not obtain a GPS satellite fix (`0` satellites), and GSM/GPRS and physical buttons were disabled in the supplied build. MQTT currently runs without encryption at QoS 0 (no per-record server receipt guarantee or preserved original buffered timestamps), SMS commands do not verify sender phone numbers, and accident/immobilization thresholds require further calibration and real-world testing[cite: 17, 18, 19].
