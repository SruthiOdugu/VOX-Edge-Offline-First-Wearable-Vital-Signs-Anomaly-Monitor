
**An offline-first wearable health monitor on ESP32-S3 + MAX30102, built and verified in the Mokxi simulator.**

*Author: Sruthi Odugu*

VOX Edge is an offline-first, low-power-oriented wearable health monitoring system built around an **ESP32-S3-DevKitC-1** microcontroller and a **MAX30102** pulse oximeter sensor, designed and verified in the Mokxi simulation environment. It addresses a practical limitation of many connected health wearables: constant cloud or phone dependency creates blind spots when connectivity drops, while naive threshold alarms and blocking sensor loops cause lag, false triggers and alert fatigue.

> **Disclaimer:** VOX Edge is an educational prototype. It is simulated, its SpO₂ estimate is not clinically calibrated, and it is **not a medical device**.

📄 **Full technical report:** [VOX_Edge_Report.pdf](https://github.com/user-attachments/files/36201433/VOX_Edge_Report.pdf)

---

## Table of contents
1. [Features](#features)
2. [Hardware and pin map](#hardware-and-pin-map)
3. [System architecture](#system-architecture)
4. [Alert logic](#alert-logic)
5. [Offline flash buffering](#offline-flash-buffering)
6. [Serial commands](#serial-commands)
7. [Getting started (Mokxi)](#getting-started-mokxi)
8. [Simulation results](#simulation-results)
9. [Test cases](#test-cases)
10. [Repository structure](#repository-structure)
11. [Known limitations](#known-limitations)
12. [Roadmap](#roadmap)
13. [References](#references)

---

## Features

- **Non-blocking firmware:** a cooperative `millis()` scheduler; no `delay()` and no 100-sample batch loops.
- **Responsive vitals:** beat-to-beat HR with a 3-interval median filter plus adaptive EMA; SpO₂ from the red/IR AC/DC ratio.
- **Tiered detection:** `NORMAL` → `WARNING` (silent, logged) → `CRITICAL` (4 s LED + buzzer alert, logged).
- **Alert-fatigue control:** 10 s cooldown after a critical trigger, separate 10 s cooldown for warning logs.
- **Offline resilience:** up to 50 anomaly records in an ESP32 NVS ring buffer, cleared on sync.
- **Live OLED:** link mode, live tick, HR, SpO₂, state, reason, confidence, log count, alert/cooldown timer and uptime.
- **Diagnostics:** 1 Hz serial telemetry (IR/red level, samples per second, AC/DC values, OLED redraw time).

## Hardware and pin map

| Part | Interface | Pin / address |
|---|---|---|
| ESP32-S3-DevKitC-1 | – | – |
| MAX30102 pulse oximeter / HR sensor | I²C | `0x57` |
| SSD1306 128×64 OLED | I²C | `0x3C` |
| I²C bus (shared, 400 kHz) | – | **SDA = GPIO 21**, **SCL = GPIO 39** |
| Status LED | Output | GPIO 2 |
| Sync button | `INPUT_PULLUP` (active low) | GPIO 4 |
| Alert buzzer | LEDC tone, 2200 Hz | GPIO 5 |

> On real hardware, make sure the I²C bus has pull-up resistors (many breakout boards already include them). See the report, section 4, for sizing against the I²C specification.

## System architecture

[Architecture]<img width="1137" height="593" alt="Circuit" src="https://github.com/user-attachments/assets/84d630b8-de12-400f-9361-bda2999e428c" />

| Task | Period |
|---|---|
| MAX30102 FIFO poll (capped per pass) | 10 ms |
| Vital evaluation + classification | 250 ms |
| OLED refresh | 375 ms |
| Serial telemetry | 1000 ms |

[Pipeline]<img width="1483" height="688" alt="fig-pipeline" src="https://github.com/user-attachments/assets/29459a8a-f6ed-454d-83d9-e03fa58797a4" />


**Finger presence and warm-up gating:** readings are gated on infrared level (`IR > 5000`). The display shows `NO_FINGER` when IR is at or below the threshold, then `ACQUIRING` while beat confidence builds and a 100-sample warm-up completes for the SpO₂ estimate (about 1 s at 100 samples/s).

## Alert logic

[State machine]<img width="1545" height="740" alt="fig-state-machine" src="https://github.com/user-attachments/assets/c305d7ac-51f9-46e0-a966-39ddc471bef8" />


| State | Condition | Output |
|---|---|---|
| `NORMAL` | HR 55–105 bpm, SpO₂ ≥ 94 %, small HR delta | Monitoring, no buzzer |
| `WARNING` | HR 106–129 (`HR_ELEVATED`) or 46–54 (`HR_BELOW_REST`), SpO₂ 90–93 % (`SPO2_MILD`), or HR change ≥ 20 bpm within 3 s (`HR_DELTA`) | Log to NVS, print `WARN_EVENT`, **no buzzer** |
| `CRITICAL` | HR ≥ 130, HR ≤ 45, or SpO₂ < 90 % | 4 s alert (LED blink 150 ms + 2200 Hz tone), log to NVS, auto-sync if linked, 10 s cooldown |

[Alert timing]<img width="1510" height="452" alt="fig-alert-timing" src="https://github.com/user-attachments/assets/ffe582be-a146-428b-be1d-5f0accc57d19" />


## Offline flash buffering

Each anomaly is a compact **12-byte** record (uptime, HR, SpO₂, severity, reason code, confidence) stored in the ESP32 `Preferences` (NVS) flash. Records form a ring buffer of 50 entries (oldest overwritten when full). A sync, via the link commands or the GPIO 4 button, prints the buffered records and clears the log.

## Serial commands

Open the serial monitor at **115200 baud**.

| Command | Action |
|---|---|
| `BLE_ON` / `BLE_OFF` | Simulate a BLE link up / down |
| `WIFI_ON` / `WIFI_OFF` | Simulate a Wi-Fi link up / down |
| `DUMP_LOG` | Print buffered records without clearing them |

Button on GPIO 4: if offline, it simulates a BLE connection and syncs; if already linked, it syncs the log.

## Getting started (Mokxi)

1. Create an **ESP32-S3-DevKitC-1** project in the Mokxi simulator.
2. Add a **MAX30102**, an **SSD1306 OLED**, an LED + resistor, a buzzer and a push button, and wire them per the pin map above.
3. Paste [`firmware/vox_edge/vox_edge.ino`](firmware/vox_edge/vox_edge.ino) into the editor.
4. Add the libraries listed in [`firmware/vox_edge/libraries.txt`](firmware/vox_edge/libraries.txt).
5. Run the simulation, enable the finger (**F**) on the MAX30102 and move the HR / SpO₂ sliders.

## Simulation results

| Normal (72 bpm, 98 %) | Warning: HR elevated (117 bpm) |
|---|---|
| ![Normal]<img width="1207" height="740" alt="normal state" src="https://github.com/user-attachments/assets/3221404d-7156-4874-bc4d-53c34efe9064" />
 | ![Warning]<img width="1221" height="790" alt="heart rate elevated- Warning State" src="https://github.com/user-attachments/assets/26ddf9d9-3e64-4204-b588-44d3636f4362" />
 |

| Critical: HR high (158 bpm) | Critical: HR low (48 bpm) |<img width="1197" height="735" alt="HR SPO2 CRITICAL" src="https://github.com/user-attachments/assets/264e0fc4-5f4f-4327-8049-d5e56b61d01b" />

|---|---|

| ![HR high] |<img width="1221" height="790" alt="heart rate elevated- Warning State" src="https://github.com/user-attachments/assets/ce718870-284c-4e1b-975d-eb17cc6b91cc" />
 |

| Critical: SpO₂ low | Cooldown active |
|---|---|
| ![SpO2 low]<img width="1181" height="663" alt="SPO2 LOW BUZZ AND LED ACTIVATE" src="https://github.com/user-attachments/assets/c8ebf1bb-b4c6-4bea-a294-87eed0a8ece4" />

 | ![Cooldown](docs/images/cooldown-active.png) |

| Alert, LED lit | Alert, LED in off phase of blink |
|---|---|
| ![LED]<img width="1217" height="748" alt="HRE-LED" src="https://github.com/user-attachments/assets/95d1cdf8-0391-4c55-80bf-878ef61181e9" />
 | ![Buzzer]<img width="1172" height="667" alt="HRE-BUZZER" src="https://github.com/user-attachments/assets/9eaa0e83-fa1c-4045-9837-64ccba6148db" />
 |

## Test cases

Full procedures, expected and observed results are in the [report](docs/VOX_Edge_Report.pdf) (section 8).

| ID | Scenario | Result |
|---|---|---|
| TC-01 | Normal 72 bpm / 98 % | ✅ Verified (screenshot + serial) |
| TC-02 | HR elevated, warning, no buzzer | ✅ Verified |
| TC-03 | HR ≥ 130, critical alert | ✅ Verified |
| TC-04 | HR ≤ 45, critical alert | ✅ Verified |
| TC-05 | SpO₂ < 90 %, critical alert | ✅ Verified |
| TC-06 | Buzzer only during critical | ✅ Verified (buzzer indicator absent in normal, warning and cooldown captures) |
| TC-07 | Cooldown suppresses re-trigger | 🟡 Partially verified (suppression seen; re-trigger after 10 s not yet captured) |
| TC-08 | Finger removed → `NO_FINGER` | ⬜ Not yet captured |
| TC-09 | Button / `BLE_ON` sync clears log | ⬜ Not yet captured |
| TC-10 | `DUMP_LOG` output | ⬜ Not yet captured |
| TC-11 | Ring buffer wraps after 50 entries | ⬜ Not yet captured |
| TC-12 | Log survives power cycle | ⬜ To be verified on hardware |


## Known limitations

- Simulation only; the sensor model is Mokxi's, not a real PPG signal.
- SpO₂ uses an empirical linear approximation (`110 − 25·R`) and is not clinically calibrated.
- BLE and Wi-Fi are **simulated link flags**; no radio stack is implemented.
- No RTC; log timestamps are seconds since boot.
- Power management (light sleep, FIFO interrupt on the MAX30102 `INT` pin) is **not implemented yet**; low-power operation is a design goal.
- In the Mokxi runs the simulated clock advanced far slower than wall-clock time, so on-screen updates can look delayed; all timings in the report are in simulated milliseconds.

## Roadmap

- Use the MAX30102 `INT` pin (FIFO almost-full) and light sleep between samples.
- Real BLE GATT service for log sync; add an RTC or phone-supplied time.
- Calibrate SpO₂ against a reference oximeter; add motion-artifact rejection.
- Run on real hardware and capture the remaining test cases.

## References

1. NXP Semiconductors, *UM10204: I²C-bus specification and user manual*.
2. Analog Devices (Maxim), *MAX30102 datasheet*.
3. Solomon Systech, *SSD1306 datasheet*.
4. Espressif, *Arduino-ESP32 documentation: Preferences (NVS), LEDC, Wire*.
5. SparkFun MAX3010x library; Adafruit SSD1306 and GFX libraries.

## License

MIT. See [`LICENSE`](LICENSE). © 2026 Sruthi Odugu.
