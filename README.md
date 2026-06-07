# 🚗 Adaptive Distance-Keeping Robot — STM32F407

> Autonomous mobile platform with **Stepped** and **Interpolative Cruise Control** algorithms, ultrasonic feedback, and real-time Bluetooth telemetry.

[![Platform](https://img.shields.io/badge/Platform-STM32F407G--DISC1-blue?logo=stmicroelectronics)](https://www.st.com/en/evaluation-tools/stm32f4discovery.html)
[![HAL](https://img.shields.io/badge/Library-STM32%20HAL-brightgreen)](https://www.st.com/en/embedded-software/stm32cube-mcu-mpu-packages.html)
[![Language](https://img.shields.io/badge/Language-C-orange?logo=c)](https://en.wikipedia.org/wiki/C_(programming_language))
[![IDE](https://img.shields.io/badge/IDE-STM32CubeIDE-red)](https://www.st.com/en/development-tools/stm32cubeide.html)
[![License](https://img.shields.io/badge/License-MIT-lightgrey)](LICENSE)

---

## 📋 Table of Contents

- [Description](#-description)
- [Features](#-features)
- [Hardware](#-hardware)
- [Software Architecture](#-software-architecture)
- [Wiring & Power Distribution](#️-wiring--power-distribution)
- [Implemented Algorithms](#-implemented-algorithms)
- [Bluetooth Telemetry](#-bluetooth-telemetry)
- [Setup & Build](#️-setup--build)
- [Calibration](#-calibration)
- [Team & Context](#-team--context)

---

## 📖 Description

This project implements an autonomous robotic chassis capable of **dynamic distance-keeping and speed regulation** based on ultrasonic feedback. The robot uses a hardware-level **Moving Average Filter** to smooth sensor data and adjusts its DC motor PWM in real time.

It features two distinct speed regulation profiles — **Stepped** and **Interpolative** — toggled via a physical button, with real-time status, odometry, and an ASCII visual map transmitted over Bluetooth to a mobile terminal.

---

## ✨ Features

| Feature | Status | Details |
|---|---|---|
| Non-blocking Telemetry | ✅ | Transmits data via USART3 without hanging the main loop |
| Stepped Controller | ✅ | 3-tier discrete PWM steps based on distance thresholds |
| Interpolative Controller | ✅ | Smooth linear speed calculation for fluid braking |
| Signal Filtering | ✅ | 10-sample Moving Average Filter on Echo input |
| Asynchronous Bluetooth | ✅ | Interrupt-driven `RX` processing with volatile flags |
| Dynamic Motor Compensation | ✅ | Independent `L` and `R` multipliers for straight-line driving |
| Power Isolation | ✅ | Separated logic and load power networks for EMI stability |
| Hardware Braking | ✅ | Cuts H-Bridge directional pins for instant dead-stop on `X` |

---

## 🔧 Hardware

### Component List

| Component | Model | Role |
|---|---|---|
| Microcontroller | STM32F407G-DISC1 | Main processing unit — ARM Cortex-M4 @ 168MHz |
| Motor Driver | L298N Dual H-Bridge | High-current PWM for DC motors |
| Motors | 2× DC with gearbox | Differential drive chassis |
| Distance Sensor | HC-SR04 | Ultrasonic environmental scanning |
| Servo Motor | SG90 / MG996R | Sensor panning mount |
| Bluetooth Module | HC-05 (Slave) | Wireless telemetry and HMI |
| Power Supply | 6× AAA (9V) + Buck Module | Dual-rail isolated power delivery |

### STM32F407G-DISC1 Pinout

```text
┌─────────────────────────────────────────────┐
│  MOTORS (L298N)                             │
│  TIM1_CH1 → PE9  (Left PWM)                 │
│  TIM1_CH2 → PE11 (Right PWM)                │
│  IN1 → PD0  IN2 → PD1  (Right direction)    │
│  IN3 → PD2  IN4 → PD3  (Left direction)     │
├─────────────────────────────────────────────┤
│  ULTRASONIC SENSOR (HC-SR04)                │
│  Trig → PA1 (GPIO Output)                   │
│  Echo → PA2 (TIM5_CH3 Input Capture)        │
├─────────────────────────────────────────────┤
│  SERVO MOTOR                                │
│  PWM  → PA0 (TIM2_CH1)                      │
├─────────────────────────────────────────────┤
│  BLUETOOTH (HC-05)                          │
│  STM32 TX (PD8) → HC-05 RXD                 │
│  STM32 RX (PD9) → HC-05 TXD                 │
│  USART3 @ 9600 baud, Asynchronous           │
├─────────────────────────────────────────────┤
│  HMI (Button & LEDs)                        │
│  Toggle Mode → PB0 (Input)                  │
│  LED Green   → PD12 (Stepped Mode)          │
│  LED Orange  → PD13 (Interpolative Mode)    │
│  LED Red     → PD14 (Telemetry Heartbeat)   │
└─────────────────────────────────────────────┘
```

---

## 🏗️ Software Architecture

The firmware is built on the **STM32 HAL library** and relies heavily on hardware timers rather than blocking delays.

| Peripheral | Configuration | Purpose |
|---|---|---|
| **TIM1** | Prescaler 167, Period 1000 | High-frequency PWM for DC motor speed control |
| **TIM2** | 50Hz output | Servo motor positioning |
| **TIM5** | Input Capture mode | Microsecond-accurate HC-SR04 Echo pulse measurement |
| **USART3** | Async, interrupt-driven | Bluetooth TX/RX — `HAL_UART_RxCpltCallback` with volatile flag system |

The volatile flag design prevents buffer overflows and latency spikes in the main control loop.

---

## ⚡️ Wiring & Power Distribution

To prevent Back-EMF and voltage sags from resetting the microcontroller, the system uses a **Star Grounding** and **isolated power topology**:

```text
 6×AAA (9V) ──+──→ L298N VCC (Raw motor power)
              │
              └──→ Buck Converter (Set to 5.0V) ──+──→ STM32 (5V pin)
                                                  │
                                                  ├──→ HC-SR04 VCC
                                                  │
                                                  └──→ HC-05 VCC

⚠️  CRITICAL: L298N 5V jumper must be REMOVED.
⚠️  CRITICAL: ALL GND pins (Battery, Buck In, Buck Out, L298N, STM32)
              must be tied to a common rail.
```

---

## 🧠 Implemented Algorithms

### 1. Moving Average Filter

Raw ultrasonic data often contains spikes due to acoustic reflections. The software maintains a **10-sample circular buffer** (`AVG_SAMPLES 10`) to calculate a rolling average, guaranteeing smooth speed transitions.

```c
#define AVG_SAMPLES 10

static float dist_buffer[AVG_SAMPLES];
static uint8_t buf_index = 0;

float moving_average_filter(float new_sample) {
    dist_buffer[buf_index] = new_sample;
    buf_index = (buf_index + 1) % AVG_SAMPLES;

    float sum = 0;
    for (int i = 0; i < AVG_SAMPLES; i++) sum += dist_buffer[i];
    return sum / AVG_SAMPLES;
}
```

---

### 2. Stepped Regulator (Mode 1)

A discrete mapping logic that jumps between predefined speeds based on hard thresholds. Suitable for simple, predictable environments.

| Distance | Action | PWM Value |
|---|---|---|
| `dist < 10 cm` | **Stop** | 0 |
| `dist < 20 cm` | **Crawl** | 150 |
| `dist < 50 cm` | **Cruise** | 600 |
| `dist ≥ 50 cm` | **Max Speed** | 950 |

---

### 3. Interpolative Regulator (Mode 2)

A **continuous linear function** that dynamically calculates the exact PWM based on distance. Eliminates the mechanical jerk associated with stepped transitions, resulting in fluid, proportional braking.

```c
// Linear interpolation between d1 and d2
// Maps distance range [d1, d2] → speed range [v1, v3]
float ratio = (dist - d1) / (d2 - d1);
float speed = (float)v1 + ((float)v3 - (float)v1) * ratio;
```

> `d1 = 20.0 cm` → braking starts (`v1 = 150`)  
> `d2 = 50.0 cm` → max speed reached (`v3 = 950`)

---

## 📡 Bluetooth Telemetry

The robot broadcasts a formatted **dashboard packet every 500ms** via the HC-05 module. Connect with any Serial Bluetooth Terminal app (Android/iOS).

### Commands

| Command | Action |
|---|---|
| `S` / `s` | Start / Enable autonomous driving |
| `X` / `x` | **Emergency hardware brake** — forces PWM to 0 and cuts L298N direction pins |

### Example Terminal Output

```text
ROBOT INITIALIZAT. Trimite S pt START.

ROBOT PORNIT!
==================
Status : MERS
Regim  : Gradual
Dist   : 34 cm
PWM    : 62%
Harta  : #|##|##|##|##|##|##
==================
```

---

## 🛠️ Setup & Build

### 1. Clone the repository

```bash
git clone https://github.com/your-username/adaptive-cruise-robot.git
```

### 2. Open in STM32CubeIDE

```
File → Import → General → Existing Projects into Workspace
```

Select the cloned folder and click **Finish**.

### 3. Build

```
Ctrl + B
```

### 4. Flash

Connect the STM32F407G-DISC1 via mini-USB, then:

```
Run → Run As → STM32 C/C++ Application
```

---

## 🎯 Calibration

Depending on your chassis and motor wear, fine-tune these variables in `main.c` before a demonstration:

```c
// --- Motor Compensation ---
// Decrease the value of the FASTER motor to drive perfectly straight
float compensation_L = 0.85f;  // Left motor at 85% power
float compensation_R = 1.0f;   // Right motor at 100% power

// --- Distance Thresholds (Interpolative Mode) ---
float d1 = 20.0f;  // Distance (cm) at which braking begins
float d2 = 50.0f;  // Distance (cm) at which max speed is reached
```

> **Tip:** Place the robot on a flat surface and run it without an obstacle. Adjust `compensation_L` / `compensation_R` until it tracks a straight line.

---

## 👥 Team & Context

Developed within the **Faculty of Automation and Computing**, specialization **Systems Engineering (IS)**  
📍 Politehnica University of Timișoara (UPT) — Aqualix Slayers team  
📅 June 2026

---

*Built with STM32 HAL · Powered by ARM Cortex-M4 · Driven by curiosity*
