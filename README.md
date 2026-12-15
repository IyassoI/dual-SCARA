# Dual-Arm ESP32 SCARA Battery-Pack Assembly & Spot-Welding System

A dual-arm 4-axis hybrid SCARA robotic workstation powered by dual ESP32 controllers communicating over **ESP-NOW** for synchronized battery-pack assembly (**Arm 1: Gripper/Assembler**) and **spot welding** (**Arm 2: Spot Welder**), paired with a self-contained **WebGL 3D Web Serial Control Studio** (`web/index.html`).

## System Overview

- **Dual-Arm Architecture:** Identical 4-axis hybrid SCARA kinematics per arm (`Base` rotation NEMA 17 + DRV8825 with `120:21` gear ratio at `1/16` microstepping, `Z-Axis` lead screw NEMA 17 + DRV8825 with top-mounted limit switch, `Elbow` 180° positional servo, and `Gripper` / welder compliance 180° servo).
- **ESP-NOW Lockstep Sync:** Wireless step-completion flags and turn-handoff coordination between Arm 1 (`ROLE 1`) and Arm 2 (`ROLE 2`) without manual MAC configuration.
- **Auto-Disable Stepper Power Management:** Steppers remain disabled when idle and automatically enable during motion, preventing DRV8825 overheating.
- **Web Serial 3D Control Studio:** Real-time 3D workspace visualizer, manual & RPM-calibrated jogging, manual Z-start calibration, NO/NC limit switch polarity setup, sequence editor (1–3 batteries), live active-step tracking, and full C++ sketch export.

## Repository Structure

| Folder | Contents |
| :--- | :--- |
| [`web/`](./web/) | Self-contained WebGL 3D Web Serial Control Studio (`index.html`), served statically on Vercel over HTTPS |
| [`firmware/AppCalibTest/`](./firmware/AppCalibTest/) | Main ESP32 dual-arm calibration, ESP-NOW sync & sequence controller (`AppCalibTest.ino`, `CalibSequences.h`) |
| [`firmware/DRV8825_StepperBench/`](./firmware/DRV8825_StepperBench/) | Standalone DRV8825 NEMA 17 stepper diagnostic & microstepping test bench (`DRV8825_StepperBench.ino`) |
| [`3d design/`](./3d%20design/) | SolidWorks assemblies, `.STEP`, and `.STL` CAD models |
| [`simulations/`](./simulations/) | CoppeliaSim & MATLAB/Simulink dynamic and kinematic models |
| [`weekly reports/`](./weekly%20reports/) | Weekly engineering progress reports and documentation |
| [`datasheets/`](./datasheets/) | Hardware component datasheets and wiring references |

## Verified Arm 1 ESP32 Pinout (`AppCalibTest`)

| Function | ESP32 GPIO | Notes |
| :--- | :--- | :--- |
| **Base Stepper (STEP / DIR / EN)** | `25` / `26` / `27` | NEMA 17 + DRV8825 (`1/16` microstepping) |
| **Base Limit Switch** | `21` | `INPUT_PULLUP` (configurable NO/NC) |
| **Z-Axis Stepper (STEP / DIR / EN)** | `33` / `32` / `14` | NEMA 17 + DRV8825 lead screw |
| **Z-Axis Top Limit Switch** | `22` | `INPUT_PULLUP` (configurable NO/NC) |
| **Elbow Servo** | `18` | 180° positional servo (LEDC Ch 0) |
| **Gripper / Compliance Servo** | `19` | 180° positional servo (LEDC Ch 1) |
| **Spot Welder Trigger** | `16` | Opto / MOSFET / Relay output |
| **Hardware E-STOP** | `4` | Active-LOW (`INPUT_PULLUP` to GND) |

> **Dual-Arm Setup:** Set `ARM_ROLE_WELDER` (`ROLE 1` on Arm 1 Gripper, `ROLE 2` on Arm 2 Welder) via firmware or Web Serial (`ROLE 2` + `SEQ_SAVE`) so both ESP32s pair over ESP-NOW cleanly.

## Quick Start

1. **Firmware:** Open [`firmware/AppCalibTest/AppCalibTest.ino`](./firmware/AppCalibTest/AppCalibTest.ino) in Arduino IDE (ESP32 Arduino Core 2.x/3.x) and flash to your ESP32 boards. Use [`firmware/DRV8825_StepperBench/DRV8825_StepperBench.ino`](./firmware/DRV8825_StepperBench/DRV8825_StepperBench.ino) to verify stepper wiring and microstepping first.
2. **Web Studio (Vercel / HTTPS):** Open the deployed Vercel URL in **Chrome** or **Edge** (Web Serial API requires HTTPS and a Chromium browser), connect via USB Serial at `115200` baud, and control/calibrate both arms live.
