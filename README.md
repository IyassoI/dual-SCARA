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
| [`3d design/`](./3d%20design/) | SolidWorks assemblies & parts (`solidworks/`) and CAD automation scripts/renders (`sw_tools/`) |
| [`pcb design/`](./pcb%20design/) | KiCad schematics, PCB layouts, Gerbers, assembly/etch PDFs, previews, and DRC reports (`01_SCARA_Arm_PCB`, `02_Power_EStop_Charger_PCB`, `03_Spot_Welder_CapBank_PCB`) |
| [`bom/`](./bom/) | Complete Bill of Materials spreadsheet (`Dual-Arm SCARA & DIY Spot Welder BOM.xlsx`) |
| [`simulations/`](./simulations/) | CoppeliaSim scenes & Lua controller (`coppeliasim/`), MATLAB/Simulink dynamic model & STEP files (`matlab_simulink/`), and motor sizing spreadsheets (`motor_sizing/`) |
| [`weekly reports/`](./weekly%20reports/) | Weekly engineering progress reports and documentation |
| [`datasheets/`](./datasheets/) | Hardware component datasheets and wiring references |

## Verified Controller PCB ESP32 Pinout (`01_SCARA_Arm_PCB` / `AppCalibTest`)

| Function | ESP32 GPIO | PCB Net & Notes |
| :--- | :--- | :--- |
| **Base Stepper (STEP / DIR / EN)** | `26` / `25` / `27` | `STP1` / `DIR1` / `EN1` → `U_DRV1` (NEMA 17 + DRV8825) |
| **Base Limit Switch** | `16` | `LIM_B_F` via 10k/100nF RC filter → `J_LIM_BASE` (NO/NC configurable) |
| **Z-Axis Stepper (STEP / DIR / EN)** | `33` / `32` / `14` | `STP2` / `DIR2` / `EN2_B` → `U_DRV2` (NEMA 17 + DRV8825 lead screw) |
| **Z-Axis Top Limit Switch** | `17` | `LIM_Z_F` via 10k/100nF RC filter → `J_LIM_Z` (NO/NC configurable) |
| **Elbow Servo** | `18` | `PWM_SRV1` → `J_SRV1` (180° positional servo, LEDC Ch 0) |
| **Gripper / Compliance Servo** | `19` | `PWM_SRV2` → `J_SRV2` (180° positional servo, LEDC Ch 1) |
| **Aux Spot Welder Trigger** | `23` | Spare GPIO (NC on Arm PCB; Power/E-STOP PCB uses mechanical `J_PROBE` switch) |
| **Hardware E-STOP** | `34` | `ESTOP_F3` (NO-to-GND `FALLING` ISR, external 10k pull-up + RC filter) |

> **Dual-Arm Setup:** Set `ARM_ROLE_WELDER` (`ROLE 1` on Arm 1 Gripper, `ROLE 2` on Arm 2 Welder) via firmware or Web Serial (`ROLE 2` + `SEQ_SAVE`) so both ESP32s pair over ESP-NOW cleanly.

## Quick Start

1. **Firmware:** Open [`firmware/AppCalibTest/AppCalibTest.ino`](./firmware/AppCalibTest/AppCalibTest.ino) in Arduino IDE (ESP32 Arduino Core 2.x/3.x) and flash to your ESP32 boards. Use [`firmware/DRV8825_StepperBench/DRV8825_StepperBench.ino`](./firmware/DRV8825_StepperBench/DRV8825_StepperBench.ino) to verify stepper wiring and microstepping first.
2. **Web Studio (Vercel / HTTPS):** Open the deployed Vercel URL in **Chrome** or **Edge** (Web Serial API requires HTTPS and a Chromium browser), connect via USB Serial at `115200` baud, and control/calibrate both arms live.
