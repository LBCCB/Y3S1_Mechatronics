# STM32 + K230 Self-Balancing Robot

Two-wheeled self-balancing robot with embedded vision — final project for **ME333 Mechatronics Systems** at SUSTech (Year 3, Semester 1).

The system pairs an **STM32F767** real-time controller with a **K230** vision module. The STM32 runs attitude estimation and the PID balance loop and drives the motors; the K230 detects a colored target ball and sends motion commands to the STM32 over UART.

## Features

- STM32F767 (Cortex-M7) firmware built with STM32CubeMX / HAL and Keil MDK-ARM
- MPU-6050 DMP attitude estimation and PID balance/motion control
- K230 CanMV (MicroPython) script for color-blob detection at QVGA / RGB565
- UART command protocol between the vision and motion controllers
- Targets from the project brief: balance and complete the 3.6 m / 7.2 m course, then locate and push a target ball — each within 20 s

## Repository Layout

| Path | Contents |
| --- | --- |
| `firmware/stm32f767/` | STM32CubeMX project and Keil MDK-ARM firmware (`MDK-ARM/STM32F767-balance-car.uvprojx`) |
| `vision/k230.py` | K230 camera color-tracking and UART command script |
| `hardware/cad/` | SolidWorks parts: K230 mount (`k230-protective-part.SLDPRT`) and platform (`mounting-platform.SLDPRT`) |
| `tools/canmv-ide/` | Portable CanMV IDE for running and debugging K230 scripts |
| `docs/` | Final report, project brief, and lab reports |

## Hardware

| Component | Model / notes |
| --- | --- |
| MCU | STM32F767IGT6 (Cortex-M7) |
| Vision | K230D camera module |
| IMU | MPU-6050 (6-axis with on-chip DMP) |
| Motor driver | TB6612FNG dual H-bridge |
| Motors | 12 V DC geared motors with AB hall encoders |
| Power | 12 V LiPo battery pack |

## Getting Started

1. **Firmware** — open `firmware/stm32f767/MDK-ARM/STM32F767-balance-car.uvprojx` in Keil MDK-ARM and flash the STM32F767 board.
2. **Vision** — open `vision/k230.py` in CanMV IDE (`tools/canmv-ide/bin/canmvide.exe`) and run it on the K230 board.
3. **Link** — `k230.py` configures UART1 at 9600 baud on pins 40/41; make sure the STM32 firmware uses matching UART settings.

## Documentation

- `docs/final-report.pdf` — full project report (hardware/software design, tests, analysis)
- `docs/project-brief.docx` — course project description
- `docs/lab-reports/` — lab reports and archived exercises
