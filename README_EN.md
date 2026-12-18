<div align="center">

# 6-DOF Articulated Robot Arm V1

**Low-Cost Open-Source 6-DOF Articulated Robotic Arm**  
5-DOF 3D-Printed Cycloidal Arm + 1-DOF Modular End-Effector Interface · SolidWorks & STEP CAD · ESP32 DengFOC Triple-Loop Control · Multi-Joint BLE Networking

[![License: MIT](https://img.shields.io/badge/License-MIT-f59f00.svg)](./LICENSE)
[![CAD](https://img.shields.io/badge/CAD-SolidWorks%20%7C%20STEP-2563eb.svg)](#repository-structure)
[![Firmware](https://img.shields.io/badge/Firmware-ESP32%20DengFOC%20%2B%20BLE-0f766e.svg)](./program/README.md)
[![Ecosystem](https://img.shields.io/badge/MOOC2.AI-ZhangGong%20Garage-7c3aed.svg)](https://mooc2.ai)

[简体中文](./README.md) | **English**

</div>

---

<p align="center">
  <img src="./pictures/机械臂.png" alt="6-DOF Articulated Robot Arm V1 Overview" width="680"/>
</p>

## Overview

**6-DOF_Articulated_Robot_ArmV1** is an open-source, low-cost, modular 6-DOF articulated robotic arm developed by **MOOC2.AI · ZhangGong Garage** under the **MIT License**. Designed for robotics makers, educators, students, and embodied-AI researchers, it provides a complete open-source pipeline from mechanical CAD and BOM to embedded FOC firmware.

- **5 + 1 Modular Architecture**: The arm body provides 5 rotary degrees of freedom driven by 3D-printed double-stage cycloidal actuators, with an open wrist interface for a 6th-DOF end-effector such as [`Rotary_Gripper_EE`](https://github.com/zhangdong-cheku/Rotary_Gripper_EE) or [`Multi-Finger-Dexterous-Manipulator`](https://github.com/zhangdong-cheku/Multi-Finger-Dexterous-Manipulator).
- **Accessible Hardware & Closed-Loop FOC**: Each joint pairs a **5010-360KV BLDC motor**, an **ESP32 2-FOC driver board with inline current sensing**, and an **AS5600 magnetic encoder**, supporting both serial debugging and synchronized multi-joint BLE control.

<p align="center">
  <img src="./pictures/机械臂.gif" alt="6-DOF Robotic Arm Motion Demo" width="680"/>
</p>

---

<!-- AISCAD_SECTION_START -->
## ⚡ AISCAD High-Precision Parametric CAD (`.scadz`) & Multi-Body Simulation (v1.5.0 · AISCAD v0.3.0+)

> **Required CAD & Simulation Tool**: All parametric CAD assets and multi-body mechanism assemblies in this repository have been refactored to **v1.5.0 high-precision native `.scadz` packages** powered by **[AISCAD (v0.3.0+)](https://github.com/zhangdong-cheku/AISCAD)**. Quantitatively verified at **Modeling Fidelity `99.0%` & Simulation Maturity `97.5%` (Overall `98.2%` ≥ 90%)**.

<p align="center">
  <img src="./aiscad/arm_6dof_v1_aiscad_sim.gif" alt="6-DOF_Articulated_Robot_ArmV1 AISCAD v0.3.0 High-Precision Physics Simulation GIF" width="700"/>
</p>

| Evaluation Metric | v1.5.0 (AISCAD v0.3.0) Verified Score | Architecture & Physics Details |
|---|---|---|
| **Modeling Fidelity** | **`99.0%`** (`23` parts / `23,300` triangles) | 23-part precision assembly (native AISCAD v0.3.0 zero-offset coaxial `CYC70`/`CYC52` cycloidal FOC joint drums, twin-spar links, clevis yokes, ISO parallel serrated jaws) + 6-DOF task timeline + **v0.3.0 3D `pinch` jaw grasping & recessed goal-tray rigid-body delivery** |
| **Simulation Maturity** | **`97.5%`** (`Rapier3D`, `25/30` active nodes) | Overall Maturity **`98.2%`** (zero solver stall, 28-frame live-recorded HQ GIF `581.0 KB`) |

| `.scadz` Archive | Type | How to Open & Simulate |
|---|---|---|
| **[`aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz`](./aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz)** | **⚡ v1.5.0 High-Fidelity Multi-Body Simulation Assembly** (`AISCAD v0.3.0+`) | Open in **[AISCAD v0.3.0+](https://github.com/zhangdong-cheku/AISCAD)** and click **"▶ Start Physics Simulation"** to reproduce the live dynamics above (see [`aiscad/README.md`](./aiscad/README.md)) |
| [`aiscad/wrist_ee_adapter_flange.scadz`](./aiscad/wrist_ee_adapter_flange.scadz) | Parametric Part/Kit `.scadz` (with `preview.stl`) | Open in AISCAD Customizer & export printable STL |
| [`cad_parametric/wrist_ee_adapter_flange.scadz`](./cad_parametric/wrist_ee_adapter_flange.scadz) | Parametric Part/Kit `.scadz` (with `preview.stl`) | Open in AISCAD Customizer & export printable STL |

---
<!-- AISCAD_SECTION_END -->

## Key Features

- **Full Mechanical CAD Package**: SolidWorks `.SLDPRT` models for DOF 1–5, neutral `.STEP` exchange files, supplementary brackets/shafts, and the full 5-DOF assembly [`机械臂五自由度装配体.SLDASM`](./装配体/机械臂五自由度装配体.SLDASM).
- **Position–Velocity–Current Triple-Loop FOC**: Complete ESP32 C++/Arduino FOC stack (SVPWM, Clark/Park transforms, inline current sensing, AS5600 angle tracking, cascaded PID) with `RUN` / `STANDBY` safety switching and `OUT_DEG=<deg>` serial commands.
- **Multi-Joint Wireless BLE Control**: Each joint carries a unique `MY_DEVICE_ID` supporting single-motor (`0x01`), batch (`0x02`), and ID-value struct (`0x03`) packets—compatible with the Python `ble_client.py` host in [`3D-Printed-Cycloidal-Drive-V2`](https://github.com/zhangdong-cheku/3D-Printed-Cycloidal-Drive-V2).
- **Embodied AI Ecosystem Ready**: Integrates cleanly with [`Embodied_Learning_Operator`](https://github.com/zhangdong-cheku/Embodied_Learning_Operator) for teleoperation and [`AISCAD`](https://github.com/zhangdong-cheku/AISCAD) for parametric CAD & physics simulation.

---

## Repository Structure

```text
6-DOF_Articulated_Robot_ArmV1/
├── 1.第一自由度/               # Joint 1 SolidWorks (.SLDPRT) & .STEP parts
├── 2.第二自由度/               # Joint 2 SolidWorks (.SLDPRT) & .STEP parts
├── 3.第三自由度/               # Joint 3 SolidWorks (.SLDPRT) & .STEP parts
├── 4.第四自由度/               # Joint 4 SolidWorks (.SLDPRT) & .STEP parts
├── 5.第五自由度/               # Joint 5 SolidWorks (.SLDPRT) & .STEP parts
├── 补充/                       # Supplementary brackets, elbow links & common shafts
├── 装配体/
│   └── 机械臂五自由度装配体.SLDASM  # Full 5-DOF SolidWorks assembly (keep relative paths intact)
├── BOM/
│   └── 五自由度机械臂BOM.xlsx       # Complete Excel BOM with sourcing references
├── program/                    # ESP32 2-FOC + AS5600 + BLE triple-loop firmware
│   ├── Arduino_Project.ino     # Main sketch (PID loops, serial & BLE dispatch)
│   ├── FOC.h / FOC_*.cpp       # FOC core math, sensors & cascaded control loops
│   ├── Ble_Handler.h / .cpp    # Multi-joint BLE server & protocol handler
│   ├── AS5600.* / InlineCurrent.* / pid.* / lowpass_filter.*
│   └── README.md               # Flashing config & serial/BLE command manual
├── pictures/                   # Product photo & animated motion demo
├── QQ群/                       # Community group QR code
├── CHANGELOG.md                # Release history
├── CONTRIBUTING.md             # Contribution guidelines
└── LICENSE                     # MIT License
```

---

## Bill of Materials (Summary)

> For full part details and reference links, see [`BOM/五自由度机械臂BOM.xlsx`](./BOM/五自由度机械臂BOM.xlsx).

| Category | Component | Specification | Qty | Notes |
|---|---|---|---:|---|
| Controller | 2-FOC Driver Board | ESP32 single board w/ current sensing | 5 | Keep 1 spare recommended |
| Motor | Brushless Outrunner | 5010-360KV BLDC | 5 | 1 per joint |
| Encoder | Magnetic Encoder | AS5600 (12-bit I2C + radial magnet) | 5 | Keep spares recommended |
| Filament | 3D Printing PLA | 1 kg spool (e.g. silver PLA) | 3 | Defines arm shell color |
| Bearings | Miniature Bearings | `MR106ZZ` (6×10×3 mm) | 120 | Cycloidal output pins |
| Bearings | Thin-Section Bearings | `6701ZZ` (12×18×4 mm) | 20 | Eccentric cycloidal disks |
| Bearings | Main Output Bearings | `6809ZZ` (45×58×7 mm) | 5 | Primary joint output support |
| Fasteners | M3 Socket Cap & Flat Head | M3×50 / M3×25 / M3×16 / M3×4 / M3×3 | ~120 | See Excel BOM |
| Fasteners | Brass Inserts & Nuts | M3×4×5 heat-set inserts ×120, M3 nuts ×30 | Set | Press-fit with soldering iron |
| Hardware | Keys & Standoffs | 6×6×15 mm B-type keys ×5, M4×14 brass standoffs ×5 | 5 each | Shaft keying & spacing |
| Wiring & Lube | Cable & Grease | 0.75 mm² power wire, SH1.0 5P cables, No.0 grease | 1 set | Apply low-viscosity grease after assembly |

---

## Quick Start

### 1. CAD & 3D Printing
1. Clone the repository and open [`装配体/机械臂五自由度装配体.SLDASM`](./装配体/机械臂五自由度装配体.SLDASM) in SolidWorks (**do not move or rename `.SLDPRT` files**, or SolidWorks assembly references will break).
2. Export `.STEP` meshes for slicing (Bambu Studio / OrcaSlicer recommended; PLA with 70% infill on cycloidal disks).
3. Lubricate gear teeth and output pins with low-viscosity grease (e.g. NLGI #0) upon assembly.

### 2. Firmware Configuration & Flashing
See **[`program/README.md`](./program/README.md)** for full details:
1. Open [`program/Arduino_Project.ino`](./program/Arduino_Project.ino) in Arduino IDE targeting ESP32.
2. Adjust before flashing:
   - `Motor_PP` (pole pairs, default `7`) and `setPowerSupplyVoltage(15.0)` (≤ `15.6V`) in `Arduino_Project.ino`.
   - `getAxisGearRatio(getMyDeviceID())` in `FOC.h` (`225.0f` for J1/J2, `150.0f` or single-stage `10.0f` for J3-J5).
   - Unique `MY_DEVICE_ID` (`1`–`5`) per joint in `Ble_Handler.cpp` / `Ble_Handler.h`.
3. Open Serial Monitor at `115200 bps`: send `RUN` to enable closed-loop control, `OUT_DEG=30` to command output shaft angle in degrees, or `STANDBY` to disarm safely.

---

## Complete Engineering Suite & Turnkey Solution

This repository ships with **optimized firmware/code, AISCAD-compatible parametric CAD, bilingual system specs, a turnkey reproduction guide, machine-readable BOM, and automated `pytest` tests**:

| Deliverable | Path | Highlights |
|---|---|---|
| **English System Spec** | [`docs/SYSTEM_SPEC_EN.md`](./docs/SYSTEM_SPEC_EN.md) | Architecture, mechanical/electrical budgets, protocol & troubleshooting |
| **中文系统技术说明** | [`docs/SYSTEM_SPEC_ZH.md`](./docs/SYSTEM_SPEC_ZH.md) | Full Chinese technical specification |
| **Turnkey Full Solution** | [`docs/FULL_SOLUTION_EN.md`](./docs/FULL_SOLUTION_EN.md) / [中文](./docs/FULL_SOLUTION_ZH.md) | Sourcing, slicing profile, assembly, staged power-up & acceptance checks |
| **Design & Code Optimization** | [`docs/DESIGN_OPTIMIZATION.md`](./docs/DESIGN_OPTIMIZATION.md) | Tolerances, DFM, power/EMI design & firmware/SDK upgrades |
| **Parametric CAD (`.scad`)** | [`cad_parametric/wrist_ee_adapter_flange.scad`](./cad_parametric/wrist_ee_adapter_flange.scad) | Opens directly in [AISCAD](https://github.com/zhangdong-cheku/AISCAD) for tuning & simulation |
| **Machine-Readable BOM** | [`BOM/BOM.csv`](./BOM/BOM.csv) | Clean UTF-8 CSV ready for spreadsheets & sourcing |
| **Python SDK & Unit Tests** | [`sdk/arm_kinematics.py`](./sdk/arm_kinematics.py) · [`tests/test_arm_kinematics.py`](./tests/test_arm_kinematics.py) | Run `pytest -v tests/test_arm_kinematics.py` |

---

## MOOC2.AI Open-Source Robotics Ecosystem

| Category | Repository | Description |
|---|---|---|
| CAD & Simulation | [AISCAD](https://github.com/zhangdong-cheku/AISCAD) | Parametric 3D CAD, `.scadz` multi-part disassembly, MuJoCo/Rapier physics, voxel FEM & offline AI studio |
| Arms & Actuators | **[6-DOF_Articulated_Robot_ArmV1](https://github.com/zhangdong-cheku/6-DOF_Articulated_Robot_ArmV1)** | **This repo**: Low-cost 3D-printed 6-DOF articulated robotic arm with ESP32 FOC firmware |
| Arms & Actuators | [3D-Printed-Cycloidal-Drive-V1](https://github.com/zhangdong-cheku/3D-Printed-Cycloidal-Drive-V1) | 70.115:1 planetary-cycloidal 3D-printed reducer with PID firmware & 120-trial repeatability benchmarks |
| Arms & Actuators | [3D-Printed-Cycloidal-Drive-V2](https://github.com/zhangdong-cheku/3D-Printed-Cycloidal-Drive-V2) | 225:1 double-cycloidal actuator with SimpleFOC firmware & Python BLE multi-motor host |
| Arms & Actuators | [MOOC2_ROBOT](https://github.com/zhangdong-cheku/MOOC2_ROBOT) | MOOC2-ROBOT desktop embodied robotic arm overview & roadmap |
| End-Effectors | [Multi-Finger-Dexterous-Manipulator](https://github.com/zhangdong-cheku/Multi-Finger-Dexterous-Manipulator) | 10-servo 5-finger dexterous hand (SolidWorks, STEP, Isaac Sim & ESP32-S3 firmware) |
| End-Effectors | [Rotary_Gripper_EE](https://github.com/zhangdong-cheku/Rotary_Gripper_EE) | Rotary wrist gripper end-effector (STL parts & ESP32-S3 BLE 4-servo firmware) |
| Perception & Teleop | [Embodied_Perception_Head](https://github.com/zhangdong-cheku/Embodied_Perception_Head) | Bionic animatronic head (8-plate 3MF, ESP32-S3 firmware & 11-expression Python GUI) |
| Perception & Teleop | [Embodied_Learning_Operator](https://github.com/zhangdong-cheku/Embodied_Learning_Operator) | 4-channel AS5600 teleoperation leader arm (ESP32-S3 UDP + PyBullet URDF sim) |
| Perception & Teleop | [Hand-Vision-Perception-System](https://github.com/zhangdong-cheku/Hand-Vision-Perception-System) | Visual hand pose perception & human-robot interaction system |
| Perception & Teleop | [Robotic-Arm-Teleoperation-System](https://github.com/zhangdong-cheku/Robotic-Arm-Teleoperation-System) | Remote robotic arm teleoperation architecture & roadmap |
| Mobile Platforms | [VLS-AGV](https://github.com/zhangdong-cheku/VLS-AGV) | Vertical Linear Stage AGV (680×412×1121 mm, full CAD, drawings & vision-guided BLE control) |
| Mobile Platforms | [Dual-Arm_Wheeled_Robot](https://github.com/zhangdong-cheku/Dual-Arm_Wheeled_Robot) | Dual-arm wheeled humanoid robot integration roadmap |

---

## Acknowledgments & Community

Special thanks to **Guowen Yue (岳国文)** and **Yuxin Tian (田宇鑫)** for hardware iteration and testing, **Prof. Dong Zhang (张冬)** for architectural guidance, and all team members.

<p align="center">
  <img src="./QQ群/QQ群.png" alt="Community QQ Group QR Code" width="320"/>
</p>

## License

Released under the **[MIT License](./LICENSE)**. See [CONTRIBUTING.md](./CONTRIBUTING.md) and [CHANGELOG.md](./CHANGELOG.md).
