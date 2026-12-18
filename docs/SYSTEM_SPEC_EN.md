# 6-DOF Articulated Robot Arm V1 — System Technical Specification (English)

[中文系统说明](./SYSTEM_SPEC_ZH.md) | [Complete Turnkey Solution](./FULL_SOLUTION_EN.md) | [Design Optimization Guide](./DESIGN_OPTIMIZATION.md) | [Back to README](../README_EN.md)

---

## 1. System Scope & Architecture

**6-DOF Articulated Robot Arm V1 (`6-DOF_Articulated_Robot_ArmV1`)** is an open-source robotics module in the **MOOC2.AI · ZhangGong Garage** ecosystem (License: `MIT`).

```mermaid
flowchart TB
    MECH["Mechanical Layer<br/>SolidWorks / STEP / STL / Parametric .scad"] --> ACT["Actuation & Sensing Layer<br/>Motors / Servos / Encoders / Cameras"]
    ACT --> MCU["Embedded Firmware Layer<br/>ESP32 / ESP32-S3 / Mega2560 + Failsafes"]
    MCU <-->|"Serial / BLE / Wi-Fi UDP"| SDK["Host SDK & Testing Layer<br/>sdk/arm_kinematics.py + pytest Suite"]
    SDK --> ECO["MOOC2.AI Ecosystem<br/>AISCAD Simulation / Teleop / Full-Body Integration"]
```

## 2. Mechanical Subsystem Specification

- **Structure & Kinematics**: 5-DOF double-cycloidal arm (`d1=145 mm`, `a2=220 mm`, `a3=200 mm`, `d5=85 mm`, ~`505 mm` max reach) + 1-DOF modular wrist flange; 3D-printed PLA/PETG-CF with 120× `MR106ZZ`, 20× `6701ZZ`, and 5× `6809ZZ` bearings.
- **Parametric CAD Add-on**: [`cad_parametric/wrist_ee_adapter_flange.scad`](../cad_parametric/wrist_ee_adapter_flange.scad) (Universal parametric wrist-to-end-effector flange bridging Joint 5 to Rotary_Gripper_EE or Dexterous Hand with center cable bore & M3 heat-set bosses)
- **Fabrication Profile**: `PLA / PETG-CF | 0.4 mm 喷嘴 | 层高 0.16 mm（摆线轮）/ 0.20 mm（壳体）| 4 层壁 | 摆线轮 70% 螺旋填充，壳体 50% | 开启精准外墙（Precise Wall）`

## 3. Electrical & Power Subsystem

- **Electronics & Power Budget**: 5× `2-FOC (ESP32)` inline-current-sense boards + 5× `5010-360KV` BLDC motors + 5× `AS5600` 12-bit I2C encoders; DC bus `15.0–15.6V` (≥ `15A` peak budget, per-axis current clamp `6.5A`).
- **Grounding & Protection**: Always power high-current actuators from a dedicated DC rail sharing a single-point common GND with the microcontroller. Use a current-limited bench PSU during initial bring-up.

## 4. Communication Protocol & Software Stack

- **Protocol Specification**: Serial `115200 bps` (`RUN`, `STANDBY`, `OUT_DEG=<deg>`, `<rad>`, `HELP`); BLE binary multi-joint protocol (`0x01` single, `0x02` batch, `0x03` struct, `ANGLE_SCALE = 10.0`, compatible with `ble_client.py`).
- **Reference Python SDK**: [`sdk/arm_kinematics.py`](../sdk/arm_kinematics.py)
- **Automated Test Suite**: [`tests/test_arm_kinematics.py`](../tests/test_arm_kinematics.py) (`pytest` verified offline)

## 5. Safety Interlocks & Troubleshooting

| Symptom | Likely Cause | Corrective Action |
|---|---|---|
| MCU resets during motion | Power rail brownout or missing common GND | Use dedicated high-current PSU + bulk low-ESR capacitor on power bus |
| Mechanical binding or backlash | Printer tolerance shrinkage or missing grease | Tune clearance in `.scad` per [DESIGN_OPTIMIZATION.md](./DESIGN_OPTIMIZATION.md) and apply NLGI #0 grease |
| Serial / BLE / UDP timeout | Baud/subnet mismatch or missing 2.4GHz Wi-Fi | Verify `115200 bps` / 2.4GHz SSID; firmware & SDK include disconnect failsafes & soft limits |
