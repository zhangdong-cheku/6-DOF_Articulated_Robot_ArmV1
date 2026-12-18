# 6-DOF Articulated Robot Arm V1 — Complete End-to-End Turnkey Project Solution

[中文全套方案](./FULL_SOLUTION_ZH.md) | [English System Spec](./SYSTEM_SPEC_EN.md) | [Design Optimization Guide](./DESIGN_OPTIMIZATION.md) | [Machine-Readable BOM.csv](../BOM/BOM.csv)

---

## Phase 1: BOM Sourcing & Budget

- **Estimated Hardware Budget**: 约 ¥1,150 ~ ¥1,350（不含桌面稳压电源与电烙铁）
- **Machine-Readable BOM**: [`../BOM/BOM.csv`](../BOM/BOM.csv)

| Category | Component | Specification | Qty | Ref Unit Price (CNY) | Notes |
|---|---|---|---:|---:|---|
| 电控 | 2-FOC ESP32 驱动板 | 单板含相电流采样 | 5 | ¥77 | 建议多备 1 块 |
| 动力 | 5010 无刷电机 | 360KV 标配 | 5 | ¥70 | 每关节 1 台 |
| 传感 | AS5600 磁编码器 | I2C 12-bit + 径向磁铁 | 5 | ¥6.05 | 建议多备 2 片 |
| 耗材 | 3D 打印 PLA / PETG-CF | 1 kg / 卷 | 3 | ¥58.65 | 肩/底座推荐 CF 增强 |
| 轴承 | MR106ZZ 微型轴承 | 6x10x3 mm | 120 | ¥0.45 | 输出销轴滚子 |
| 轴承 | 6701ZZ 薄壁轴承 | 12x18x4 mm | 20 | ¥1.19 | 摆线轮偏心支撑 |
| 轴承 | 6809ZZ 主轴承 | 45x58x7 mm | 5 | ¥4.00 | 主输出端支撑 |
| 紧固件 | M3 圆柱头/沉头螺钉套装 | M3x50/25/16/4/3 | 1套 | ¥35 | 详见 BOM/五自由度机械臂BOM.xlsx |
| 紧固件 | M3 热熔铜螺母 | M3x4x5 mm | 120 | ¥0.15 | 电烙铁预埋 |
| 标准件 | 平键与六角铜柱 | B型6x6x15 x5 + M4x14 x5 | 1套 | ¥43 | 轴系传动与隔离 |
| 线材润滑 | 电源线/端子线/润滑脂 | 0.75mm2 + SH1.0 5P + 虎头0# | 1套 | ¥76 | 星型配电+减摩润滑 |

---

## Phase 2: 3D Printing, Fabrication & Parametric Tuning

1. Fabricate baseline mechanical parts from the repository's `.SLDPRT` / `.STEP` / `.STL` / `.3MF` files.
2. Open [`../cad_parametric/wrist_ee_adapter_flange.scad`](../cad_parametric/wrist_ee_adapter_flange.scad) in **[AISCAD](https://github.com/zhangdong-cheku/AISCAD)** or OpenSCAD to customize clearances/dimensions for your printer and export `.STL`.
3. **Recommended Print Profile**: `PLA / PETG-CF | 0.4 mm 喷嘴 | 层高 0.16 mm（摆线轮）/ 0.20 mm（壳体）| 4 层壁 | 摆线轮 70% 螺旋填充，壳体 50% | 开启精准外墙（Precise Wall）`

---

## Phase 3: Mechanical Assembly & Lubrication

1. Press-fit brass heat-set inserts vertically at `240–260 °C` and allow full cooling before assembly.
2. Center every servo to `90°` under power **before** fastening horns; lubricate all cycloidal/gear meshes with NLGI #0 grease prior to closing housings.
3. Hand-verify full smooth range of motion with zero binding before energizing motors.

---

## Phase 4: Electrical Wiring & Staged Power-Up

- **Electrical Architecture**: 5× `2-FOC (ESP32)` inline-current-sense boards + 5× `5010-360KV` BLDC motors + 5× `AS5600` 12-bit I2C encoders; DC bus `15.0–15.6V` (≥ `15A` peak budget, per-axis current clamp `6.5A`).
- **Safe Bring-Up Sequence**:
  1. Continuity-check main power rails for shorts with power off.
  2. Power MCU over USB alone; flash firmware and verify sensor/serial telemetry.
  3. Enable a current-limited DC bench supply on the actuator bus and test each axis at low speed.

---

## Phase 5: Firmware Flashing, SDK & Automated Tests

1. Flash firmware per the main [README_EN.md](../README_EN.md), substituting your local Wi-Fi SSID/password or joint IDs.
2. Run offline automated verification tests:
   ```bash
   python -m pytest -v tests/test_arm_kinematics.py
   ```
3. Reference SDK module: [`../sdk/arm_kinematics.py`](../sdk/arm_kinematics.py)

---

## Phase 6: Commissioning & Acceptance Checklist

- [ ] 空载上电 `15.0V` 静态电流 < `0.4A`，无驱动板发烫或 I2C 报错。
- [ ] 逐轴执行 `RUN` → `OUT_DEG=30` → `OUT_DEG=0`，往复 5 次实测归零偏差 ≤ `1.5°`。
- [ ] 运行 `pytest tests/test_arm_kinematics.py` 全部通过（5/5），并验证 `targets.csv` 导出格式。
- [ ] 5 轴同步执行 `STANDBY` 时所有电机立即释放力矩且无掉电重启。
