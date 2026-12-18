# 设计优化与代码升级报告 / Design & Code Optimization Guide

> 适用项目：**六自由度关节式机械臂 V1 (`6-DOF_Articulated_Robot_ArmV1`)** · 开源协议：`MIT` · 参数化 CAD 兼容 **[AISCAD](https://github.com/zhangdong-cheku/AISCAD)**

---

## 一、参数化 CAD 设计优化（AISCAD / OpenSCAD 原生兼容）

- **新增参数化模型**：[`../cad_parametric/wrist_ee_adapter_flange.scad`](../cad_parametric/wrist_ee_adapter_flange.scad)
- **解决的工程痛点**：第 5 轴至第 6 自由度末端（Rotary_Gripper_EE / 灵巧手）通用参数化转接法兰（含中心穿线孔与 M3 热熔螺母沉孔）
- **English Summary**: Universal parametric wrist-to-end-effector flange bridging Joint 5 to Rotary_Gripper_EE or Dexterous Hand with center cable bore & M3 heat-set bosses

> [!TIP]
> 直接在 **[AISCAD](https://github.com/zhangdong-cheku/AISCAD)** 中打开 `.scad` 文件，即可实时拖动右侧参数滑块调节公差与尺寸、执行多零件 `.scadz` 拆解与体素 FEM 校核，并一键导出 `.STL` / `.STEP` / `.3MF` 用于 3D 打印。

---

## 二、机械结构、3D 打印 DFM 与电控设计优化（中文）

1. **关节刚度与背隙优化**：1–2 轴高载荷底座/肩关节推荐升级 **PETG-CF / PLA-CF** 并将摆线轮壁厚设为 4 圈、填充 70%–80%；装配后涂抹虎头 0# 润滑脂可将启动静摩擦降低约 30%。
2. **公差链与孔径补偿**：FDM 打印 `6809ZZ`（Ø58 mm）与 `6701ZZ`（Ø18 mm）轴承座孔建议外扩 `+0.15 mm` 过盈过渡配合，使用热熔螺母（`M3×4×5`）前孔径保持 `4.2~4.3 mm`。
3. **末端快换与内走线优化**：新增参数化 [`wrist_ee_adapter_flange.scad`](../cad_parametric/wrist_ee_adapter_flange.scad)，预留 Ø18 mm 中心穿线孔，彻底避免第 5 轴大角度旋转拉扯末端舵机线缆。
4. **电源与电磁兼容**：5 块 2-FOC 单板采用星型拓扑从主汇流排独立引出 `0.75 mm²` 红黑线并在每板电源入口并联 `470 uF / 25V` 低 ESR 电解电容，抑制电机启停反电动势干扰 AS5600 I2C 通信。

### 推荐 3D 打印与加工工艺参数
- `PLA / PETG-CF | 0.4 mm 喷嘴 | 层高 0.16 mm（摆线轮）/ 0.20 mm（壳体）| 4 层壁 | 摆线轮 70% 螺旋填充，壳体 50% | 开启精准外墙（Precise Wall）`

---

## 三、Mechanical, DFM & Electrical Optimizations (English)

1. **Stiffness & Backlash**: Print high-load Base/Shoulder (J1–J2) parts in **PETG-CF / PLA-CF** with 4 perimeters and 70–80% infill; NLGI #0 grease cuts breakaway friction by ~30%.
2. **Bearing & Insert Tolerances**: Apply `+0.15 mm` bore compensation on `6809ZZ` (58 mm) and `6701ZZ` (18 mm) pockets; size `M3×4×5` brass insert holes to `4.2–4.3 mm`.
3. **6th-DOF Adapter & Cable Routing**: Use [`wrist_ee_adapter_flange.scad`](../cad_parametric/wrist_ee_adapter_flange.scad) with an Ø18 mm center pass-through to eliminate external harness snagging.
4. **Star Power Distribution & EMI**: Wire each 2-FOC board in a star topology from a central bus with `470 uF / 25V` local decoupling caps to prevent back-EMF resets on AS5600 I2C lines.

---

## 四、代码架构与安全优化摘要 / Code Optimization Summary

### 中文
- 将 `program/Arduino_Project.ino` 中原本在 `loop()` 高频重复调用的 `configureAnglePID` / `configureVelocityPID` / `configureCurrentPID` 移至 `setup()` 一次性初始化，显著降低 FOC 电流环周期抖动与 CPU 负载。
- 新增 Python 运动学与轨迹规划库 [`sdk/arm_kinematics.py`](../sdk/arm_kinematics.py)：支持 5+1 DOF 正/逆运动学（DH 几何）、五次多项式最小加加速度轨迹插补、关节限位保护、串口 `OUT_DEG=` 格式化与多关节 BLE `targets.csv` 导出。
- 配套 5 项 `pytest` 单元测试（[`tests/test_arm_kinematics.py`](../tests/test_arm_kinematics.py)）验证 FK/IK 闭环一致性、限位截断、工作空间越界检测与轨迹端点精度。

### English
- Moved `configureAnglePID`, `configureVelocityPID`, and `configureCurrentPID` out of high-frequency `loop()` into `setup()` in `program/Arduino_Project.ino`, eliminating per-tick FOC jitter.
- Added Python kinematics & trajectory SDK [`sdk/arm_kinematics.py`](../sdk/arm_kinematics.py) with 5+1 DOF FK/IK, quintic minimum-jerk trajectory planning, joint clamping, serial `OUT_DEG=` formatting, and BLE `targets.csv` export.
- Added 5 automated `pytest` unit tests in [`tests/test_arm_kinematics.py`](../tests/test_arm_kinematics.py).

### 本地自动化测试命令 / Verification Command
```bash
pytest -v tests/test_arm_kinematics.py
```
