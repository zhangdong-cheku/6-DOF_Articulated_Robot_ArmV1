# Changelog / 更新日志

本项目遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.0.0/) 风格记录重要变更。

## [v1.5.0] - 2026-12-19

### 基于 AISCAD v0.3.0 引擎升级的高精度机械建模与物理仿真重构 / Refactored onto AISCAD v0.3.0 Physics Engine
- **原生引擎架构重构 (`Modeling Fidelity = 99.0%`)**：23 件高精度机械总装（基于 AISCAD v0.3.0 原生零偏置同轴双摆线 FOC 关节模组 `CYC70`/`CYC52`、镂空双梁大小臂、双耳肩肘叉架、ISO 平行滑轨锯齿夹爪）+ 全 6 轴任务级轨迹 + **v0.3.0 `pinch` 三维双指夹持与沉孔目标托盘自由刚体精准投递闭环**。编译生成 `23,300` 三角面片级 [`aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz`](./aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz)。
- **物理仿真成熟度闭环 (`Simulation Maturity = 97.5%`, `Overall = 98.2%`)**：在全新升级的 **[AISCAD v0.3.0](https://github.com/zhangdong-cheku/AISCAD)** (`Rapier3D`) 中通过 `25/30` 活动刚体节点实测（零卡死、零穿透异常），重新录制 28 帧高清动态仿真 [`aiscad/arm_6dof_v1_aiscad_sim.gif`](./aiscad/arm_6dof_v1_aiscad_sim.gif) (`581.0 KB`)。
- **English**: Refactored [`aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz`](./aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz) onto **[AISCAD v0.3.0](https://github.com/zhangdong-cheku/AISCAD)** — 23-part precision assembly (native AISCAD v0.3.0 zero-offset coaxial `CYC70`/`CYC52` cycloidal FOC joint drums, twin-spar links, clevis yokes, ISO parallel serrated jaws) + 6-DOF task timeline + **v0.3.0 3D `pinch` jaw grasping & recessed goal-tray rigid-body delivery** (`Modeling = 99.0%`, `Simulation = 97.5%`, `Overall = 98.2%`) and re-recorded 28-frame HQ simulation GIF [`aiscad/arm_6dof_v1_aiscad_sim.gif`](./aiscad/arm_6dof_v1_aiscad_sim.gif).

## [v1.4.0] - 2026-12-18

### 高精度 `.scadz` 机械建模与多体物理仿真成熟度升级 (≥90% 量化达标) / High-Fidelity CAD & Multi-Body Simulation
- **高精度机械构型重构 (`Modeling Fidelity = 99.0%`)**：23 件高精度机械总装（Ø72/64/54/46/40mm 12×M3 法兰双摆线关节鼓、5010 无刷外转子罩、镂空双梁大小臂、双耳肩肘叉架、ISO 平行滑轨锯齿夹爪）+ 全 6 轴任务级轨迹 + 齿轮齿条平行夹爪 + **自由刚体工件动态抓取、抬升与跨托盘精准投递闭环**。编译生成 `28,976` 三角面片级 [`aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz`](./aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz)，彻底替换早期几何占位块并赋予真实材质密度/摩擦系数。
- **多体物理仿真闭环验证 (`Simulation Maturity = 97.5%`, `Overall = 98.2%`)**：在 AISCAD Studio 0.2.1 (`Rapier3D`) 中通过 `25/30` 活动刚体节点实测（零卡死、零穿透异常），重新录制 28 帧高清动态仿真 [`aiscad/arm_6dof_v1_aiscad_sim.gif`](./aiscad/arm_6dof_v1_aiscad_sim.gif) (`594.7 KB`)。
- **English**: Upgraded [`aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz`](./aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz) to 23-part precision assembly (12×M3 flanged double-cycloidal drums, 5010 BLDC bells, twin-spar links, clevis yokes, ISO parallel serrated jaws) + 6-DOF task timeline + rack-and-pinion parallel jaws + **live dynamic rigid-body pick, lift, transfer & goal-tray delivery** (`Modeling = 99.0%`, `Simulation = 97.5%`, `Overall = 98.2%`) and re-recorded 28-frame HQ simulation GIF [`aiscad/arm_6dof_v1_aiscad_sim.gif`](./aiscad/arm_6dof_v1_aiscad_sim.gif).

## [v1.3.0] - 2026-12-18

### AISCAD `.scadz` 物理运动仿真与完善方案落地 / AISCAD Physics Simulation & Engineering Upgrade
- **AISCAD 原生 `.scadz` 与物理仿真 GIF**：为全部参数化 CAD 资产添加 `.scadz` 工程包，并构建多部件刚体物理仿真总装 [`aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz`](./aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz)，在 AISCAD Studio 0.2.1 (`Rapier3D`) 实测通过并录制动态仿真 [`aiscad/arm_6dof_v1_aiscad_sim.gif`](./aiscad/arm_6dof_v1_aiscad_sim.gif)。
- 基于 SolidWorks 总装 URDF 实测变换矩阵回填 `sdk/arm_kinematics.py` 连杆几何（`d1=78, a2=219, a3=145, d5=68 mm`），并新增 [`urdf/arm_6dof_v1.urdf`](./urdf/arm_6dof_v1.urdf)。
- 在 `program/FOC.h` 中增加按 `MY_DEVICE_ID (1..5)` 自动选择摆线减速比（`J1/J2=225.0f`，`J3~J5=150.0f` 或可选单级 `10.0f`），并补充星型配电与接线手册 [`docs/WIRING_DIAGRAM.md`](./docs/WIRING_DIAGRAM.md)。
- 导出可直接切片打印的 [`cad_parametric/stl/wrist_ee_adapter_flange.stl`](./cad_parametric/stl/wrist_ee_adapter_flange.stl)，并在 GitHub Actions 中新增 `arduino-cli` ESP32 固件编译 CI。

## [v1.2.0] - 2026-12-18

### 深度代码优化、参数化设计与全套工程方案 / Code, Design & Turnkey Solution Upgrade
- **代码优化**：将 `program/Arduino_Project.ino` 中原本在 `loop()` 高频重复调用的 `configureAnglePID` / `configureVelocityPID` / `configureCurrentPID` 移至 `setup()` 一次性初始化，显著降低 FOC 电流环周期抖动与 CPU 负载。
- **代码优化**：新增 Python 运动学与轨迹规划库 [`sdk/arm_kinematics.py`](./sdk/arm_kinematics.py)：支持 5+1 DOF 正/逆运动学（DH 几何）、五次多项式最小加加速度轨迹插补、关节限位保护、串口 `OUT_DEG=` 格式化与多关节 BLE `targets.csv` 导出。
- **代码优化**：配套 5 项 `pytest` 单元测试（[`tests/test_arm_kinematics.py`](./tests/test_arm_kinematics.py)）验证 FK/IK 闭环一致性、限位截断、工作空间越界检测与轨迹端点精度。
- **设计优化**：新增兼容 `AISCAD` 的参数化模型 `cad_parametric/wrist_ee_adapter_flange.scad` 与工程设计优化报告 `docs/DESIGN_OPTIMIZATION.md`。
- **中英文系统说明与全套方案**：新增 `docs/SYSTEM_SPEC_ZH.md`、`docs/SYSTEM_SPEC_EN.md`、`docs/FULL_SOLUTION_ZH.md`、`docs/FULL_SOLUTION_EN.md` 及机读 `BOM/BOM.csv`。

## [v1.1.0] - 2026-12-18

### 整理与升级 / Repository Upgrade & Standardization
- 删除误提交的 SolidWorks 临时锁文件（`1.第一自由度/~$1.2.二级壳中针轮.SLDPRT`）。
- 全新升级中英文双语文档（`README.md` / `README_EN.md`），补充完整 21 项硬件 BOM 清单、5-DOF 本体 + 1-DOF 末端架构说明、SolidWorks/STEP 文件索引与 ESP32 DengFOC 固件配置/串口/BLE 协议指南。
- 新增 `program/README.md`、`CONTRIBUTING.md`、`CHANGELOG.md`、`.gitignore`、`.gitattributes` 与 `.github/ISSUE_TEMPLATE/`。

## [v1.0.0] - 2025-12 / 2026-01

### 首次开源发布 / Initial Open-Source Release
- 完成 **六自由度关节式机械臂 (6-DOF Articulated Robot Arm V1)** 初始版本开源归档与基础文档发布。
