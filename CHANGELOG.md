# Changelog / 更新日志

本项目遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.0.0/) 风格记录重要变更。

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
