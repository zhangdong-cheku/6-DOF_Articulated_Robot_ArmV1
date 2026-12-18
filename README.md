<div align="center">

# 6-DOF Articulated Robot Arm V1

**低成本开源六自由度关节式机械臂**  
5-DOF 双摆线减速器本体 + 1-DOF 模块化末端接口 · 3D 打印结构 · ESP32 DengFOC 位置/速度/电流三环闭环 · BLE 多关节无线联控

[![License: MIT](https://img.shields.io/badge/License-MIT-f59f00.svg)](./LICENSE)
[![CAD](https://img.shields.io/badge/CAD-SolidWorks%20%7C%20STEP-2563eb.svg)](#目录结构)
[![Firmware](https://img.shields.io/badge/Firmware-ESP32%20DengFOC%20%2B%20BLE-0f766e.svg)](./program/README.md)
[![Ecosystem](https://img.shields.io/badge/MOOC2.AI-张工的车库-7c3aed.svg)](https://mooc2.ai)

**简体中文** | [English](./README_EN.md)

</div>

---

<p align="center">
  <img src="./pictures/机械臂.png" alt="六自由度关节式机械臂整机外观" width="680"/>
</p>

## 项目简介

**6-DOF_Articulated_Robot_ArmV1** 是由 **墨刻具身工场 · 张工的车库 · [MOOC2.AI](https://mooc2.ai)** 开源的低成本、高扩展性六自由度关节式机械臂完整工程方案（基于 **MIT 协议** 开源）。

- **5 + 1 自由度模块化架构**：机械臂本体包含 5 个由 3D 打印双摆线减速关节驱动的旋转自由度，末端预留标准接口作为第 6 自由度，可直接拓展搭配 [`Rotary_Gripper_EE`](https://github.com/zhangdong-cheku/Rotary_Gripper_EE)（旋转夹爪）或 [`Multi-Finger-Dexterous-Manipulator`](https://github.com/zhangdong-cheku/Multi-Finger-Dexterous-Manipulator)（多指灵巧手）。
- **低成本 3D 打印 + 开源 FOC 闭环控制**：单关节采用 **5010-360KV 无刷电机 + 2-FOC（ESP32）电流环单板 + AS5600 磁编码器**，配合双摆线齿轮减速结构，实现高精度、低背隙、可 BLE 无线编队联动的具身机械臂教学与科研原型平台。

<p align="center">
  <img src="./pictures/机械臂.gif" alt="六自由度关节式机械臂动态运动演示" width="680"/>
</p>

---

<!-- AISCAD_SECTION_START -->
## ⚡ AISCAD 参数化 CAD (`.scadz`) 与物理运动仿真 (v1.3.0)

> **专用打开与物理仿真软件**：本仓库所有参数化 CAD 资产及整机多体运动机构均已提供原生 **`.scadz`** 工程包，需使用 **[AISCAD (v0.2.1+)](https://github.com/zhangdong-cheku/AISCAD)** 打开、调参拆解并运行刚体物理仿真（已通过 Manifold 几何编译与 `Rapier3D` `18` 刚体节点动态仿真测试）。

<p align="center">
  <img src="./aiscad/arm_6dof_v1_aiscad_sim.gif" alt="6-DOF_Articulated_Robot_ArmV1 AISCAD 物理运动仿真动画" width="680"/>
</p>

| `.scadz` 资产路径 | 类型 | 打开与测试说明 |
|---|---|---|
| **[`aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz`](./aiscad/Arm_6DOF_V1_AISCAD_Sim.scadz)** | **⚡ 多部件物理运动仿真总装包** (`assembly` + `sim.rigid`) | 用 **[AISCAD](https://github.com/zhangdong-cheku/AISCAD)** 打开后点击右侧 **「▶ 启动物理仿真」** 即可复现上方 GIF 运动（详细说明见 [`aiscad/README.md`](./aiscad/README.md)） |
| [`aiscad/wrist_ee_adapter_flange.scadz`](./aiscad/wrist_ee_adapter_flange.scadz) | 参数化零件/套件 `.scadz`（内置 `preview.stl`） | AISCAD 打开调参并一键导出 STL 3D 打印 |
| [`cad_parametric/wrist_ee_adapter_flange.scadz`](./cad_parametric/wrist_ee_adapter_flange.scadz) | 参数化零件/套件 `.scadz`（内置 `preview.stl`） | AISCAD 打开调参并一键导出 STL 3D 打印 |

### v1.3.0 工程升级要点
- 基于 SolidWorks 总装 URDF 实测变换矩阵回填 `sdk/arm_kinematics.py` 连杆几何（`d1=78, a2=219, a3=145, d5=68 mm`），并新增 [`urdf/arm_6dof_v1.urdf`](./urdf/arm_6dof_v1.urdf)。
- 在 `program/FOC.h` 中增加按 `MY_DEVICE_ID (1..5)` 自动选择摆线减速比（`J1/J2=225.0f`，`J3~J5=150.0f` 或可选单级 `10.0f`），并补充星型配电与接线手册 [`docs/WIRING_DIAGRAM.md`](./docs/WIRING_DIAGRAM.md)。
- 导出可直接切片打印的 [`cad_parametric/stl/wrist_ee_adapter_flange.stl`](./cad_parametric/stl/wrist_ee_adapter_flange.stl)，并在 GitHub Actions 中新增 `arduino-cli` ESP32 固件编译 CI。

---
<!-- AISCAD_SECTION_END -->

## 核心特性

- **完整全套 CAD 开源**：包含第 1 至第 5 自由度全部 SolidWorks 零件（`.SLDPRT`）、通用交换格式（`.STEP`）及总装配体 [`机械臂五自由度装配体.SLDASM`](./装配体/机械臂五自由度装配体.SLDASM)。
- **位置-速度-电流三环 FOC 闭环**：内置基于 ESP32 的完整 FOC 驱动源码（SVPWM、Clark/Park 变换、相电流采样、AS5600 角度读取、PID 三环级联），支持 `RUN` / `STANDBY` 安全待机切换与 `OUT_DEG=<角度>` 串口直控。
- **BLE 多关节无线组网**：每关节配置唯一 `MY_DEVICE_ID`，支持单机控制包（`0x01`）、多机批量包（`0x02`）和结构体配对包（`0x03`），可配合 [`3D-Printed-Cycloidal-Drive-V2`](https://github.com/zhangdong-cheku/3D-Printed-Cycloidal-Drive-V2) 的 Python `ble_client.py` 同步驱动 5 轴联动。
- **配套遥操作与仿真生态**：可与 [`Embodied_Learning_Operator`](https://github.com/zhangdong-cheku/Embodied_Learning_Operator) 遥操作操控器及 [`AISCAD`](https://github.com/zhangdong-cheku/AISCAD) 参数化建模仿真工作台无缝协同。

---

## 目录结构

```text
6-DOF_Articulated_Robot_ArmV1/
├── 1.第一自由度/               # 第 1 自由度关节 SolidWorks 零件与 STEP 模型
├── 2.第二自由度/               # 第 2 自由度关节 SolidWorks 零件与 STEP 模型
├── 3.第三自由度/               # 第 3 自由度关节 SolidWorks 零件与 STEP 模型
├── 4.第四自由度/               # 第 4 自由度关节 SolidWorks 零件与 STEP 模型
├── 5.第五自由度/               # 第 5 自由度关节 SolidWorks 零件与 STEP 模型
├── 补充/                       # 补充电机的支架、肘关节连接件及通用输出轴零件 (.SLDPRT / .STEP)
├── 装配体/
│   └── 机械臂五自由度装配体.SLDASM  # 五自由度本体总装（请保持目录相对路径不变以正确加载引用）
├── BOM/
│   └── 五自由度机械臂BOM.xlsx       # 含采购参考链接的完整物料表
├── program/                    # ESP32 2-FOC + AS5600 + BLE 三环闭环控制固件
│   ├── Arduino_Project.ino     # 主程序入口（三环 PID 与串口/BLE 调度）
│   ├── FOC.h / FOC_*.cpp       # FOC 核心算法、传感器与三环控制实现
│   ├── Ble_Handler.h / .cpp    # BLE 多关节协议通信处理
│   ├── AS5600.* / InlineCurrent.* / pid.* / lowpass_filter.*
│   └── README.md               # 烧录配置与串口/BLE 指令手册
├── pictures/                   # 整机外观图与运动演示 GIF
├── QQ群/                       # 开源社区交流群二维码
├── CHANGELOG.md                # 更新日志
├── CONTRIBUTING.md             # 贡献指南
└── LICENSE                     # MIT 开源许可证
```

---

## 硬件物料清单（BOM 摘要）

> 完整含采购参考链接的 Excel 表格请参阅 [`BOM/五自由度机械臂BOM.xlsx`](./BOM/五自由度机械臂BOM.xlsx)。

| 类别 | 名称 | 规格型号 | 参考数量 | 备注 |
|---|---|---|---:|---|
| 电控驱动 | FOC 控制板 | 2-FOC 单板（ESP32，含相电流传感器） | 5 | 建议多备 1 块以防调试损坏 |
| 动力电机 | 无刷电机 | 5010-360KV 标配 | 5 | 每关节 1 台 |
| 位置传感 | 磁编码器 | AS5600（配径向磁铁） | 5 | 建议多备 1~2 片 |
| 3D 打印 | PLA 耗材 | 银色等（1 kg / 卷） | 3 卷 | 颜色决定机械臂外观 |
| 精密轴承 | 微型深沟球轴承 | `MR106ZZ`（6×10×3 mm） | 120 | 摆线输出销轴滚子 |
| 精密轴承 | 薄壁深沟球轴承 | `6701ZZ`（12×18×4 mm） | 20 | 摆线轮偏心支撑 |
| 精密轴承 | 大口径薄壁轴承 | `6809ZZ`（45×58×7 mm） | 5 | 关节主输出端支撑 |
| 紧固件 | 圆柱头内六角螺钉 | M3×50 / M3×25 / M3×16 / M3×3 | 各 10~30 | 详见 Excel BOM |
| 紧固件 | 沉头螺钉 & 螺母 | M3×4 沉头 ×20、M3 热熔螺母 ×120、M3 螺母 ×30 | 若干 | 热熔螺母规格 `M3×4×5` |
| 机械标准件 | 平键 & 铜柱 | B 型平键 6×6×15 ×5、六角铜柱 4×14 ×5 | 各 5 | 传动配合与隔撑 |
| 线材润滑 | 电源线 / 端子线 / 润滑脂 | 0.75 mm² 红黑双芯线、SH1.0 5P 线、虎头 0# 润滑脂 | 1 套 | 装配完成务必涂抹低黏度润滑脂 |
| 推荐工具 | 电源与电烙铁 | 可调直流稳压电源（建议 ≤ 15.6V）、恒温电烙铁 | 1 套 | 用于压装热熔螺母与联调供电 |

---

## 快速开始

### 1. 获取模型与 3D 打印
1. 克隆本仓库并在 SolidWorks 中打开 [`装配体/机械臂五自由度装配体.SLDASM`](./装配体/机械臂五自由度装配体.SLDASM) 查看各轴装配关系（**请勿单独移动或重命名 `.SLDPRT` 文件**，以免装配引用丢失）。
2. 将各自由度零件导出为 `.STEP` 或直接使用现有 `.STEP` 文件导入切片软件（推荐 Bambu Studio / OrcaSlicer，PLA 耗材，摆线轮建议 70% 填充）。
3. 装配每个摆线关节后，在齿面与销轴处均匀涂抹 **虎头 0# 润滑脂** 以降低摩擦并减少背隙。

### 2. 固件配置与烧录
详细固件参数、串口指令与 BLE 协议请参阅 **[`program/README.md`](./program/README.md)**：
1. 使用 Arduino IDE 打开 [`program/Arduino_Project.ino`](./program/Arduino_Project.ino)（开发板选择对应 ESP32 型号）。
2. 按实际硬件核对以下 4 处参数后编译上传：
   - `Arduino_Project.ino`：`Motor_PP`（电机极对数，默认 `7`）、`setPowerSupplyVoltage(15.0)`（供电电压，建议 ≤ `15.6V`）。
   - `FOC.h`：`getAxisGearRatio(getMyDeviceID())`（`J1/J2=225.0f`，`J3~J5=150.0f` 或通过 `AXIS_3_5_SINGLE_STAGE_10=1` 切为 `10.0f`）。
   - `Ble_Handler.cpp` / `Ble_Handler.h`：为 5 个关节分别设置唯一 `MY_DEVICE_ID`（如 `1`～`5`）。
3. 打开串口监视器（`115200 bps`），发送 `RUN` 进入闭环模式，发送 `OUT_DEG=30` 测试输出轴精准转角，发送 `STANDBY` 安全卸载。

---

## 完整项目全套方案与工程文档

本项目已配备 **代码优化、参数化设计优化（兼容 AISCAD）、中英文系统规格说明书、全套复刻方案与自动化单元测试**：

| 交付模块 | 路径 | 说明 |
|---|---|---|
| **中文系统技术说明** | [`docs/SYSTEM_SPEC_ZH.md`](./docs/SYSTEM_SPEC_ZH.md) | 总体架构、机械/电气供电规范、通信协议帧格式与故障排查 |
| **English System Spec** | [`docs/SYSTEM_SPEC_EN.md`](./docs/SYSTEM_SPEC_EN.md) | Full English architecture, power budget, protocol & safety spec |
| **完整项目全套方案** | [`docs/FULL_SOLUTION_ZH.md`](./docs/FULL_SOLUTION_ZH.md) / [English](./docs/FULL_SOLUTION_EN.md) | 采购预算、打印工艺、分步装配、分级上电与整机验收清单 |
| **设计与代码优化报告** | [`docs/DESIGN_OPTIMIZATION.md`](./docs/DESIGN_OPTIMIZATION.md) | 公差补偿、DFM、散热配电与固件/软件优化详解 |
| **参数化 CAD 模型** | [`cad_parametric/wrist_ee_adapter_flange.scad`](./cad_parametric/wrist_ee_adapter_flange.scad) | 可在 [AISCAD](https://github.com/zhangdong-cheku/AISCAD) 中直接调参仿真与导出 STL |
| **机读物料清单** | [`BOM/BOM.csv`](./BOM/BOM.csv) | UTF-8 BOM 格式，Excel 直接打开无乱码 |
| **Python SDK 与单测** | [`sdk/arm_kinematics.py`](./sdk/arm_kinematics.py) · [`tests/test_arm_kinematics.py`](./tests/test_arm_kinematics.py) | 运行 `pytest -v tests/test_arm_kinematics.py` 一键验收 |

---

## MOOC2.AI · 墨刻具身工场开源生态

| 类别 | 开源仓库 | 简介 |
|---|---|---|
| 参数化 CAD & 仿真 | [AISCAD](https://github.com/zhangdong-cheku/AISCAD) | 开源参数化 3D CAD、`.scadz` 多零件拆装、MuJoCo/Rapier 物理仿真、FEM 与离线 AI 建模工作台 |
| 机械臂与关节 | **[6-DOF_Articulated_Robot_ArmV1](https://github.com/zhangdong-cheku/6-DOF_Articulated_Robot_ArmV1)** | **本项目**：低成本 3D 打印六自由度关节式机械臂（含 ESP32 FOC 固件） |
| 机械臂与关节 | [3D-Printed-Cycloidal-Drive-V1](https://github.com/zhangdong-cheku/3D-Printed-Cycloidal-Drive-V1) | 70.115:1 3D 打印行星摆线复合减速机（含闭环固件与 120 组精度实测数据） |
| 机械臂与关节 | [3D-Printed-Cycloidal-Drive-V2](https://github.com/zhangdong-cheku/3D-Printed-Cycloidal-Drive-V2) | 225:1 双摆线关节执行器（含 SimpleFOC 固件与 Python BLE 多机上位机） |
| 机械臂与关节 | [MOOC2_ROBOT](https://github.com/zhangdong-cheku/MOOC2_ROBOT) | 木克兔桌面具身机械臂方案与生态入口 |
| 末端执行器 | [Multi-Finger-Dexterous-Manipulator](https://github.com/zhangdong-cheku/Multi-Finger-Dexterous-Manipulator) | 10 舵机五指多自由度灵巧手（含 SolidWorks / STEP / Isaac Sim 与 ESP32-S3 固件） |
| 末端执行器 | [Rotary_Gripper_EE](https://github.com/zhangdong-cheku/Rotary_Gripper_EE) | 旋转手腕开合夹爪末端执行器（含 STL 与 ESP32-S3 BLE 四舵机控制） |
| 感知与遥操作 | [Embodied_Perception_Head](https://github.com/zhangdong-cheku/Embodied_Perception_Head) | 仿生多舵机具身感知头（8 盘 3MF、ESP32-S3 固件与 11 套表情 GUI） |
| 感知与遥操作 | [Embodied_Learning_Operator](https://github.com/zhangdong-cheku/Embodied_Learning_Operator) | 4 路 AS5600 具身学习操控器（ESP32-S3 UDP + PyBullet URDF 遥操作） |
| 感知与遥操作 | [Hand-Vision-Perception-System](https://github.com/zhangdong-cheku/Hand-Vision-Perception-System) | 手部视觉姿态感知与人机交互系统 |
| 感知与遥操作 | [Robotic-Arm-Teleoperation-System](https://github.com/zhangdong-cheku/Robotic-Arm-Teleoperation-System) | 机械臂远程遥操作系统架构与接口规划 |
| 移动与整机平台 | [VLS-AGV](https://github.com/zhangdong-cheku/VLS-AGV) | 垂直滑台自主机器人小车（680×412×1121 mm，全套 CAD、工程图与视觉巡线 BLE 控车） |
| 移动与整机平台 | [Dual-Arm_Wheeled_Robot](https://github.com/zhangdong-cheku/Dual-Arm_Wheeled_Robot) | 双臂轮式具身机器人整机集成路线图 |

---

## 致谢与社区

感谢项目组成员 **岳国文**、**田宇鑫** 在项目迭代、机械结构与数据处理中做出的贡献，感谢 **张冬老师** 在项目方案上的精准指导，也感谢项目组其他成员的通力协作。

欢迎扫码加入 **张工的车库 / MOOC2.AI** 技术交流群，与更多机器人开发者一起交流复刻经验：

<p align="center">
  <img src="./QQ群/QQ群.png" alt="开源社区交流 QQ 群二维码" width="320"/>
</p>

## 开源协议

本项目基于 **[MIT License](./LICENSE)** 开源。详情请参阅 [CONTRIBUTING.md](./CONTRIBUTING.md) 与 [CHANGELOG.md](./CHANGELOG.md)。
