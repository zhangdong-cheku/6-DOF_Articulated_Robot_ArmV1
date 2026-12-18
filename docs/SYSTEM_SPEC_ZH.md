# 六自由度关节式机械臂 V1 — 系统技术规格说明书（中文）

[English System Specification](./SYSTEM_SPEC_EN.md) | [完整项目全套方案](./FULL_SOLUTION_ZH.md) | [设计优化指南](./DESIGN_OPTIMIZATION.md) | [返回主页](../README.md)

---

## 1. 系统定位与总体架构

**六自由度关节式机械臂 V1 (`6-DOF_Articulated_Robot_ArmV1`)** 是 **MOOC2.AI · 墨刻具身工场 · 张工的车库** 开源具身机器人硬件与软件生态的核心组成模块（开源协议：`MIT`）。

```mermaid
flowchart TB
    MECH["机械与结构层<br/>SolidWorks / STEP / STL / 参数化 .scad"] --> ACT["执行与传感层<br/>电机 / 舵机 / 编码器 / 视觉模组"]
    ACT --> MCU["嵌入式控制层<br/>ESP32 / ESP32-S3 / Mega2560 闭环与安全保护"]
    MCU <-->|"串口 / BLE / Wi-Fi UDP"| SDK["上位机与 SDK 层<br/>sdk/arm_kinematics.py + pytest 测试套件"]
    SDK --> ECO["MOOC2.AI 具身生态<br/>AISCAD 仿真 / 遥操作 / 整机集成"]
```

## 2. 机械子系统规范

- **结构与运动学参数**：5 自由度双摆线关节本体（连杆 nominal `d1=145 mm`, `a2=220 mm`, `a3=200 mm`, `d5=85 mm`，最大臂展约 `505 mm`）+ 1 自由度开放末端接口；全 3D 打印 PLA/PETG-CF 结构，配合 `MR106ZZ` ×120、`6701ZZ` ×20、`6809ZZ` ×5 精密轴承。
- **参数化设计优化件**：[`cad_parametric/wrist_ee_adapter_flange.scad`](../cad_parametric/wrist_ee_adapter_flange.scad)（第 5 轴至第 6 自由度末端（Rotary_Gripper_EE / 灵巧手）通用参数化转接法兰（含中心穿线孔与 M3 热熔螺母沉孔））
- **制造与切片工艺**：PLA / PETG-CF | 0.4 mm 喷嘴 | 层高 0.16 mm（摆线轮）/ 0.20 mm（壳体）| 4 层壁 | 摆线轮 70% 螺旋填充，壳体 50% | 开启精准外墙（Precise Wall）

## 3. 电气与供电系统规范

- **核心电控与配电**：5× `2-FOC (ESP32)` 含相电流采样驱动板 + 5× `5010-360KV` 无刷电机 + 5× `AS5600` 12 位 I2C 磁编码器；集中直流母线 `15.0V~15.6V`（峰值电流预算 ≥ `15A`，推荐 30V/20A 限流稳压电源，每轴单环电流限幅 `6.5A`）。
- **共地与保护规范**：所有执行器动力电源（5V/12V/15V/24V）均须独立供电并与主控逻辑地单点共地；调试阶段优先使用带过流限流保护的直流稳压电源。

## 4. 通信协议与软件栈规范

- **通信协议**：串口 `115200 bps`（`RUN` / `STANDBY` / `OUT_DEG=<角度>` / `<弧度>` / `HELP`）；BLE 多关节二进制协议（单机 `0x01`、多机批量 `0x02`、结构体 `0x03`，`ANGLE_SCALE = 10.0`，兼容 `3D-Printed-Cycloidal-Drive-V2/程序/ble_client.py`）。
- **核心 Python SDK**：[`sdk/arm_kinematics.py`](../sdk/arm_kinematics.py)
- **自动化验证套件**：[`tests/test_arm_kinematics.py`](../tests/test_arm_kinematics.py)（通过 `pytest` 离线验证核心算法、协议编解码与安全限幅逻辑）

## 5. 安全联锁与故障排查

| 故障现象 | 常见原因 | 排查与解决措施 |
|---|---|---|
| 上电无响应或频繁复位 | 动力电源压降过大或未共地 | 检查独立供电电流裕量并在电源入口并联大容量低 ESR 滤波电容 |
| 机构卡滞、异响或背隙偏大 | 3D 打印孔径收缩、未涂润滑脂或偏心组装 | 按 [设计优化指南](./DESIGN_OPTIMIZATION.md) 调整 `.scad` 间隙并涂抹虎头 0# 润滑脂 |
| 无线/串口断连或误动作 | 波特率不匹配、Wi-Fi 非 2.4GHz 或未设安全限位 | 核对 115200 bps / 2.4GHz 网络；固件与 SDK 均已内置断连保护与软限位 |
