# 6-DOF 机械臂星型配电、AS5600 与 BLE 组网接线规范 / Star Power & BLE Wiring Guide

## 1. 星型配电拓扑 / Star Power Distribution (24V / 12V)

```mermaid
flowchart LR
    PSU["24V/12V 20A 开关电源"] --> ESTOP["22mm 常闭急停蘑菇头开关"]
    ESTOP --> FUSE["6路分线汇流排 (每路 10A 保险丝)"]
    FUSE --> B1["板 #1 (MY_DEVICE_ID=1, J1 底座 225:1)"]
    FUSE --> B2["板 #2 (MY_DEVICE_ID=2, J2 肩部 225:1)"]
    FUSE --> B3["板 #3 (MY_DEVICE_ID=3, J3 肘部 150:1)"]
    FUSE --> B4["板 #4 (MY_DEVICE_ID=4, J4 小臂 150:1)"]
    FUSE --> B5["板 #5 (MY_DEVICE_ID=5, J5 腕部 150:1)"]
    FUSE --> BUCK["12V→6V/5A UBEC"] --> EE["第6轴末端夹爪 ESP32-S3 (Rotary_Gripper_EE)"]
```

> **重要**：严禁将 5 块 DengFOC 驱动板以菊花链（串联过孔）供电，否则 J1/J2 大扭矩动态制动反电动势会导致末端板欠压复位；必须从分线排采用 `16~18 AWG` 硅胶线**星型独立引出**。

## 2. 单轴 DengFOC V3P + 5010 电机 + AS5600 接线表

| 模块接口 | DengFOC 引脚 | 目标器件 | 线序与注意事项 |
|---|---|---|---|
| 三相动力输出 | `M0_A / M0_B / M0_C` | 5010 无刷电机三相线 | 任意相序接入，首次 `setup()` 自动识别 `DIR` 与 `zero_electric_angle` |
| I2C 磁编码器 | `SDA=GPIO19, SCL=GPIO18, 3V3, GND` | AS5600 (I2C `0x36`) | 径向充磁磁铁距芯片表面 `0.8 ~ 1.5 mm`，双绞线长度 `< 25 cm` |
| 电流采样 | 片上低侧/相电流运放 | `CurrSense CS_M0` | 上电静止 1.5 s 内自动零漂校准，期间严禁晃动关节 |
| USB 调试 | Type-C `115200 bps` | 上位机串口终端 | 支持 `RUN` / `STANDBY` / `OUT_DEG=45.0` / `STATUS` |

## 3. 多轴固件烧录与回零规范 / Multi-Axis Flashing & Homing

1. 打开 `program/Ble_Handler.h` 修改 `#define MY_DEVICE_ID 1`（依次改为 `1..5` 分别烧录 5 块驱动板）。
2. `program/FOC.h` 中的 `getAxisGearRatio(getMyDeviceID())` 会自动为 `ID 1~2` 选择 `225.0f`、为 `ID 3~5` 选择 `150.0f`（若第 3~5 轴采用单级 `1:10` 装配，将 `#define AXIS_3_5_SINGLE_STAGE_10 1` 打开即可）。
3. **机械参考零位上电**：由于 AS5600 为电机端单圈绝对值编码器，多级减速后跨圈上电存在多圈歧义；每次上电前将机械臂置于**垂直竖直立正姿态（机械对齐刻线重合）**再闭合主电源，即可保证零位一致性误差 `≤ 0.5°`。
