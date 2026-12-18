# ESP32 DengFOC 关节控制固件说明 / Joint FOC Firmware Guide

本目录包含面向 **2-FOC（ESP32）单板驱动器 + 5010-360KV 无刷电机 + AS5600 磁编码器** 的位置-速度-电流三环 FOC 闭环控制固件，支持 **串口调试** 与 **BLE 多关节无线组网控制**。

## 1. 烧录前必改参数 / Pre-Flash Configuration

| 文件 | 参数 | 说明 |
|---|---|---|
| [`Arduino_Project.ino`](./Arduino_Project.ino) | `int Motor_PP = 7;` | 电机极对数（5010 无刷电机常见为 `7` 或 `14`，请按实测电机修改） |
| [`Arduino_Project.ino`](./Arduino_Project.ino) | `setPowerSupplyVoltage(15.0);` | 直流供电电压（单位 V，建议不超过 `15.6V`） |
| [`FOC.h`](./FOC.h) | `#define GEAR_RATIO 100.0f` | 关节减速比（如使用 V2 双摆线 225:1 关节可改为 `225.0f`） |
| [`Ble_Handler.cpp`](./Ble_Handler.cpp) / [`Ble_Handler.h`](./Ble_Handler.h) | `my_device_id` / `MY_DEVICE_ID` | 每个关节烧录唯一设备 ID（如 `1`～`5`），便于 BLE 批量编队控制 |

## 2. 串口调试指令（115200 bps）/ Serial Commands

打开 Arduino 串口监视器（波特率 `115200`，换行符 `NL` 或 `CRLF`）：

| 指令 | 功能说明 |
|---|---|
| `RUN` / `MODE RUN` / `MODE=RUN` | 切换至 **运行模式**（开启三环闭环输出） |
| `STANDBY` / `MODE STANDBY` / `MODE=STANDBY` | 切换至 **待机模式**（停止驱动输出，仅刷新 AS5600 角度读数） |
| `OUT_DEG=<角度>` | 设定输出轴目标角度（度），自动按 `GEAR_RATIO` 折算电机轴目标弧度 |
| `<弧度值>` | 直接设定电机轴目标弧度（如 `3.14`） |
| `HELP` 或 `?` | 打印串口控制帮助信息 |

## 3. BLE 多关节无线控制 / BLE Multi-Joint Control

本固件采用与 [`3D-Printed-Cycloidal-Drive-V2`](https://github.com/zhangdong-cheku/3D-Printed-Cycloidal-Drive-V2) 一致的 BLE 协议（支持单机包 `0x01`、多机批量包 `0x02`、结构体配对包 `0x03` 以及模式切换 `0x20` / 角度反馈 `0x10`）。上位机可直接配合 `3D-Printed-Cycloidal-Drive-V2/程序/ble_client.py` 进行多关节联调。

## 4. 模块清单 / File Overview

- `Arduino_Project.ino`：主入口、模式切换与三环 PID 参数配置
- `FOC.h` / `FOC_Core.cpp` / `FOC_Control.cpp` / `FOC_Globals.cpp` / `FOC_PID.cpp` / `FOC_Sensor.cpp`：SVPWM、Clark/Park 变换与位置/速度/电流三环控制
- `AS5600.h` / `AS5600.cpp`：I2C 磁编码器角度读取与圈数累计
- `InlineCurrent.h` / `InlineCurrent.cpp`：相电流采样与校准
- `Ble_Handler.h` / `Ble_Handler.cpp`：ESP32 BLE 服务器与多机协议解析
- `pid.h` / `pid.cpp`、`lowpass_filter.h` / `lowpass_filter.cpp`：PID 控制器与一阶低通滤波器
