# radxa_microduck

基于 **Microduck** 的复刻版（reproduction）。整机以 **RADXA ROCK 3A** 作为上位机运行 Linux，通过 **HD-1910-C001** 总线舵机驱动关节，并使用 **Stable-Baselines3**（强化学习）配合 **MuJoCo**（物理仿真）训练与验证运动策略。

> 当前状态：主板 V0 已完成设计与打样资料，V1（32 mm × 32 mm，基于 V0 的体积优化版）已出 PCB 与 Gerber；**运动模式仍在复刻中**。

## 系统组成

| 部分 | 选型 | 说明 |
| --- | --- | --- |
| 上位机 | RADXA ROCK 3A（Linux） | 运行训练/推理程序，经 USB 与主控板通讯 |
| 主控 MCU | `CH32V203C8T6` | RISC-V 内核，负责舵机总线时序与传感器采集 |
| IMU | `LSM6DS3TR-C` | 六轴惯性测量单元（三轴加速度 + 三轴陀螺仪） |
| 执行机构 | `HD-1910-C001` | 总线舵机，由 12 V 电池独立供电 |
| 通讯总线 | 单线 UART | 半双工总线，收发共用一条信号线 |
| 强化学习 | Stable-Baselines3 | 策略训练 |
| 物理仿真 | MuJoCo | 运动学/动力学验证与策略迁移 |

## 主控板 V0

板卡尺寸 **30 mm × 60 mm**，集成 IMU 与半双工总线控制功能。

### 功能特性

- **姿态感知**：板载 `LSM6DS3TR-C`，为上位机提供三轴加速度与三轴角速度数据。
- **半双工总线控制**：以单线 UART 实现半双工总线，收发共用一条信号线。
- **供电与通讯**：USB 接口同时为 MCU 与 IMU 供电，并承担与上位机的通讯。
- **舵机供电**：DC 接口接入 12 V 电池，为舵机提供独立电源。

### 供电结构

| 接口 | 电源 | 作用 |
| --- | --- | --- |
| USB | 来自上位机 | 为 MCU、IMU 供电；与上位机通讯 |
| DC 接口 | 12 V 电池 | 为舵机供电 |

## 硬件资料

`board-V0/` 目录为 V0 版硬件资料（在 `hardware` 分支中）：

| 文件 | 说明 |
| --- | --- |
| `2D_PCB1_2026-12-01.png` | PCB 2D 图 |
| `BOM_Board1_Schematic1_2026-12-01.xlsx` | 物料清单（BOM） |
| `Gerber_PCB1_2026-12-01.zip` | Gerber 生产文件 |
| `PNG_Schematic1_2026-12-02.zip` | 原理图 PNG，含电源页与 IMU 页 |

`board-V1/` 目录为 V1 版硬件资料（基于 V0 迭代，板卡尺寸 **32 mm × 32 mm**）：

| 文件 | 说明 |
| --- | --- |
| `2D_PCB2_2026-12-16.png` | PCB 2D 图 |
| `Gerber_PCB2_2026-12-16.zip` | Gerber 生产文件 |

### V1 相对 V0 的改动

V1 在 V0 的基础上迭代，板卡尺寸由 30 mm × 60 mm 缩小到 **32 mm × 32 mm**，主要目标是压缩整板体积：电容全部换成 0402 封装、LDO 更换为 `TLV73333PDBVR`、去掉一个舵机连接端口与 MCU 复位电路、DC 接口换成卧式贴片连接器。V1 不提供 BOM 表与原理图。

## 进展

- [x] 主控板 V0 硬件设计（原理图、PCB、BOM、Gerber）
- [x] IMU 驱动与姿态解算 —— `LSM6DS3TR-C` 驱动、校准与 Mahony / Madgwick 六轴四元数解算已完成；I²C 访问约定见 [`board-V0/CODE/I2C_README.md`](https://github.com/xushuheng741/radxa_microduck/blob/hardware/board-V0/CODE/I2C_README.md)
- [ ] 舵机通讯（单线 UART 半双工总线）—— 进行中
- [ ] 运动模式复刻 —— 进行中
- [ ] 策略在实机上部署与调参

> **已知硬件问题**：`DATA` 数据线已配置上拉电阻，但实测没有被拉起来，问题仍在排查中。

## 版本

- **V0**：见 `board-V0/`，30 mm × 60 mm。
- **V1**：见 `board-V1/`，32 mm × 32 mm，基于 V0 的体积优化版本。
