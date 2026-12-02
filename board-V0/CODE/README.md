# CH32V203C8T6 IMU 姿态解算模块

硬件信息来自 `board-V0`：U11 为 LSM6DS3TR-C，I²C SDA 接 PB7、SCL 接 PB6，SA0 接 3.3 V，因此 7 位 I²C 地址为 `0x6B`。本模块不依赖 WCH 的 I²C 驱动；请将 `ImuLsm6ds3Bus` 中的两个回调接到工程现有的 I²C 读写函数。

## 姿态数据流程

CH32V203C8T6 持续读取 LSM6DS3TR-C 的三轴加速度和三轴角速度，用它们更新四元数 `q[0..3]`。姿态更新过程中只维护四元数，不计算欧拉角。Linux 发起读取请求时，MCU 的请求处理函数调用 `imu_attitude_get_euler()`，将当前四元数转换成 yaw、pitch、roll 后回复；Linux 收到的就是欧拉角。

当前代码提供姿态更新和按请求转换的函数，尚未实现 UART 请求/回复协议；Linux 的命令帧、MCU 回复帧格式需要在通信层确定后接入。

`imu_attitude.c` 提供两种可选的六轴四元数解算方法：

| 模式 | 优点 | 取舍 | 建议起始参数 |
| --- | --- | --- | --- |
| `IMU_ATTITUDE_MAHONY` | 四元数更新计算量较小；PI 反馈可修正 roll/pitch 的陀螺仪零偏 | 需要调参；当前没有磁航向校正 | `kp=1.0`、`ki=0.0` |
| `IMU_ATTITUDE_MADGWICK` | 使用四元数梯度校正，通常能较快收敛 | 比 Mahony 计算量大；需根据噪声和运动调整 `beta` | `beta=0.08` |

四元数按 `{q0, q1, q2, q3}` 排列，`q0` 是标量部分。正方向遵循右手定则，并假定传感器 X/Y/Z 轴与设备 X/Y/Z 轴对齐。如果传感器安装方向不同，请在调用解算器前调整六轴数据的轴顺序和正负号。首个有效加速度样本用于初始化重力方向，初始航向设为零。

LSM6DS3TR-C 没有磁力计，所以 yaw 是相对角度，启动时归零，并会随着陀螺仪零偏积累而漂移。要限制长期 yaw 漂移，需要磁力计或其他绝对航向来源。设备快速线性加速时，加速度计测到的不只是重力，roll/pitch 校正可能会暂时受影响。

## 调用示例

```c
static ImuAttitude attitude;

void imu_app_init(void)
{
    imu_attitude_init(&attitude, IMU_ATTITUDE_MAHONY);
    imu_attitude_set_gains(&attitude, 1.0f, 0.0f, 0.08f);
}

/* 传感器采样循环：每次成功读取数据后更新四元数，dt 单位为秒。 */
void imu_app_update(const ImuLsm6ds3Sample *sample, float dt)
{
    (void)imu_attitude_update(&attitude,
        sample->accel_g[0], sample->accel_g[1], sample->accel_g[2],
        sample->gyro_dps[0], sample->gyro_dps[1], sample->gyro_dps[2], dt);
}

/* 在 Linux 读取请求处理函数中调用，再将这三个角度回复给 Linux。 */
bool imu_linux_read_request(float *yaw, float *pitch, float *roll)
{
    return imu_attitude_get_euler(&attitude, yaw, pitch, roll);
}
```

请使用两次采样之间实际经过的时间。解算函数会拒绝 `dt <= 0` 或 `dt > 0.1 s` 的数据。初始化后先等待传感器稳定。建议设备静止时校准陀螺仪零速偏置，并在姿态融合前从每轴陀螺仪读数中减去对应偏置，以改善静止性能并减缓漂移。如果工具链需要，请在链接设置中加入 C 数学库。

## 开源参考

以下项目提供标准算法的参考实现或设计说明。本目录中的代码是针对本板六轴传感器编写的独立精简 C 实现。

- ST LSM6DS3TR-C 平台无关驱动：[lsm6ds3tr-c-pid](https://github.com/STMicroelectronics/lsm6ds3tr-c-pid)
- Madgwick AHRS Arduino 实现：[MadgwickAHRS](https://github.com/arduino-libraries/MadgwickAHRS)
- Mahony 滤波实现：[Mahony](https://github.com/PaulStoffregen/Mahony)
- x-io Fusion AHRS（包含 Mahony/Madgwick 相关 AHRS 设计与实践说明）：[Fusion](https://github.com/xioTechnologies/Fusion)
