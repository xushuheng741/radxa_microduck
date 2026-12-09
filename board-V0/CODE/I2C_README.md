# LSM6DS3TR-C I²C 访问约定与读写流程

面向本板（`CH32V203C8T6` + `LSM6DS3TR-C`）的主控侧 I²C 访问说明。姿态解算见同目录的 `imu_attitude.c` / `imu_attitude.h`。

## 1. 先核对 WHO_AM_I，再访问设备

上电后**不要直接把器件当成“在那里”**，先读一次 `WHO_AM_I`（寄存器 `0x0F`，只读），确认返回值是 `0x6A`：

- 返回 `0x6A` → 器件在线且型号匹配，后续读写可以继续；
- 返回其他值 → 检查地址、SA0 接法、总线上拉与供电；
- 无应答（EV6 等不到 ADDR）→ 器件未上电、地址错误或总线被拉死。

这一步是“找设备”的前置条件，也是上电自检里最便宜的一道保险。

## 2. 总线上的地址 = 7 位设备地址 + 读写位

`LSM6DS3TR-C` 的 7 位地址由 SA0 决定：SA0 接 `3.3 V` 时为 `0x6B`，接 `GND` 时为 `0x6A`。

但**总线上实际传送的是一个 8 位字节**，由 7 位地址左移一位后再补上最低位的读写位组成：

| 操作 | 7 位地址 | 左移 | 加读写位 | 线上字节 |
| --- | --- | --- | --- | --- |
| 写 | `0x6B` | `0xD6` | `+ 0` | **`0xD6`** |
| 读 | `0x6B` | `0xD6` | `+ 1` | **`0xD7`** |

如果按 SA0 接 `GND`（`0x6A`），对应就是写 `0xD4`、读 `0xD5`。代码里直接传 7 位地址即可，由标准库负责移位与拼读写位。

## 3. CH32V203C8T6 标准外设库的读写方向

`ch32v20x_i2c.h` 里的方向常量：

```c
I2C_Direction_Transmitter = 0x00   /* 写 */
I2C_Direction_Receiver    = 0x01   /* 读 */
```

与上面的读写位一致（写 0、读 1），所以 `I2C_Send7bitAddress(I2C1, 0x6B, I2C_Direction_Transmitter)` 发出的就是 `0xD6`。

## 4. 写流程（先写寄存器地址，再写数据）

```
START → 设备地址+写(0xD6) → 寄存器地址(1 字节) → 数据(1 字节) → STOP
```

```c
I2C_GenerateSTART(I2C1, ENABLE);                    /* EV5 */
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT));

I2C_Send7bitAddress(I2C1, 0x6B, I2C_Direction_Transmitter);   /* EV6 */
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED));

I2C_SendData(I2C1, reg);                            /* EV8 */
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTING));

I2C_SendData(I2C1, value);                          /* EV8_2 */
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED) == 0);

I2C_GenerateSTOP(I2C1, ENABLE);
```

## 5. 读流程（寄存器地址用“写”发，然后重复 START 转读）

```
START → 设备地址+写(0xD6) → 寄存器地址(1 字节) → 重复 START
      → 设备地址+读(0xD7) → 读 N 字节 → 主机 NACK(末字节) → STOP
```

```c
/* 阶段一：告诉器件要读哪个寄存器 */
I2C_GenerateSTART(I2C1, ENABLE);
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT));

I2C_Send7bitAddress(I2C1, 0x6B, I2C_Direction_Transmitter);
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED));

I2C_SendData(I2C1, reg);
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTING));

/* 阶段二：重复 START 转为读 */
I2C_GenerateSTART(I2C1, ENABLE);                    /* 重复 START，不要先 STOP */
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT));

I2C_Send7bitAddress(I2C1, 0x6B, I2C_Direction_Receiver);
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED));

/* 逐个字节接收：除最后一个字节外都回 ACK */
for (i = 0; i < n - 1; i++) {
    while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_RECEIVED));
    buf[i] = I2C_ReceiveData(I2C1);
}

I2C_AcknowledgeConfig(I2C1, DISABLE);               /* 末字节前回 NACK */
while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_RECEIVED));
buf[n - 1] = I2C_ReceiveData(I2C1);

I2C_GenerateSTOP(I2C1, ENABLE);
I2C_AcknowledgeConfig(I2C1, ENABLE);                /* 恢复 ACK，避免影响下一帧 */
```

## 6. 事件标志对照

| 阶段 | 事件 | 标准库标志 |
| --- | --- | --- |
| 起始条件已发出 | EV5 | `I2C_EVENT_MASTER_MODE_SELECT` |
| 地址+写已应答，进入发送态 | EV6 | `I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED` |
| 地址+读已应答，进入接收态 | EV6 | `I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED` |
| 数据寄存器空，可写下一字节 | EV8 | `I2C_EVENT_MASTER_BYTE_TRANSMITTING` |
| 字节发送完成（可发 STOP） | EV8_2 | `I2C_EVENT_MASTER_BYTE_TRANSMITTED` |
| 收到一个字节 | EV7 | `I2C_EVENT_MASTER_BYTE_RECEIVED` |

## 7. 容易踩的坑

1. **读之前必须发重复 START，而不是 STOP**。发 STOP 会释放总线，器件不会再等着你读。
2. **末字节要给 NACK**，否则器件会继续驱动数据线，主机拿不到 STOP。
3. **NACK 之后记得把 ACK 打开**，不然下一帧全部收不到应答。
4. **地址别写错一层**：传 7 位地址 `0x6B`，不要传 `0xD6`；传成 `0xD6` 会被左移成 `0x1AC`，直接无应答。
5. **别把 `WHO_AM_I` 当成写寄存器**：它是只读的，写进去无效，只能读。
6. **12 字节连读**时（加速度 + 角速度，从 `OUTX_L_G` 起 `0x22`），建议用地址自增（`IF_INC`，`CTRL3_C` 的 bit2 默认已置位），一次读完保证同一采样时刻。

## 8. 常用寄存器速查

| 寄存器 | 地址 | 说明 |
| --- | --- | --- |
| `WHO_AM_I` | `0x0F` | 只读，期望 `0x6A` |
| `CTRL3_C` | `0x12` | `IF_INC`、`BDU` 等全局配置 |
| `CTRL1_XL` | `0x10` | 加速度计量程与输出速率（ODR） |
| `CTRL2_G` | `0x11` | 陀螺仪量程与输出速率（ODR） |
| `OUT_TEMP_L` | `0x20` | 温度输出（低字节在前） |
| `OUTX_L_G` | `0x22` | 陀螺仪三轴起点（X/Y/Z 各 2 字节，低字节在前） |
| `OUTX_L_XL` | `0x28` | 加速度三轴起点（同上格式） |

寄存器含义以仓库内 `芯片数据手册/LSM6DS3TR-C_datasheet_EN.pdf` 为准；上表仅作驱动开发时的快速对照。
