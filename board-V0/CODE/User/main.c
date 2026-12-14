#include "debug.h"
#include "imu_attitude.h"
#include "I2C.h"

#define IMU_LSM6DS3_ADDR 0x6B
#define SIZE 12
#define IMU_CALIBRATION_SAMPLES 208u /* 104 Hz 下约 2 秒静止采样 */
#define IMU_CALIBRATION_ATTEMPTS 1200u

/* 当前量程对应的换算比例：加速度 ±4 g，陀螺仪 ±500 dps。 */
#define IMU_ACCEL_LSB_PER_G 8192.0f
#define IMU_GYRO_DPS_PER_LSB 0.0175f
#define IMU_SAMPLE_DT_SECONDS (1.0f / 104.0f)

/* IMU 姿态状态对象。 */
static ImuAttitude IMU;
u8 LSM6DS3TR_INIT(void);

/* 芯片低字节在前，原始值按有符号 16 位补码解释。 */
static int16_t IMU_Raw(const u8 *data)
{
    u16 value = (u16)data[0] | ((u16)data[1] << 8);
    return (int16_t)((value & 0x8000u) ? (int32_t)value - 65536 : value);
}

/* 读取一帧并转换为物理量；校准和正常运行使用同一轴顺序。 */
static u8 IMU_Read_Physical(float *ax_g, float *ay_g, float *az_g,
                            float *gx_dps, float *gy_dps, float *gz_dps,
                            u8 *raw_data)
{
    u8 status;
    u8 data[SIZE];
    if (Host_Receive_Data(0x1E, &status, 1) != 0 ||
        (status & 0x03u) != 0x03u) return 0;
    if (Host_Receive_Data(0x22, data, SIZE) != 0) return 0;
    if (raw_data != 0) {
        u8 index;
        for (index = 0; index < SIZE; ++index) raw_data[index] = data[index];
    }
    *gx_dps = IMU_Raw(&data[0]) * IMU_GYRO_DPS_PER_LSB;
    *gy_dps = IMU_Raw(&data[2]) * IMU_GYRO_DPS_PER_LSB;
    *gz_dps = IMU_Raw(&data[4]) * IMU_GYRO_DPS_PER_LSB;
    *ax_g = IMU_Raw(&data[6]) / IMU_ACCEL_LSB_PER_G;
    *ay_g = IMU_Raw(&data[8]) / IMU_ACCEL_LSB_PER_G;
    *az_g = IMU_Raw(&data[10]) / IMU_ACCEL_LSB_PER_G;
    return 1;
}

/* 上电保持板子静止约 2 秒，估计陀螺仪零偏和平均重力方向。 */
static u8 IMU_Calibrate(void)
{
    u16 samples = 0, attempts = 0;
    float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    float ax, ay, az, gx, gy, gz;
    float ax_avg, ay_avg, az_avg, acc_norm_sq;

    printf("Keep IMU still: calibrating...\r\n");
    while (samples < IMU_CALIBRATION_SAMPLES && attempts < IMU_CALIBRATION_ATTEMPTS) {
        ++attempts;
        if (IMU_Read_Physical(&ax, &ay, &az, &gx, &gy, &gz, 0)) {
            sum_ax += ax; sum_ay += ay; sum_az += az;
            sum_gx += gx; sum_gy += gy; sum_gz += gz;
            ++samples;
        }
        Delay_Ms(10);
    }
    if (samples < IMU_CALIBRATION_SAMPLES) return 0;
    ax_avg = sum_ax / (float)samples;
    ay_avg = sum_ay / (float)samples;
    az_avg = sum_az / (float)samples;
    acc_norm_sq = ax_avg * ax_avg + ay_avg * ay_avg + az_avg * az_avg;
    if (acc_norm_sq < 0.64f || acc_norm_sq > 1.44f) return 0;

    imu_attitude_set_calibration(&IMU,
                                 sum_gx / (float)samples,
                                 sum_gy / (float)samples,
                                 sum_gz / (float)samples,
                                 ax_avg, ay_avg, az_avg);
    /* 用平均重力方向初始化四元数，而不是使用单个抖动样本。 */
    if (!imu_attitude_update(&IMU, ax_avg, ay_avg, az_avg,
                             0.0f, 0.0f, 0.0f, IMU_SAMPLE_DT_SECONDS)) return 0;
    imu_attitude_get_euler(IMU.q, &IMU);
    printf("Calibration OK: gyro bias(mdps)=%ld,%ld,%ld\r\n",
           (long)(sum_gx * 1000.0f / (float)samples),
           (long)(sum_gy * 1000.0f / (float)samples),
           (long)(sum_gz * 1000.0f / (float)samples));
    return 1;
}

int main(void)
{
    u8 IMU_DATA[SIZE] = {0};
    u8 print_count = 0;
    float ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps;

    SystemCoreClockUpdate();
    Delay_Init();
    USART_Printf_Init(115200);
    IMU_I2C_Init(100000, 0x00);
    imu_attitude_init(&IMU, IMU_ATTITUDE_MAHONY);
    imu_attitude_set_gains(&IMU, 1.0f, 0.0f, 0.0f);

    while (LSM6DS3TR_INIT() != 0) {
        printf("IMU init failed\r\n");
        Delay_Ms(500);
    }
    while (!IMU_Calibrate()) {
        printf("Calibration failed, keep IMU still and retry\r\n");
        Delay_Ms(500);
    }
    printf("IMU:LSM6DS3TR-C ADDR:0x%02X\r\n", IMU_LSM6DS3_ADDR);

    while (1) {
        /* 一帧只读一次，避免跳过采样。 */
        if (IMU_Read_Physical(&ax_g, &ay_g, &az_g,
                              &gx_dps, &gy_dps, &gz_dps, IMU_DATA)) {
            imu_attitude_update(&IMU, ax_g, ay_g, az_g,
                                gx_dps, gy_dps, gz_dps,
                                IMU_SAMPLE_DT_SECONDS);
            imu_attitude_get_euler(IMU.q, &IMU);
            /* 每 26 帧输出一次；角度放大 1000 倍，避免浮点 printf。 */
            if (++print_count >= 26) {
                print_count = 0;
                printf("R:%ld P:%ld Y:%ld\r\n",
                       (long)(IMU.roll_deg * 1000.0f),
                       (long)(IMU.pitch_deg * 1000.0f),
                       (long)(IMU.yaw_deg * 1000.0f));
            }
        }
        Delay_Ms(1);
    }
}

u8 LSM6DS3TR_INIT(void)
{
    u8 value = 0;
    u16 count;
    Delay_Ms(50);
    /* WHO_AM_I 固定为 0x6A，与 I2C 设备地址 0x6B 不同。 */
    if (Host_Receive_Data(0x0F, &value, 1) != 0 || value != 0x6A) return 1;
    Host_Transmitte_Date(0x12, 0x01); /* 软件复位 */
    for (count = 0; count < 100; ++count) {
        Delay_Ms(1);
        if (Host_Receive_Data(0x12, &value, 1) != 0) return 1;
        if ((value & 0x01u) == 0u) break;
    }
    if (count == 100) return 1;
    Host_Transmitte_Date(0x12, 0x44); /* BDU + 地址自增 */
    Host_Transmitte_Date(0x10, 0x48); /* 加速度 104 Hz、±4 g */
    Host_Transmitte_Date(0x11, 0x44); /* 陀螺仪 104 Hz、±500 dps */
    Host_Transmitte_Date(0x0A, 0x00); /* 关闭 FIFO */
    Delay_Ms(100);
    return 0;
}
