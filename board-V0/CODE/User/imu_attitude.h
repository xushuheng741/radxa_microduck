#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include <stdbool.h>

typedef enum {
    IMU_ATTITUDE_MAHONY = 0,
    IMU_ATTITUDE_MADGWICK
} ImuAttitudeMode;

typedef struct {
    ImuAttitudeMode mode;
    float kp;
    float ki;
    float beta;
    float q[4];
    /* 当前四元数对应的姿态角，单位为度；由 imu_attitude_get_euler() 更新。 */
    float yaw_deg;
    float pitch_deg;
    float roll_deg;
    /* 上电静止校准得到的陀螺仪零偏，单位为度/秒。 */
    float gyro_bias_dps[3];
    /* 上电静止期间的平均加速度，单位为 g。 */
    float accel_average_g[3];
    /* 输出角度低通系数；数值越大响应越快，默认使用轻度滤波。 */
    float angle_lpf_alpha;
    bool angle_filter_initialized;
    float integral[3];
    bool initialized;
} ImuAttitude;

/* 初始化状态并选择 Mahony 或 Madgwick 算法。 */
void imu_attitude_init(ImuAttitude *state, ImuAttitudeMode mode);
/* 设置 Mahony 的 kp/ki 和 Madgwick 的 beta。 */
void imu_attitude_set_gains(ImuAttitude *state, float kp, float ki, float beta);
/* 保存上电静止校准结果，并等待下一帧平均加速度初始化四元数。 */
void imu_attitude_set_calibration(ImuAttitude *state,
                                  float gx_bias_dps, float gy_bias_dps, float gz_bias_dps,
                                  float ax_average_g, float ay_average_g, float az_average_g);
/* 用一帧六轴数据更新四元数；加速度单位 g，角速度单位度/秒，dt 单位秒。 */
bool imu_attitude_update(ImuAttitude *state,
                         float ax_g, float ay_g, float az_g,
                         float gx_dps, float gy_dps, float gz_dps,
                         float dt_seconds);
/*
 * 输入四元数并计算姿态角；计算结果直接保存到 state（例如 &IMU）中。
 * q[0]、q[1]、q[2]、q[3] 分别为 q0、q1、q2、q3；角度单位为度。
 */
bool imu_attitude_get_euler(const float q[4], ImuAttitude *state);

#endif
