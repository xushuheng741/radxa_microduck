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
    float integral[3];
    bool initialized;
} ImuAttitude;

/* 初始化状态并选择 Mahony 或 Madgwick 算法。 */
void imu_attitude_init(ImuAttitude *state, ImuAttitudeMode mode);
/* 设置 Mahony 的 kp/ki 和 Madgwick 的 beta。 */
void imu_attitude_set_gains(ImuAttitude *state, float kp, float ki, float beta);
/* 用一帧六轴数据更新四元数；加速度单位 g，角速度单位度/秒，dt 单位秒。 */
bool imu_attitude_update(ImuAttitude *state,
                         float ax_g, float ay_g, float az_g,
                         float gx_dps, float gy_dps, float gz_dps,
                         float dt_seconds);
/* 按需把当前四元数转换为欧拉角，角度单位为度；不修改状态。 */
bool imu_attitude_get_euler(const ImuAttitude *state,
                            float *yaw_deg, float *pitch_deg, float *roll_deg);

#endif
