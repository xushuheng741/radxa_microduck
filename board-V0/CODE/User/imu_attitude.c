
#include "imu_attitude.h"

#include <math.h>
#include <stddef.h>

#define IMU_PI 3.14159265358979323846f
#define DEG_TO_RAD (IMU_PI / 180.0f)
#define RAD_TO_DEG (180.0f / IMU_PI)
#define ACC_EPSILON 1.0e-6f

/*
 * 将输入限制在反三角函数可接受的 [-1, 1] 范围。
 * value: 待检查的浮点数；返回值: 限幅后的数值。
 */
static float clamp_unit(float value)
{
    if (value > 1.0f) return 1.0f;
    if (value < -1.0f) return -1.0f;
    return value;
}

/* 将角度差限制到 [-180, 180]，避免 yaw 在 ±180 度附近跳变。 */
static float wrap_angle_delta(float delta)
{
    while (delta > 180.0f) delta -= 360.0f;
    while (delta < -180.0f) delta += 360.0f;
    return delta;
}

/*
 * 将三轴向量归一化为单位向量。
 * x/y/z: 输入向量三个分量的地址；norm: 向量模长。
 * 返回 true 表示成功，false 表示向量长度接近零；成功时原地改写 x/y/z。
 */
static bool normalize3(float *x, float *y, float *z)
{
    const float norm = sqrtf((*x * *x) + (*y * *y) + (*z * *z));
    if (norm < ACC_EPSILON) return false;
    *x /= norm;
    *y /= norm;
    *z /= norm;
    return true;
}

/*
 * 将四元数归一化，使其模长保持为 1。
 * q: 按 q0(标量)、q1、q2、q3(向量)排列的四元数；norm: 四元数模长。
 * 返回 true 表示成功，false 表示四元数长度接近零；成功时原地改写 q。
 */
static bool normalize_quaternion(float q[4])
{
    const float norm = sqrtf((q[0] * q[0]) + (q[1] * q[1]) +
                             (q[2] * q[2]) + (q[3] * q[3]));
    if (norm < ACC_EPSILON) return false;
    q[0] /= norm;
    q[1] /= norm;
    q[2] /= norm;
    q[3] /= norm;
    return true;
}

/*
 * 在加速度方向无效时，仅使用陀螺仪角速度积分四元数。
 * state: 要更新的姿态状态；gx/gy/gz: 三轴角速度，单位 rad/s；dt: 采样间隔，单位秒。
 * q0..q3: 积分前的四元数快照，用同一组旧值计算本次四个分量。
 */
static void integrate_gyro(ImuAttitude *state, float gx, float gy, float gz, float dt)
{
    const float q0 = state->q[0];
    const float q1 = state->q[1];
    const float q2 = state->q[2];
    const float q3 = state->q[3];

    state->q[0] += (-q1 * gx - q2 * gy - q3 * gz) * (0.5f * dt);
    state->q[1] += ( q0 * gx + q2 * gz - q3 * gy) * (0.5f * dt);
    state->q[2] += ( q0 * gy - q1 * gz + q3 * gx) * (0.5f * dt);
    state->q[3] += ( q0 * gz + q1 * gy - q2 * gx) * (0.5f * dt);
    (void) normalize_quaternion(state->q);
}

/*
 * 用首个有效加速度样本确定重力方向，并据此初始化四元数的 roll/pitch。
 * state: 保存初始化结果的姿态状态；ax/ay/az: 已归一化的加速度方向分量。
 * roll/pitch: 由重力方向算出的初始倾角，单位 rad；cr/sr、cp/sp: 对应半角的余弦/正弦。
 * 六轴传感器没有绝对航向参考，因此初始 yaw 由单位四元数设为零。
 */
static void set_quaternion_from_accel(ImuAttitude *state,
                                      float ax, float ay, float az)
{
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(-ax, sqrtf((ay * ay) + (az * az)));
    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);

    state->q[0] = cr * cp;
    state->q[1] = sr * cp;
    state->q[2] = cr * sp;
    state->q[3] = -sr * sp;
}

/*
 * 将输入四元数转换成 yaw、pitch、roll。
 * q: 只读四元数；yaw_deg/pitch_deg/roll_deg: 临时角度输出地址，单位度。
 * q0..q3: 四元数分量快照；返回 false 表示输出指针无效。
 */
static bool quaternion_to_euler(const float q[4],
                                float *yaw_deg, float *pitch_deg, float *roll_deg)
{
    const float q0 = q[0];
    const float q1 = q[1];
    const float q2 = q[2];
    const float q3 = q[3];

    if (yaw_deg == NULL || pitch_deg == NULL || roll_deg == NULL) return false;
    *roll_deg = atan2f(2.0f * (q0 * q1 + q2 * q3),
                       1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG;
    *pitch_deg = asinf(clamp_unit(2.0f * (q0 * q2 - q3 * q1))) * RAD_TO_DEG;
    *yaw_deg = atan2f(2.0f * (q0 * q3 + q1 * q2),
                      1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;
    return true;
}

/*
 * Mahony 六轴姿态更新：比较预测重力方向与加速度计方向，修正角速度后积分四元数。
 * state: 姿态状态及 kp/ki/积分状态/q；ax/ay/az: 归一化加速度方向；
 * gx/gy/gz: 三轴陀螺仪角速度，单位 rad/s；dt: 采样间隔，单位秒。
 * q0..q3: 更新前的四元数；half_v*: 由四元数预测的重力方向；
 * half_e*: 预测方向与测量方向的叉积误差；integral[]: 可选积分校正。
 * 本函数原地更新 state->q，不计算欧拉角。
 */
static void update_mahony(ImuAttitude *state,
                          float ax, float ay, float az,
                          float gx, float gy, float gz, float dt,
                          float accel_weight)
{
    const float q0 = state->q[0];
    const float q1 = state->q[1];
    const float q2 = state->q[2];
    const float q3 = state->q[3];
    const float half_vx = q1 * q3 - q0 * q2;
    const float half_vy = q0 * q1 + q2 * q3;
    const float half_vz = q0 * q0 - 0.5f + q3 * q3;
    const float half_ex = ay * half_vz - az * half_vy;
    const float half_ey = az * half_vx - ax * half_vz;
    const float half_ez = ax * half_vy - ay * half_vx;

    if (state->ki > 0.0f) {
        state->integral[0] += state->ki * half_ex * accel_weight * dt;
        state->integral[1] += state->ki * half_ey * accel_weight * dt;
        state->integral[2] += state->ki * half_ez * accel_weight * dt;
        gx += state->integral[0];
        gy += state->integral[1];
        gz += state->integral[2];
    } else {
        state->integral[0] = 0.0f;
        state->integral[1] = 0.0f;
        state->integral[2] = 0.0f;
    }

    /* 加速度模长接近 1 g 时权重高，剧烈运动时降低修正，避免运动加速度
     * 被误认为重力方向。高动态时仍保留陀螺仪积分。 */
    gx += state->kp * accel_weight * half_ex;
    gy += state->kp * accel_weight * half_ey;
    gz += state->kp * accel_weight * half_ez;

    state->q[0] += (-q1 * gx - q2 * gy - q3 * gz) * (0.5f * dt);
    state->q[1] += ( q0 * gx + q2 * gz - q3 * gy) * (0.5f * dt);
    state->q[2] += ( q0 * gy - q1 * gz + q3 * gx) * (0.5f * dt);
    state->q[3] += ( q0 * gz + q1 * gy - q2 * gx) * (0.5f * dt);
    (void) normalize_quaternion(state->q);
}

/*
 * Madgwick 六轴姿态更新：用加速度方向误差的梯度修正陀螺仪积分。
 * state: 姿态状态及 beta/q；ax/ay/az: 归一化加速度方向；
 * gx/gy/gz: 三轴陀螺仪角速度，单位 rad/s；dt: 采样间隔，单位秒。
 * q0..q3: 更新前的四元数；f1..f3: 重力方向误差；s0..s3: 归一化校正梯度；
 * qdot0..qdot3: 四元数变化率；gradient[]: 暂存并归一化梯度。
 * 本函数原地更新 state->q，不计算欧拉角。
 */
static void update_madgwick_imu(ImuAttitude *state,
                                float ax, float ay, float az,
                                float gx, float gy, float gz, float dt)
{
    const float q0 = state->q[0];
    const float q1 = state->q[1];
    const float q2 = state->q[2];
    const float q3 = state->q[3];
    float f1, f2, f3, s0, s1, s2, s3;
    float qdot0, qdot1, qdot2, qdot3;

    f1 = 2.0f * (q1 * q3 - q0 * q2) - ax;
    f2 = 2.0f * (q0 * q1 + q2 * q3) - ay;
    f3 = 1.0f - 2.0f * (q1 * q1 + q2 * q2) - az;

    s0 = -2.0f * q2 * f1 + 2.0f * q1 * f2;
    s1 =  2.0f * q3 * f1 + 2.0f * q0 * f2 - 4.0f * q1 * f3;
    s2 = -2.0f * q0 * f1 + 2.0f * q3 * f2 - 4.0f * q2 * f3;
    s3 =  2.0f * q1 * f1 + 2.0f * q2 * f2;
    {
        float gradient[4] = {s0, s1, s2, s3};
        if (normalize_quaternion(gradient)) {
            s0 = gradient[0];
            s1 = gradient[1];
            s2 = gradient[2];
            s3 = gradient[3];
        } else {
            s0 = s1 = s2 = s3 = 0.0f;
        }
    }
    qdot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - state->beta * s0;
    qdot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy) - state->beta * s1;
    qdot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx) - state->beta * s2;
    qdot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx) - state->beta * s3;

    state->q[0] += qdot0 * dt;
    state->q[1] += qdot1 * dt;
    state->q[2] += qdot2 * dt;
    state->q[3] += qdot3 * dt;
    (void) normalize_quaternion(state->q);
}

/*
 * 初始化姿态解算状态并选择算法。
 * state: 要初始化的状态对象；mode: Mahony 或 Madgwick；kp/ki/beta: 算法默认增益；
 * q: 初始化为单位四元数；integral[]: 清零；initialized: 标记尚未由传感器初始化。
 */
void imu_attitude_init(ImuAttitude *state, ImuAttitudeMode mode)
{
    if (state == NULL) return;
    state->mode = mode;
    state->kp = 1.0f;
    state->ki = 0.0f;
    state->beta = 0.08f;
    state->q[0] = 1.0f;
    state->q[1] = state->q[2] = state->q[3] = 0.0f;
    state->yaw_deg = 0.0f;
    state->pitch_deg = 0.0f;
    state->roll_deg = 0.0f;
    state->gyro_bias_dps[0] = state->gyro_bias_dps[1] = state->gyro_bias_dps[2] = 0.0f;
    state->accel_average_g[0] = state->accel_average_g[1] = state->accel_average_g[2] = 0.0f;
    state->angle_lpf_alpha = 0.20f;
    state->angle_filter_initialized = false;
    state->integral[0] = state->integral[1] = state->integral[2] = 0.0f;
    state->initialized = false;
}

/*
 * 设置 Mahony 和 Madgwick 的校正增益。
 * state: 要修改的姿态状态；kp/ki: Mahony 比例/积分增益；beta: Madgwick 梯度校正增益。
 * 负值会被忽略；每种算法只使用自己的增益参数。
 */
void imu_attitude_set_gains(ImuAttitude *state, float kp, float ki, float beta)
{
    if (state == NULL) return;
    if (kp >= 0.0f) state->kp = kp;
    if (ki >= 0.0f) state->ki = ki;
    if (beta >= 0.0f) state->beta = beta;
}

/* 保存静止校准结果；主程序随后用平均加速度调用 imu_attitude_update()，
 * 由第一帧平均重力方向初始化四元数。 */
void imu_attitude_set_calibration(ImuAttitude *state,
                                  float gx_bias_dps, float gy_bias_dps, float gz_bias_dps,
                                  float ax_average_g, float ay_average_g, float az_average_g)
{
    if (state == NULL) return;
    state->gyro_bias_dps[0] = gx_bias_dps;
    state->gyro_bias_dps[1] = gy_bias_dps;
    state->gyro_bias_dps[2] = gz_bias_dps;
    state->accel_average_g[0] = ax_average_g;
    state->accel_average_g[1] = ay_average_g;
    state->accel_average_g[2] = az_average_g;
    state->q[0] = 1.0f;
    state->q[1] = state->q[2] = state->q[3] = 0.0f;
    state->integral[0] = state->integral[1] = state->integral[2] = 0.0f;
    state->initialized = false;
    state->angle_filter_initialized = false;
}

/*
 * 用一次六轴采样推进四元数状态；这里不计算欧拉角。
 * state: 姿态状态；ax_g/ay_g/az_g: 加速度三轴，单位 g；
 * gx_dps/gy_dps/gz_dps: 陀螺仪三轴角速度，单位度/秒；dt_seconds: 采样间隔，单位秒。
 * ax/ay/az: 归一化后的加速度方向；gx/gy/gz: 转成 rad/s 的角速度；
 * 返回 true 表示四元数已初始化或成功更新，false 表示输入/模式无效。
 */
bool imu_attitude_update(ImuAttitude *state,
                         float ax_g, float ay_g, float az_g,
                         float gx_dps, float gy_dps, float gz_dps,
                         float dt_seconds)
{
    float ax = ax_g;
    float ay = ay_g;
    float az = az_g;
    float gx;
    float gy;
    float gz;
    float accel_norm;
    float accel_weight;

    if (state == NULL || dt_seconds <= 0.0f || dt_seconds > 0.1f) return false;

    gx = (gx_dps - state->gyro_bias_dps[0]) * DEG_TO_RAD;
    gy = (gy_dps - state->gyro_bias_dps[1]) * DEG_TO_RAD;
    gz = (gz_dps - state->gyro_bias_dps[2]) * DEG_TO_RAD;
    accel_norm = sqrtf((ax_g * ax_g) + (ay_g * ay_g) + (az_g * az_g));

    /* 0.05 g 内认为接近静止，保留完整加速度校正；偏离 0.30 g 时只留
     * 少量校正，权重线性过渡，避免权重突变造成姿态抖动。 */
    if (accel_norm <= 0.05f) {
        accel_weight = 0.0f;
    } else if (fabsf(accel_norm - 1.0f) <= 0.05f) {
        accel_weight = 1.0f;
    } else if (fabsf(accel_norm - 1.0f) >= 0.30f) {
        accel_weight = 0.05f;
    } else {
        accel_weight = 1.0f -
                       0.95f * (fabsf(accel_norm - 1.0f) - 0.05f) / 0.25f;
    }

    if (!state->initialized) {
        if (!normalize3(&ax, &ay, &az)) return false;
        set_quaternion_from_accel(state, ax, ay, az);
        state->initialized = true;
        return true;
    }

    if (!normalize3(&ax, &ay, &az)) {
        /* Keep gyro integration valid during near-zero acceleration samples. */
        ax = ay = az = 0.0f;
    }

    if (state->mode == IMU_ATTITUDE_MAHONY) {
        if ((ax * ax + ay * ay + az * az) > ACC_EPSILON) {
            update_mahony(state, ax, ay, az, gx, gy, gz, dt_seconds, accel_weight);
        } else {
            integrate_gyro(state, gx, gy, gz, dt_seconds);
        }
    } else if (state->mode == IMU_ATTITUDE_MADGWICK) {
        if ((ax * ax + ay * ay + az * az) > ACC_EPSILON) {
            update_madgwick_imu(state, ax, ay, az, gx, gy, gz, dt_seconds);
        } else {
            integrate_gyro(state, gx, gy, gz, dt_seconds);
        }
    } else {
        return false;
    }

    return true;
}

/*
 * 输入 q 四元数，计算欧拉角并写入 state->yaw_deg、state->pitch_deg、
 * state->roll_deg；state 是姿态角的保存对象，例如主程序中的 &IMU。
 * 返回 false 表示 state、q 无效，或 state 尚未完成首帧姿态初始化。
 */
bool imu_attitude_get_euler(const float q[4], ImuAttitude *state)
{
    float yaw_deg;
    float pitch_deg;
    float roll_deg;

    if (state == NULL || q == NULL || !state->initialized) return false;
    if (!quaternion_to_euler(q, &yaw_deg, &pitch_deg, &roll_deg)) return false;

    /* 姿态角现在属于 IMU 状态，后续上位机读取时直接访问这三个字段。 */
    if (!state->angle_filter_initialized) {
        state->yaw_deg = yaw_deg;
        state->pitch_deg = pitch_deg;
        state->roll_deg = roll_deg;
        state->angle_filter_initialized = true;
    } else {
        const float alpha = state->angle_lpf_alpha;
        state->yaw_deg += alpha * wrap_angle_delta(yaw_deg - state->yaw_deg);
        state->pitch_deg += alpha * (pitch_deg - state->pitch_deg);
        state->roll_deg += alpha * (roll_deg - state->roll_deg);
    }
    return true;
}
