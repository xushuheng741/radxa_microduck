#include "imu_lsm6ds3.h"

#include <stddef.h>

#define REG_WHO_AM_I  0x0Fu
#define REG_CTRL1_XL  0x10u
#define REG_CTRL2_G   0x11u
#define REG_CTRL3_C   0x12u
#define REG_OUTX_L_G  0x22u
#define WHO_AM_I_VALUE 0x69u

static int16_t read_i16_le(const uint8_t *bytes)
{
    return (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

int imu_lsm6ds3_init(const ImuLsm6ds3Bus *bus)
{
    uint8_t who_am_i = 0;

    if (bus == NULL || bus->write_reg == NULL || bus->read_regs == NULL) return -1;
    if (bus->read_regs(bus->context, REG_WHO_AM_I, &who_am_i, 1u) != 0) return -2;
    if (who_am_i != WHO_AM_I_VALUE) return -3;

    /* BDU=1 and IF_INC=1; accelerometer and gyroscope both run at 104 Hz. */
    if (bus->write_reg(bus->context, REG_CTRL3_C, 0x44u) != 0) return -4;
    /* Accelerometer: +/-4 g, 104 Hz. */
    if (bus->write_reg(bus->context, REG_CTRL1_XL, 0x48u) != 0) return -5;
    /* Gyroscope: +/-500 dps, 104 Hz. */
    if (bus->write_reg(bus->context, REG_CTRL2_G, 0x44u) != 0) return -6;
    return 0;
}

int imu_lsm6ds3_read(const ImuLsm6ds3Bus *bus, ImuLsm6ds3Sample *sample)
{
    uint8_t bytes[12];
    unsigned i;

    if (bus == NULL || sample == NULL || bus->read_regs == NULL) return -1;
    if (bus->read_regs(bus->context, REG_OUTX_L_G, bytes, sizeof(bytes)) != 0) return -2;

    for (i = 0; i < 3u; ++i) {
        sample->gyro_raw[i] = read_i16_le(&bytes[i * 2u]);
        sample->accel_raw[i] = read_i16_le(&bytes[6u + i * 2u]);
        sample->gyro_dps[i] = (float)sample->gyro_raw[i] * 0.0175f;
        sample->accel_g[i] = (float)sample->accel_raw[i] * 0.000122f;
    }
    return 0;
}
