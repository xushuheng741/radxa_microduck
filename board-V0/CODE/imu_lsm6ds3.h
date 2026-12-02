#ifndef IMU_LSM6DS3_H
#define IMU_LSM6DS3_H

#include <stdint.h>

#define LSM6DS3_I2C_ADDR_7BIT 0x6Bu

typedef int (*ImuI2cWriteReg)(void *context, uint8_t reg, uint8_t value);
typedef int (*ImuI2cReadRegs)(void *context, uint8_t first_reg,
                              uint8_t *data, uint16_t length);

typedef struct {
    void *context;
    ImuI2cWriteReg write_reg;
    ImuI2cReadRegs read_regs;
} ImuLsm6ds3Bus;

typedef struct {
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    float accel_g[3];
    float gyro_dps[3];
} ImuLsm6ds3Sample;

int imu_lsm6ds3_init(const ImuLsm6ds3Bus *bus);
int imu_lsm6ds3_read(const ImuLsm6ds3Bus *bus, ImuLsm6ds3Sample *sample);

#endif
