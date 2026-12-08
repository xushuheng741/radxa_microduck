#include "debug.h"
#include "imu_attitude.h"
#include "imu_lsm6ds3.h"
#include "I2C.h"

#define IMU LSM6DS3TR-C
#define MODE HOST_MODE
#define IMU_LSM6DS3_ADDR 0x6B
#define SIZE 12

void main(void){

    SystemCoreClockUpdate();
    Delay_Init();
    USART_Printf_Init( 115200 );
    I2C_Init(115200,0x00);
    imu_attitude_init(IMU,Mahony);
    imu_attitude_set_gains(IMU,1.0,0.0,0.0);

    USART_Printf("IMU:%s" "MODE:%s" "IMU_LSM6DS3TR-C:%s", IMU MODE IMU_LSM6DS3_ADDR);

    float ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps = 0.0;
}