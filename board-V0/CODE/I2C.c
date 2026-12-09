#include "ch32v20x_i2c.h"
#include "ch32v20x_gpio.h"
#include "ch32v20x_rcc.h"
#include "debug.h"
#include "I2C.h"

#define HOST_MODE 0
#define SLAVE_MODE 1
#define IMU_LSM6DS3_ADDR 0x6B
#define WHO_AM_I 0x0F

#define I2C_MODE HOST_MODE

void I2C_Init(u32 bound,u16 address){
    GPIO_InitStructure = {0};
    I2C_InitTStructure = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
    GPIO_PinRemapConfig(Gpio_Remap_I2C1,ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHZ;
    GPIO_Init(GPIOB,&GPIO_InitStructure);

    I2C_InitTStructure.I2C_ClockSpeed = bound;
    I2C_InitTStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitTStructure.I2C_ACK = I2C_Ack_Enable;
    I2C_InitTSturcture.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_Init(I2C1,&I2C_InitTStructure);

    I2C_Cmd(I2C1,ENABLE);
}

/// if (I2C_MODE == HOST_MODE)

void Host_Transmitte_Date(u32 BIT,uint8_t value){
    static u32 ID = 0;

    while(I2C_Get_FlagStatus(I2C,I2C_FLAG_BUSY) != RESET);
    I2C_GenerateSTART(I2C1, ENABLE); //发起通讯
    while(!I2C_CheckEvent(I2C,I2C_EVENT_MASTER_MODE_SELECT)); //检查是否进入主机模式
    I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Transmitter); //写方向的找地址
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)); //检查是否进入写状态
    I2C_SendData(I2C1,WHO_AM_I);
    I2C_GenerateSTART(I2C1,ENABLE);
    while(!I2C_CheckEvent(I2C,I2C_EVENT_MASTER_MODE_SELECT));
    I2C_Receive7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Receiver);
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED));
    ID = I2C_ReceiveData(I2C1);
    if(ID == IMU_LSM6DS3_ADDR){
        I2C_SendData(I2C1,BIT);
        while(!I2C_CheckEvent(I21,I2C_EVENT_MASTER_BYTE_TRANSMITTED)); //检查字节是否发完了
        I2C_SendData(I2C1,value);
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_TRANSMITTED));
    }
    I2C_GenerateSTOP(I2C1,ENABLE);
}

u32 Host_Receive_Data(u32 BIT){
    static u32 ID = 0;
    u32 DATA = 0;

    while(I2C_Get_FlagStatus(I2C,I2C_FLAG_BUSY) != RESET);
    I2C_GenerateSTART(I2C1, ENABLE); //发起通讯
    while(!I2C_CheckEvent(I2C,I2C_EVENT_MASTER_MODE_SELECT)); //检查是否进入主机模式
    I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Transmitter); //写方向的找地址
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)); //检查是否进入写状态
    I2C_SendData(I2C1,WHO_AM_I);
    I2C_GenerateSTART(I2C1,ENABLE);
    while(!I2C_CheckEvent(I2C,I2C_EVENT_MASTER_MODE_SELECT));
    I2C_Receive7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Receiver);
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED));
    ID = I2C_ReceiveData(I2C1);
    if(ID == IMU_LSM6DS3_ADDR){
        I2C_SendData(I2C1,BIT);
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_TRANSMITTED)); //检查字节是否发送完毕
        I2C_GenerateSTART(I2C1, ENABLE); //发起通讯
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_MODE_SELECT)); //检查是否进入写状态
        I2C_Receive7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Receiver);
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)); //检查是否进入读状态
        DATA = I2C_ReceiveData(I2C1);
    }
    I2C_GenerateSTOP(I2C1,ENABLE);
    return DATA;
}