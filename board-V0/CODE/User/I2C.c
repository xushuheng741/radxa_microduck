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

void IMU_I2C_Init(u32 bound,u16 address){
    GPIO_InitTypeDef GPIO_InitStructure = {0}; //补充：结构体类型
    I2C_InitTypeDef I2C_InitTStructure = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO,ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1,ENABLE); //补充：I2C1 外设时钟
    GPIO_PinRemapConfig(GPIO_Remap_I2C1,DISABLE); //补充：PB6/PB7 使用默认映射

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB,&GPIO_InitStructure);

    I2C_InitTStructure.I2C_ClockSpeed = bound;
    I2C_InitTStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitTStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitTStructure.I2C_DutyCycle = I2C_DutyCycle_2; //补充：占空比
    I2C_InitTStructure.I2C_OwnAddress1 = address; //补充：MCU 自身地址，不是 IMU 地址
    I2C_InitTStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_Init(I2C1,&I2C_InitTStructure);

    I2C_Cmd(I2C1,ENABLE);
}

/// if (I2C_MODE == HOST_MODE)

void Host_Transmitte_Date(u32 BIT,uint8_t value){
    static u32 ID = 0;

    while(I2C_GetFlagStatus(I2C1,I2C_FLAG_BUSY) != RESET);
    I2C_GenerateSTART(I2C1, ENABLE); //发起通讯
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_MODE_SELECT)); //检查是否进入主机模式
    I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Transmitter); //写方向的找地址
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)); //检查是否进入写状态
    I2C_SendData(I2C1,WHO_AM_I);
    while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED));
    I2C_GenerateSTART(I2C1,ENABLE);
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_MODE_SELECT));
    I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Receiver);
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED));
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_RECEIVED)); //补充：先等身份字节到达
    ID = I2C_ReceiveData(I2C1);
    if(ID == 0x6A){ //补充：WHO_AM_I 固定值，不是设备地址
        I2C_GenerateSTART(I2C1,ENABLE);
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_MODE_SELECT));
        I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Transmitter);
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED));
        I2C_SendData(I2C1,BIT);
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_TRANSMITTED)); //检查字节是否发完了
        I2C_SendData(I2C1,value);
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_TRANSMITTED));
    }
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    I2C_GenerateSTOP(I2C1,ENABLE);
}

u32 Host_Receive_Data(u32 BIT,u8 *DATA, u32 len){
    static u32 ID = 0;
    u32 j = 0; //补充：每次从 0 开始，不重复定义 DATA 缓冲区
    if(DATA == 0 || len == 0) return 1;

    while(I2C_GetFlagStatus(I2C1,I2C_FLAG_BUSY) != RESET);
    I2C_GenerateSTART(I2C1, ENABLE); //发起通讯
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_MODE_SELECT)); //检查是否进入主机模式
    I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Transmitter); //写方向的找地址
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)); //检查是否进入写状态
    I2C_SendData(I2C1,WHO_AM_I);
    while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED));
    I2C_GenerateSTART(I2C1,ENABLE);
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_MODE_SELECT));
    I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Receiver);
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED));
    while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_RECEIVED)); //补充：先等身份字节到达
    ID = I2C_ReceiveData(I2C1);
    if(ID == 0x6A){ //补充：WHO_AM_I 固定值
            I2C_GenerateSTART(I2C1,ENABLE);
            while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_MODE_SELECT));
            I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Transmitter);
            while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED));
            I2C_SendData(I2C1,BIT);
            while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_TRANSMITTED)); //检查字节是否发送完毕
            I2C_GenerateSTART(I2C1, ENABLE); //发起通讯
            while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_MODE_SELECT)); //检查是否进入写状态
            I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR << 1,I2C_Direction_Receiver);
            while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)); //检查是否进入读状态
            //补充：删除尚未等到新数据就提前读取的语句
            I2C_AcknowledgeConfig(I2C1, ENABLE);
            for(j = 0;j < len-1;++j){
                while (!I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_RECEIVED));
                DATA[j] = I2C_ReceiveData(I2C1);
            }
            while (I2C_GetFlagStatus(I2C1, I2C_FLAG_BTF) == RESET); //等I2C将上面的全部传完
            DATA[len - 1] = I2C_ReceiveData(I2C1); //补充：使用传入的缓冲区名称
            //按要求保留原 ACK/NACK 尾部，此处专用接收时序仍待完善
            I2C_AcknowledgeConfig(I2C1, DISABLE);
    }
    I2C_GenerateSTOP(I2C1,ENABLE);
    return (ID == 0x6A) ? 0 : 1;
}
