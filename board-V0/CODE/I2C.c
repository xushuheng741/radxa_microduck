#include "ch32v20x_i2c.h"
#include "ch32v20x_gpio.h"
#include "ch32v20x_rcc.h"
#include "debug.h"
#include "I2C.h"

#define HOST_MODE 0
#define SLAVE_MODE 1
#define IMU_LSM6DS3_ADDR 0x6B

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

static u8 Host_Wait(void){
    u8 i = 0;
    for(i = 0 ; i < 5 ; i++){
        while(I2C_Get_FlagStatus(I2C1,I2C_FLAG_BUZY) != RESET);
        I2C_GenerateStart(I2C1,ENABLE); ///发起一次I2C通讯
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTERE_MODE_SELECT));

        I2C_Send7bitAddress(I2C1,IMU_LSM6DS3_ADDR,I2C_Direction_Transmitter);
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED));
        if(I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)){
            return 1
        }
    }
    return 0;
}

void Get_Slave_Data(Data *BIT){
    u8 j = 0;
    if(Host_Wait()){
        for(j = 0;j < 6;j++){
            while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_TRANSMITTING));
            if(I2C_Get_FlagStatus(I2C1,I2C_FLAG_TXE) != RESET){
                I2C_ReceiveData(I2C1,BIT->RxData[j]);
            }
        }
        while(!I2C_CheckEvent(I2C1,I2C_EVENT_MASTER_BYTE_TRANSMITTED));
        I2C_GenerateStop(I2C1,ENABLE);
    }
}