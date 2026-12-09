#ifndef __I2C_H
#define __I2C_H

#define SIZE 12

typedef struct {
    u8 TxData[SIZE]; //主机
    u8 RxData[SIZE]; //从机
} Data;

void I2C_Init(u32 bound,u16 address);
void Get_Slave_Data(Data *BIT);

#endif