#ifndef __HALFUART_H
#define __HALFUART_H

#include "ch32v20x.h"

#define size 12
#define device_num 15

typedef struct
{
    u8 RXBUF[size];
    u8 TXBUF[6];
} USART_DATA;

typedef struct
{
    int usefull_device_ID[device_num];
} DEVICE;

void HALF_USART_INIT(void);
void SendData(const u8 *data, int len);
void ReceiveBit(u8 *data);
int ReceiveData(USART_DATA *state);
void Device_Scan(DEVICE *state);

#endif