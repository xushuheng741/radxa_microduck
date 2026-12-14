#ifndef __HALFUART_H
#define __HALFUART_H

#define size 12
#define device_num 15

typedef struct{
    int RXBUF[size];
    int TXBUF[size];
} USART_DATA;

typedef struct{
    int usefull_device_ID[device_num];
} DEVICE;

#endif