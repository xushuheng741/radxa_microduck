#include "ch32v20x_gpio.h"
#include "ch32v20x_usart.h"
#include "HalfUart.h"
#include "debug.h"
#include "Timer.h"

/* 等待总线设备回复的最长时间，单位：毫秒。 */
#define DEVICE_RESPONSE_TIMEOUT_MS 20u

void HALF_USART_INIT(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    USART_InitTypeDef USART_InitStructure = {0};

    /* USART2 使用 PA2(TX) 和 PA3(RX)。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 半双工收发方向由板上的外部电路处理，PA3 作为接收输入。 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = 1000000;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;

    USART_Init(USART2, &USART_InitStructure);
    USART_Cmd(USART2, ENABLE);
}

void SendData(const u8 *data, int len)
{
    int index;

    for(index = 0; index < len; index++)
    {
        /* TXE 表示发送数据寄存器可以写入下一个字节。 */
        while(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        USART_SendData(USART2, data[index]);
    }

    /* TC 表示最后一个字节已经真正发送完，之后才能释放总线。 */
    while(USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET);
}

void ReceiveBit(u8 *data)
{
    /* 作为普通读取接口保留；扫描过程使用下面的超时读取。 */
    while(USART_GetFlagStatus(USART2, USART_FLAG_RXNE) == RESET);
    *data = (u8)USART_ReceiveData(USART2);
}

/* 在指定的总时间内等待一个字节：收到返回 1，超时返回 0。 */
static int ReceiveBitTimeout(u8 *data, u32 start_time, u32 timeout_ms)
{
    while(USART_GetFlagStatus(USART2, USART_FLAG_RXNE) == RESET)
    {
        if((u32)(Start_Time - start_time) >= timeout_ms)
        {
            return 0;
        }
    }

    *data = (u8)USART_ReceiveData(USART2);
    return 1;
}

/*
 * 接收一帧总线数据。
 * 返回值：0 = 接收成功，1 = 校验失败，2 = 等待超时，3 = 数据长度非法。
 * 数据格式：FF FF ID LENGTH DATA... CHECKSUM。
 */
int ReceiveData(USART_DATA *state)
{
    u8 bit;
    u8 sum = 0;
    int header = 0;
    int length;
    int index;
    u32 start_time;

    if(state == 0)
    {
        return 3;
    }

    start_time = Start_Time;

    /* 等待连续两个 0xFF 帧头，整个过程共用一个超时时间。 */
    while(header < 2)
    {
        if(!ReceiveBitTimeout(&bit, start_time, DEVICE_RESPONSE_TIMEOUT_MS))
        {
            return 2;
        }

        state->RXBUF[header] = bit;
        if(state->RXBUF[header] == 0xFF)
        {
            header++;
        }
        else
        {
            header = 0;
        }
    }

    /* 读取 ID 和 LENGTH。 */
    if(!ReceiveBitTimeout(&state->RXBUF[2], start_time, DEVICE_RESPONSE_TIMEOUT_MS) ||
       !ReceiveBitTimeout(&state->RXBUF[3], start_time, DEVICE_RESPONSE_TIMEOUT_MS))
    {
        return 2;
    }

    length = state->RXBUF[3];
    /* RXBUF[12] 最多容纳 length=8 的数据帧。 */
    if(length < 1 || length > (size - 4))
    {
        return 3;
    }

    /* 读取 LENGTH 指定的后续字节，其中最后一个字节是校验和。 */
    for(index = 0; index < length; index++)
    {
        if(!ReceiveBitTimeout(&state->RXBUF[index + 4], start_time,
                              DEVICE_RESPONSE_TIMEOUT_MS))
        {
            return 2;
        }
    }

    /* 校验和为 ID、LENGTH 以及数据部分的低 8 位和的按位取反。 */
    for(index = 2; index < length + 3; index++)
    {
        sum = (u8)(sum + state->RXBUF[index]);
    }
    sum = (u8)(~sum);

    if(sum != state->RXBUF[length + 3])
    {
        return 1;
    }

    return 0;
}

void Device_Scan(DEVICE *state)
{
    u8 scan_frame[6] = {0xFF, 0xFF, 0x00, 0x02, 0x01, 0x00};
    USART_DATA device_data;
    int device_count = 0;
    u8 id;

    if(state == 0)
    {
        return;
    }

    /* 逐个发送 Ping 帧，扫描 0 到 253 号设备。 */
    for(id = 0; id < 254; id++)
    {
        scan_frame[2] = id;
        scan_frame[5] = (u8)(~(id + scan_frame[3] + scan_frame[4]));
        SendData(scan_frame, 6);

        if(ReceiveData(&device_data) == 0 && device_data.RXBUF[2] == id)
        {
            if(device_count < device_num)
            {
                state->usefull_device_ID[device_count] = id;
                device_count++;
            }
        }
    }
}
