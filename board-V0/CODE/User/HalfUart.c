#include "ch32v20x_gpio.h"
#include "ch32v20x_usart.h"
#include "HalfUart.h"

void HALF_USART_INIT(){
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    USART_InitTypeDef USART_InitStructure = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2,ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2; 
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA,&GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING; //将PA3配置为悬空输入
    GPIO_Init(GPIOA,&GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = 1000000;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; //8个数据位
    USART_InitStructure.USART_StopBits = USART_StopBits_1; //1个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No; //关闭奇偶校验
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //关闭硬件流控
    USART_InitStructure.USART_Mode = USART_Mode_Tx  | USART_Mode_Rx;
    USART_Init(USART2,&USART_InitStructure);
    USART_Cmd(USART2,ENABLE);


}

static void SendData(const int *data,int len){
    static int j = 0;
    for(j = 0;j < len;j++){
        while(USART_GetFlagStatus(USART2,USART_FLAG_TXE) == RESET); //数据寄存器的数据进入移位寄存器，TXE == 1
        USART_SendData(USART2,data[j]);
    }
    while(USART_GetFlagStatus(USART2,USART_FLAG_TC) == RESET); //发完最后一个字节，TC == 1
}

static void ReceiveBit(u8 *data){
    while(USART_GetFlagStatus(USART2,USART_FLAG_RXNE)); //收取到一个字节，RXNE == 1
    *data = USART_ReceiveData(USART2);
}

static void ReceiveData(){
    
}