#ifndef __I2C_H
#define __I2C_H

#include "ch32v20x.h" //补充：使 u8/u16/u32 类型在本头文件中独立可用

#define SIZE 12

void IMU_I2C_Init(u32 bound,u16 address);
void Host_Transmitte_Date(u32 BIT,uint8_t value);
/* 补充：DATA 按字节接收；返回 0 成功，1 表示参数或身份检查失败。
 * 按要求保留原 ACK/NACK 策略，该部分尚未完善，也未经过上板验证。
 */
u32 Host_Receive_Data(u32 BIT,u8 *DATA, u32 len);

#endif
