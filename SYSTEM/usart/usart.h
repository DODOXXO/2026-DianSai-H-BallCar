#ifndef __USART_H
#define __USART_H
 /**************************************************************************
作者：平衡小车之家 
淘宝店铺：http://shop114407458.taobao.com/
**************************************************************************/
#include "sys.h"
#include "stdio.h"	 
void usart1_send(u8 data);
void uart_init(u32 bound);
void uart2_init(u32 bound);
void Camera_Uart2_ParseByte(u8 data);

extern volatile s16 Camera_Error_X;
extern volatile s16 Camera_Ball_X;
extern volatile u8 Camera_Ball_Valid;
extern volatile u8 Camera_Frame_Sequence;
#endif	   
















