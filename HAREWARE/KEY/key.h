#ifndef __KEY_H
#define __KEY_H

#include "sys.h"

#define KEY1 PAin(10)
#define KEY2 PAin(11)
#define KEY3 PAin(12)

#define KEY_EVENT_1 0x01
#define KEY_EVENT_2 0x02
#define KEY_EVENT_3 0x04

void Buzzer_Init(void);
void Buzzer_Run(void);
void Buzzer_Beep(u16 duration);
void KEY_Init(void);
u8 Key_Scan(void);

#endif
