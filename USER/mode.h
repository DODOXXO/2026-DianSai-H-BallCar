#ifndef __MODE_H
#define __MODE_H

#include "sys.h"

typedef enum
{
	MODE_IDLE = 0,
	MODE_KEY1_TASK,
	MODE_KEY2_CENTER
} RunMode;

extern volatile RunMode mode;

void ButtonControl_Task(void);
void ModeControl_Task(void);

#endif
