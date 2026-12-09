#include "sys.h"
#include "key.h"
#include "timer.h"

#define SERVO_HORIZONTAL_PWM 714

void Task1_Init(void);
void Task2_Init(void);

int main(void)
{
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	delay_init(72);

	Task1_Init();
	Task2_Init();
	/* Keep the platform level until a task is explicitly selected. */
	TIM_SetCompare3(TIM4, SERVO_HORIZONTAL_PWM);
	TIM_SetCompare4(TIM4, SERVO_HORIZONTAL_PWM);
	KEY_Init();
	/* 72 MHz / 7200 / 20 = 500 Hz control interrupt (2 ms period). */
	Timer1_Init(19, 7199);

	while (1)
	{
		WFI_SET();
	}
}
