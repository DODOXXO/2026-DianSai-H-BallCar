#include "mode.h"
#include "key.h"

void Task1_Run(void);
void Task2_Run(void);

volatile RunMode mode = MODE_IDLE;

void ButtonControl_Task(void)
{
	u8 key_event = Key_Scan();

	if (key_event & KEY_EVENT_1)
		mode = MODE_KEY1_TASK;
	else if (key_event & KEY_EVENT_2)
		mode = MODE_KEY2_CENTER;
	else if (key_event & KEY_EVENT_3)
	{
		/* Reserved for a future task. */
	}
}

void ModeControl_Task(void)
{
	static u8 task1_tick_divider;

	if (mode == MODE_KEY1_TASK)
	{
		/*
		 * TIM1 runs at 500 Hz for task 2. Keep task 1 at its original
		 * 100 Hz update rate so its existing controller tuning is unchanged.
		 */
		if (task1_tick_divider == 0)
		{
			Task1_Run();
			/* Both PWM pins follow task 1 so either PB8 or PB9 wiring works. */
			TIM_SetCompare4(TIM4, TIM_GetCapture3(TIM4));
		}
		task1_tick_divider++;
		if (task1_tick_divider >= 5)
			task1_tick_divider = 0;
	}
	else if (mode == MODE_KEY2_CENTER)
	{
		task1_tick_divider = 0;
		Task2_Run();
		/* Both PWM pins follow task 2 so either PB8 or PB9 wiring works. */
		TIM_SetCompare3(TIM4, TIM_GetCapture4(TIM4));
	}
	else
	{
		task1_tick_divider = 0;
	}
}

int TIM1_UP_IRQHandler(void)
{
	if (TIM_GetFlagStatus(TIM1, TIM_FLAG_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		ButtonControl_Task();
		ModeControl_Task();
	}
	return 0;
}
