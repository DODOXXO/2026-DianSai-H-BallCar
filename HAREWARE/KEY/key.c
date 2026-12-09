#include "key.h"

static u16 Buzzer_Counter = 0;

void Buzzer_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	GPIO_ResetBits(GPIOA, GPIO_Pin_3);
}

void Buzzer_Run(void)
{
	if (Buzzer_Counter > 0)
	{
		GPIO_SetBits(GPIOA, GPIO_Pin_3);
		Buzzer_Counter--;
	}
	else
	{
		GPIO_ResetBits(GPIOA, GPIO_Pin_3);
	}
}

void Buzzer_Beep(u16 duration)
{
	Buzzer_Counter = duration;
}

void KEY_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
}

u8 Key_Scan(void)
{
	static u8 stable_state = 0x07;
	static u8 sample_state = 0x07;
	static u8 sample_count = 0;
	u8 current_state = 0;
	u8 changed;

	if (KEY1 != 0) current_state |= KEY_EVENT_1;
	if (KEY2 != 0) current_state |= KEY_EVENT_2;
	if (KEY3 != 0) current_state |= KEY_EVENT_3;

	if (current_state != sample_state)
	{
		sample_state = current_state;
		sample_count = 0;
		return 0;
	}

	if (sample_count < 2)
	{
		sample_count++;
		return 0;
	}

	if (stable_state == sample_state)
		return 0;

	changed = stable_state & (~sample_state);
	stable_state = sample_state;
	return changed;
}
