#include "sys.h"
#include "led.h"
#include "usart.h"

#define SERVO_CENTER_PWM       725
#define SERVO_PWM_MIN          650
#define SERVO_PWM_MAX          900
#define SERVO_PWM_STEP         4
#define SERVO_CALIBRATION_MODE 0

#define BALL_TARGET_PX         273.0f
#define BALL_TOLERANCE_PX      55.0f
#define BALL_LOCK_PX           45.0f
#define BALL_RESTART_PX        75.0f
#define BALL_DEADBAND_PX       6.0f
#define BALL_STILL_PX_S        70.0f
#define BALL_MOVE_ENTER_PX_S   70.0f
#define BALL_MOVE_EXIT_PX_S    30.0f
#define BALL_BREAKAWAY_MOVE_PX 8
#define HOME_START_PX          55.0f

#define HOME_STABLE_MS         100
#define PLUS_MOVE_MS           1100
#define PLUS_HOLD_MS           300
#define MINUS_MOVE_MS          1700
#define MINUS_HOLD_MS          100
#define CAMERA_LOST_MS         200

/*
 * The old three-position test showed that a larger PWM sends the ball
 * towards +X. If the installed servo has the opposite direction, change
 * this value from -1 to +1.
 */
#define SERVO_DIRECTION        (+1.0f)
#define BALL_KP_POS            0.26f
#define BALL_KP_NEG            0.24f
#define BALL_KD_POS            0.10f
#define BALL_KD_NEG            0.12f
#define BALL_BREAKAWAY_PWM_POS 70.0f
#define BALL_BREAKAWAY_PWM_NEG 70.0f

/* Kept for the legacy control.c module that remains in the Keil project. */
int Target_Velocity = 10;
int Position = SERVO_CENTER_PWM;
int Target_Position = SERVO_CENTER_PWM;
int Moto = 0;
float Position_KP = 100.0f;
float Position_KI = 0.3f;
float Position_KD = 200.0f;

typedef enum
{
	BALL_HOME = 0,
	BALL_GO_PLUS,
	BALL_HOLD_PLUS,
	BALL_GO_MINUS,
	BALL_HOLD_MINUS,
	BALL_DONE,
	BALL_LOST
} BallControlState;

typedef enum
{
	BALL_DRIVE_PD = 0,
	BALL_DRIVE_BREAKAWAY,
	BALL_DRIVE_ROLL
} BallDriveMode;

static int LimitInt(int value, int minimum, int maximum)
{
	if (value < minimum) return minimum;
	if (value > maximum) return maximum;
	return value;
}

static u8 BallIsStable(float error, float velocity)
{
	if ((error <= BALL_TOLERANCE_PX) && (error >= -BALL_TOLERANCE_PX) &&
		(velocity <= BALL_STILL_PX_S) && (velocity >= -BALL_STILL_PX_S))
	{
		return 1;
	}
	return 0;
}

static u8 BallIsReadyToStart(float position)
{
	if ((position <= HOME_START_PX) && (position >= -HOME_START_PX))
	{
		return 1;
	}
	return 0;
}

static void BallControl_Task(void)
{
	static BallControlState state = BALL_HOME;
	static u8 last_sequence = 0xFF;
	static u8 position_ready = 0;
	static u16 frame_age_ms = CAMERA_LOST_MS;
	static u16 state_elapsed_ms = 0;
	static u16 stable_elapsed_ms = 0;
	static u16 task_elapsed_ms = 0;
	static s16 last_ball_x = 0;
	static float ball_velocity = 0.0f;
	static int last_pwm = SERVO_CENTER_PWM;
	static BallDriveMode drive_mode = BALL_DRIVE_PD;
	static s8 drive_direction = 0;
	static s16 breakaway_start_x = 0;
	u8 new_frame = 0;
	u8 hold_by_friction;
	s16 ball_x;
	float target_x;
	float error;
	float raw_velocity;
	float command;
	int requested_pwm;
	int pwm_delta;

	if (Camera_Frame_Sequence != last_sequence)
	{
		last_sequence = Camera_Frame_Sequence;
		new_frame = 1;
	}

	if (new_frame && Camera_Ball_Valid)
	{
		ball_x = Camera_Ball_X;
		if (position_ready)
		{
			raw_velocity = ((float)(ball_x - last_ball_x) * 1000.0f) /
						   (float)LimitInt(frame_age_ms, 10, CAMERA_LOST_MS);
			ball_velocity = 0.60f * raw_velocity + 0.40f * ball_velocity;
		}
		else
		{
			position_ready = 1;
			ball_velocity = 0.0f;
		}
		last_ball_x = ball_x;
		frame_age_ms = 0;
	}
	else if (frame_age_ms < CAMERA_LOST_MS)
	{
		frame_age_ms += 10;
	}

	/*
	 * A single missed detector frame is normal while the ball moves fast.
	 * Only fall back to HOME after 200 ms without a valid position sample.
	 */
	if ((!position_ready) || (frame_age_ms >= CAMERA_LOST_MS))
	{
		state = BALL_LOST;
		state_elapsed_ms = 0;
		stable_elapsed_ms = 0;
		task_elapsed_ms = 0;
		ball_velocity = 0.0f;
		drive_mode = BALL_DRIVE_PD;
		drive_direction = 0;
		last_pwm = SERVO_CENTER_PWM;
		TIM_SetCompare4(TIM4, SERVO_CENTER_PWM);
		return;
	}

	if (state == BALL_LOST)
	{
		state = BALL_HOME;
		state_elapsed_ms = 0;
		stable_elapsed_ms = 0;
	}

	ball_x = Camera_Ball_X;
	target_x = 0.0f;

	switch (state)
	{
	case BALL_HOME:
		target_x = 0.0f;
		if (BallIsReadyToStart((float)ball_x))
		{
			stable_elapsed_ms += 10;
			if (stable_elapsed_ms >= HOME_STABLE_MS)
			{
				state = BALL_GO_PLUS;
				state_elapsed_ms = 0;
				stable_elapsed_ms = 0;
				task_elapsed_ms = 0;
			}
		}
		else
		{
			stable_elapsed_ms = 0;
		}
		break;

	case BALL_GO_PLUS:
		/* Apply the full +5 cm target immediately to overcome static friction. */
		target_x = BALL_TARGET_PX;
		if (state_elapsed_ms >= PLUS_MOVE_MS)
		{
			state = BALL_HOLD_PLUS;
			state_elapsed_ms = 0;
			stable_elapsed_ms = 0;
		}
		break;

	case BALL_HOLD_PLUS:
		target_x = BALL_TARGET_PX;
		if (BallIsStable(target_x - (float)ball_x, ball_velocity))
		{
			stable_elapsed_ms += 10;
			if (stable_elapsed_ms >= PLUS_HOLD_MS)
			{
				state = BALL_GO_MINUS;
				state_elapsed_ms = 0;
				stable_elapsed_ms = 0;
			}
		}
		else
		{
			stable_elapsed_ms = 0;
		}
		break;

	case BALL_GO_MINUS:
		/* Apply the full -5 cm target immediately after the +5 cm hold. */
		target_x = -BALL_TARGET_PX;
		if (state_elapsed_ms >= MINUS_MOVE_MS)
		{
			state = BALL_HOLD_MINUS;
			state_elapsed_ms = 0;
			stable_elapsed_ms = 0;
		}
		break;

	case BALL_HOLD_MINUS:
		target_x = -BALL_TARGET_PX;
		if (BallIsStable(target_x - (float)ball_x, ball_velocity))
		{
			stable_elapsed_ms += 10;
			if (stable_elapsed_ms >= MINUS_HOLD_MS) state = BALL_DONE;
		}
		else
		{
			stable_elapsed_ms = 0;
		}
		break;

	case BALL_DONE:
		target_x = -BALL_TARGET_PX;
		break;

	default:
		state = BALL_LOST;
		break;
	}

	if ((state == BALL_GO_PLUS) || (state == BALL_HOLD_PLUS) ||
		(state == BALL_GO_MINUS) || (state == BALL_HOLD_MINUS))
	{
		if (task_elapsed_ms < 65525) task_elapsed_ms += 10;
	}

	if (state == BALL_LOST)
	{
		state_elapsed_ms = 0;
		stable_elapsed_ms = 0;
		task_elapsed_ms = 0;
		ball_velocity = 0.0f;
		drive_mode = BALL_DRIVE_PD;
		drive_direction = 0;
		last_pwm = SERVO_CENTER_PWM;
		TIM_SetCompare4(TIM4, SERVO_CENTER_PWM);
		return;
	}

	error = target_x - (float)ball_x;
	hold_by_friction = 0;
	if (((state == BALL_HOME) &&
		 (error <= HOME_START_PX) && (error >= -HOME_START_PX)) ||
		((state != BALL_HOME) &&
		 (error <= BALL_TOLERANCE_PX) && (error >= -BALL_TOLERANCE_PX) &&
		 (ball_velocity <= BALL_STILL_PX_S) && (ball_velocity >= -BALL_STILL_PX_S)))
	{
		/*
		 * HOME holds within +/-1 cm without correction. Endpoint holds within
		 * +/-0.8 cm when slow. Both use static friction instead of chatter.
		 */
		hold_by_friction = 1;
		error = 0.0f;
	}
	else if ((error < BALL_DEADBAND_PX) && (error > -BALL_DEADBAND_PX))
	{
		error = 0.0f;
	}

	if (error >= 0.0f)
	{
		command = BALL_KP_POS * error - BALL_KD_POS * ball_velocity;
	}
	else
	{
		command = BALL_KP_NEG * error - BALL_KD_NEG * ball_velocity;
	}

	if (hold_by_friction) command = 0.0f;
	/* HOME is a passive wait state: do not try to drive an unqualified ball to O. */
	if (state == BALL_HOME) command = 0.0f;

	/*
	 * Static friction is higher than rolling friction. Break the ball away
	 * with a large tilt, then retain only a small rolling bias until braking.
	 */
	if (hold_by_friction || ((error <= BALL_LOCK_PX) && (error >= -BALL_LOCK_PX)))
	{
		drive_mode = BALL_DRIVE_PD;
		drive_direction = 0;
	}
	else if (state == BALL_HOME)
	{
		/* Do not use the large breakaway angle while settling at O. */
		drive_mode = BALL_DRIVE_PD;
		drive_direction = 0;
	}
	else if (((drive_mode == BALL_DRIVE_PD) &&
			  ((error > BALL_RESTART_PX) || (error < -BALL_RESTART_PX))) ||
			 (((error > BALL_RESTART_PX) && (drive_direction < 0)) ||
			  ((error < -BALL_RESTART_PX) && (drive_direction > 0))))
	{
		drive_mode = BALL_DRIVE_BREAKAWAY;
		drive_direction = (error > 0.0f) ? 1 : -1;
		breakaway_start_x = ball_x;
	}

	if (drive_mode == BALL_DRIVE_BREAKAWAY)
	{
		command = (drive_direction > 0) ? BALL_BREAKAWAY_PWM_POS :
										 -BALL_BREAKAWAY_PWM_NEG;

		if (((drive_direction > 0) &&
			 (((ball_x - breakaway_start_x) >= BALL_BREAKAWAY_MOVE_PX) ||
			  (ball_velocity >= BALL_MOVE_ENTER_PX_S))) ||
			((drive_direction < 0) &&
			 (((breakaway_start_x - ball_x) >= BALL_BREAKAWAY_MOVE_PX) ||
			  (ball_velocity <= -BALL_MOVE_ENTER_PX_S))))
		{
			drive_mode = BALL_DRIVE_ROLL;
		}
	}
	else if (drive_mode == BALL_DRIVE_ROLL)
	{
		if ((ball_velocity < BALL_MOVE_EXIT_PX_S) && (ball_velocity > -BALL_MOVE_EXIT_PX_S))
		{
			if ((error > BALL_RESTART_PX) || (error < -BALL_RESTART_PX))
			{
				drive_mode = BALL_DRIVE_BREAKAWAY;
				breakaway_start_x = ball_x;
			}
			else
			{
				drive_mode = BALL_DRIVE_PD;
				drive_direction = 0;
			}
		}
	}

	requested_pwm = SERVO_CENTER_PWM - (int)(SERVO_DIRECTION * command);
	requested_pwm = LimitInt(requested_pwm, SERVO_PWM_MIN, SERVO_PWM_MAX);

	pwm_delta = requested_pwm - last_pwm;
	pwm_delta = LimitInt(pwm_delta, -SERVO_PWM_STEP, SERVO_PWM_STEP);
	last_pwm += pwm_delta;
	TIM_SetCompare4(TIM4, last_pwm);

	if (state_elapsed_ms < 65525) state_elapsed_ms += 10;
}

int main(void)
{
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	delay_init(72);
	Buzzer_Init();
	LED_Init();
	Servo_Init(9999,143);
	delay_ms(100);
#if !SERVO_CALIBRATION_MODE
	uart2_init(115200);
#endif
	TIM_SetCompare4(TIM4, SERVO_CENTER_PWM);
	while(1)
	{
#if SERVO_CALIBRATION_MODE
		/* Fixed PWM only: use this mode to find the true horizontal angle. */
		if (0) BallControl_Task();
		TIM_SetCompare4(TIM4, SERVO_CENTER_PWM);
#else
		BallControl_Task();
#endif
		delay_ms(10);
	}
}

