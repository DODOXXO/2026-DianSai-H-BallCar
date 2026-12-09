#include "sys.h"
#include "led.h"
#include "usart.h"

/*
 * MaixCam UART2 frame:
 * AA 55 | valid | sequence | position_x(s16, little endian) |
 * cx | cy | width | height | score | checksum
 *
 * position_x is already relative to the pipe centre. In the current camera
 * program 54.55 pixels is 1 cm, so all controller thresholds use pixels.
 */
#define CONTROL_PERIOD_MS        2
#define CAMERA_FRAME_SIZE       17
#define CAMERA_LOST_MS          200

#define SERVO_PWM_PERIOD_TICKS 3999
#define SERVO_CENTER_PWM       714
#define SERVO_PWM_MIN          650
#define SERVO_PWM_MAX          900
#define SERVO_PWM_STEP           3
#define SERVO_FAST_PWM_STEP     10
#define SERVO_CALIBRATION_MODE   0

#define BALL_HOLD_ZONE_PX       54.55f
#define BALL_TOLERANCE_PX       BALL_HOLD_ZONE_PX
#define BALL_MAX_CORRECTION_PX  BALL_HOLD_ZONE_PX
#define BALL_SOFT_ZONE_PX       33.0f
#define BALL_GUARD_ZONE_PX      55.0f
#define BALL_DEADBAND_PX         5.5f
#define BALL_CENTER_STILL_PX_S  30.0f
#define BALL_BRAKE_SPEED_PX_S   80.0f
#define BALL_BRAKE_KD            0.180f
#define BALL_BRAKE_DECEL_PX_S2 1600.0f
/*
 * POS is used when the ball is on the negative-X side (error > 0).
 * Its slightly stronger values compensate the observed negative-side drift.
 */
#define BALL_CENTER_KP_POS       0.100f
#define BALL_CENTER_KP_NEG       0.085f
#define BALL_CENTER_KD_POS       0.060f
#define BALL_CENTER_KD_NEG       0.060f
#define BALL_CENTER_MIN_CMD_POS  8.0f
#define BALL_CENTER_MIN_CMD_NEG  6.0f
#define BALL_GUARD_KP_POS        0.250f
#define BALL_GUARD_KP_NEG        0.220f
#define BALL_GUARD_KD_POS        0.060f
#define BALL_GUARD_KD_NEG        0.060f
#define BALL_GUARD_MIN_CMD_POS  14.0f
#define BALL_GUARD_MIN_CMD_NEG  12.0f
#define BALL_RESTART_PX         75.0f
#define BALL_STILL_PX_S         70.0f
#define BALL_MOVE_ENTER_PX_S   120.0f
#define BALL_MOVE_EXIT_PX_S     30.0f
#define BALL_BREAKAWAY_MOVE_PX  15
#define BALL_VELOCITY_LIMIT_PX_S 1200.0f
#define BALL_VELOCITY_FILTER     0.35f
#define BALL_ACCELERATION_LIMIT_PX_S2 12000.0f
#define BALL_ACCELERATION_FILTER       0.25f
#define BALL_CENTER_ACC_FF             0.0008f
#define BALL_GUARD_ACC_FF              0.0010f
#define BALL_ACC_FF                    0.0008f
/*
 * After first seeing the ball at O, detect its first departure toward +X.
 * BALL_DEADBAND_PX also prevents image noise around O from triggering it.
 */
#define BALL_FIRST_POSITIVE_MOVE_PX BALL_DEADBAND_PX

/*
 * Positive command must move the ball toward positive camera X. Flip this
 * value when the servo is mounted in the opposite orientation.
 */
#define SERVO_DIRECTION        (+1.0f)
#define BALL_KP_POS             0.200f
#define BALL_KP_NEG             0.180f
#define BALL_KD_POS             0.060f
#define BALL_KD_NEG             0.060f
#define BALL_BREAKAWAY_PWM_POS 25.0f
#define BALL_BREAKAWAY_PWM_NEG 25.0f

/* Kept for the legacy modules that remain in the Keil project. */
static int Target_Velocity = 10;
static int Position = SERVO_CENTER_PWM;
static int Target_Position = SERVO_CENTER_PWM;
static int Moto = 0;
static float Position_KP = 100.0f;
static float Position_KI = 0.3f;
static float Position_KD = 200.0f;

typedef enum
{
	BALL_TRACKING = 0,
	BALL_LOST
} BallControlState;

typedef enum
{
	BALL_DRIVE_PD = 0,
	BALL_DRIVE_BREAKAWAY,
	BALL_DRIVE_ROLL
} BallDriveMode;

static int LimitInt(int value, int minimum, int maximum);
static void CameraUart2_Init(u32 baudrate);
static void CameraFrame_ProcessByte(u8 byte);
static void Camera_GetSnapshot(s16 *ball_x, u8 *ball_valid, u8 *sequence);
void Task2_Run(void);

void Task2_Init(void)
{
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	delay_init(72);
	LED_Init();
	/* 0.5 MHz / 4000 ticks = 125 Hz PWM for a faster digital-servo response. */
	Servo_Init(SERVO_PWM_PERIOD_TICKS, 143);
	TIM_SetCompare4(TIM4, SERVO_CENTER_PWM);

#if !SERVO_CALIBRATION_MODE
	CameraUart2_Init(115200);
#endif
}

static int LimitInt(int value, int minimum, int maximum)
{
	if (value < minimum)
		return minimum;
	if (value > maximum)
		return maximum;
	return value;
}

static void CameraUart2_Init(u32 baudrate)
{
	GPIO_InitTypeDef gpio;
	USART_InitTypeDef usart;
	NVIC_InitTypeDef nvic;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

	/* PA2 is UART2 TX; PA3 is UART2 RX from the MaixCam TX pin. */
	gpio.GPIO_Pin = GPIO_Pin_2;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	gpio.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOA, &gpio);

	gpio.GPIO_Pin = GPIO_Pin_3;
	gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(GPIOA, &gpio);

	usart.USART_BaudRate = baudrate;
	usart.USART_WordLength = USART_WordLength_8b;
	usart.USART_StopBits = USART_StopBits_1;
	usart.USART_Parity = USART_Parity_No;
	usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USART2, &usart);
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	USART_Cmd(USART2, ENABLE);

	nvic.NVIC_IRQChannel = USART2_IRQn;
	nvic.NVIC_IRQChannelCmd = ENABLE;
	nvic.NVIC_IRQChannelPreemptionPriority = 0;
	nvic.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&nvic);
}

static void CameraFrame_ProcessByte(u8 byte)
{
	static u8 frame[CAMERA_FRAME_SIZE];
	static u8 index;
	static u8 checksum;
	s16 position_x;

	if (index == 0)
	{
		if (byte == 0xAA)
		{
			frame[index++] = byte;
			checksum = byte;
		}
		return;
	}

	if (index == 1)
	{
		if (byte == 0x55)
		{
			frame[index++] = byte;
			checksum += byte;
		}
		else if (byte == 0xAA)
		{
			frame[0] = byte;
			checksum = byte;
		}
		else
		{
			index = 0;
		}
		return;
	}

	frame[index++] = byte;
	if (index < CAMERA_FRAME_SIZE)
	{
		checksum += byte;
		return;
	}

	/* The last byte is the checksum of the first 16 bytes. */
	if (checksum == frame[CAMERA_FRAME_SIZE - 1])
	{
		position_x = (s16)((u16)frame[4] | ((u16)frame[5] << 8));
		Camera_Ball_Valid = frame[2] ? 1 : 0;
		if (Camera_Ball_Valid)
			Camera_Ball_X = position_x;
		Camera_Frame_Sequence = frame[3];
	}

	/*
	 * Preserve a possible AA at the end of a malformed frame as the start of
	 * the next one, which makes the receiver recover without waiting a frame.
	 */
	if (byte == 0xAA)
	{
		frame[0] = byte;
		index = 1;
		checksum = byte;
	}
	else
	{
		index = 0;
	}

}

static void Camera_GetSnapshot(s16 *ball_x, u8 *ball_valid, u8 *sequence)
{
	/*
	 * USART2 has higher priority than TIM1. Take all related fields together
	 * so one control cycle cannot combine position from one frame with the
	 * sequence or validity bit from another.
	 */
	__disable_irq();
	*ball_x = Camera_Ball_X;
	*ball_valid = Camera_Ball_Valid;
	*sequence = Camera_Frame_Sequence;
	__enable_irq();
}

void Task2_Run(void)
{
	static BallControlState state = BALL_LOST;
	static BallDriveMode drive_mode = BALL_DRIVE_PD;
	static u8 last_sequence = 0xFF;
	static u8 position_ready;
	static u16 frame_age_ms = CAMERA_LOST_MS;
	static s16 last_ball_x;
	static s16 breakaway_start_x;
	static s8 drive_direction;
	static float ball_velocity;
	static float last_ball_velocity;
	static float ball_acceleration;
	static int last_pwm = SERVO_CENTER_PWM;
	static u8 centre_seen;
	static u8 first_positive_move_detected;
	static u8 first_positive_move_completed;
	u8 new_frame = 0;
	u8 camera_valid;
	u8 camera_sequence;
	s16 camera_x;
	s16 ball_x;
	float error;
	float raw_velocity;
	float raw_acceleration;
	float command;
	float acceleration_ff;
	float ball_distance;
	float stopping_distance;
	u8 brake_active;
	int requested_pwm;
	int pwm_delta;
	int pwm_step;

	Camera_GetSnapshot(&camera_x, &camera_valid, &camera_sequence);

	if (camera_sequence != last_sequence)
	{
		last_sequence = camera_sequence;
		new_frame = 1;
	}

	if (new_frame && camera_valid)
	{
		ball_x = camera_x;
		if (position_ready)
		{
			raw_velocity = ((float)(ball_x - last_ball_x) * 1000.0f) /
				(float)LimitInt(frame_age_ms, CONTROL_PERIOD_MS, CAMERA_LOST_MS);
			if (raw_velocity > BALL_VELOCITY_LIMIT_PX_S)
				raw_velocity = BALL_VELOCITY_LIMIT_PX_S;
			else if (raw_velocity < -BALL_VELOCITY_LIMIT_PX_S)
				raw_velocity = -BALL_VELOCITY_LIMIT_PX_S;
			ball_velocity = BALL_VELOCITY_FILTER * raw_velocity +
				(1.0f - BALL_VELOCITY_FILTER) * ball_velocity;
			raw_acceleration = ((ball_velocity - last_ball_velocity) * 1000.0f) /
				(float)LimitInt(frame_age_ms, CONTROL_PERIOD_MS, CAMERA_LOST_MS);
			if (raw_acceleration > BALL_ACCELERATION_LIMIT_PX_S2)
				raw_acceleration = BALL_ACCELERATION_LIMIT_PX_S2;
			else if (raw_acceleration < -BALL_ACCELERATION_LIMIT_PX_S2)
				raw_acceleration = -BALL_ACCELERATION_LIMIT_PX_S2;
			ball_acceleration = BALL_ACCELERATION_FILTER * raw_acceleration +
				(1.0f - BALL_ACCELERATION_FILTER) * ball_acceleration;
		}
		else
		{
			position_ready = 1;
			ball_velocity = 0.0f;
			last_ball_velocity = 0.0f;
			ball_acceleration = 0.0f;
		}
		last_ball_velocity = ball_velocity;
		last_ball_x = ball_x;
		frame_age_ms = 0;
	}
	else if (frame_age_ms < CAMERA_LOST_MS)
	{
		frame_age_ms += CONTROL_PERIOD_MS;
	}

	/*
	 * Short detector dropouts do not change the PWM. After 200 ms, centring
	 * the pendulum is safer than continuing with an obsolete ball position.
	 */
	if (!position_ready || frame_age_ms >= CAMERA_LOST_MS)
	{
		state = BALL_LOST;
		drive_mode = BALL_DRIVE_PD;
		drive_direction = 0;
		ball_velocity = 0.0f;
		last_ball_velocity = 0.0f;
		ball_acceleration = 0.0f;
		last_pwm = SERVO_CENTER_PWM;
		Position = SERVO_CENTER_PWM;
		TIM_SetCompare4(TIM4, SERVO_CENTER_PWM);
		return;
	}

	if (state == BALL_LOST)
	{
		state = BALL_TRACKING;
		drive_mode = BALL_DRIVE_PD;
		drive_direction = 0;
		last_pwm = SERVO_CENTER_PWM;
	}

	ball_x = camera_x;

	/*
	 * Arm while the ball is at O. On its first measured move toward positive
	 * camera X, hold the servo at its positive PWM limit.
	 */
	if (!first_positive_move_completed && !first_positive_move_detected)
	{
		if ((ball_x <= BALL_DEADBAND_PX) && (ball_x >= -BALL_DEADBAND_PX))
		{
			centre_seen = 1;
		}
		else if (centre_seen &&
			(ball_x > BALL_FIRST_POSITIVE_MOVE_PX) &&
			(ball_velocity > 0.0f))
		{
			first_positive_move_detected = 1;
			last_pwm = SERVO_PWM_MAX;
			Position = SERVO_PWM_MAX;
			TIM_SetCompare4(TIM4, SERVO_PWM_MAX);
			return;
		}
	}

	if (first_positive_move_detected)
	{
		/*
		 * The initial 900 PWM is only the launch action. As soon as the
		 * ball stops moving farther in +X, release control to PD so the
		 * predictive brake can stop it before it crosses O at high speed.
		 */
		if (ball_velocity <= 0.0f)
		{
			first_positive_move_detected = 0;
			first_positive_move_completed = 1;
		}
		else
		{
			last_pwm = SERVO_PWM_MAX;
			Position = SERVO_PWM_MAX;
			TIM_SetCompare4(TIM4, SERVO_PWM_MAX);
			return;
		}
	}

	/*
	 * A ball outside the holding zone that continues moving away from O must
	 * be driven back immediately. Apply the full opposite servo angle before
	 * the normal PD and predictive braking calculations.
	 */
	if (((ball_x > BALL_MAX_CORRECTION_PX) && (ball_velocity > 0.0f)) ||
		((ball_x < -BALL_MAX_CORRECTION_PX) && (ball_velocity < 0.0f)))
	{
		last_pwm = (ball_x > 0) ? SERVO_PWM_MAX : SERVO_PWM_MIN;
		Position = last_pwm;
		TIM_SetCompare4(TIM4, last_pwm);
		return;
	}

	error = -(float)ball_x;  /* The required target is always the centre O. */

	if ((error < BALL_DEADBAND_PX) && (error > -BALL_DEADBAND_PX))
	{
		error = 0.0f;
	}

	/*
	 * +/-0.6 cm is the preferred operating zone, not a stop-control zone.
	 * Use gentler gains near O so a ball resting off-centre returns to zero.
	 */
	if ((error <= BALL_SOFT_ZONE_PX) && (error >= -BALL_SOFT_ZONE_PX))
	{
		if (error >= 0.0f)
			command = BALL_CENTER_KP_POS * error -
				BALL_CENTER_KD_POS * ball_velocity;
		else
			command = BALL_CENTER_KP_NEG * error -
				BALL_CENTER_KD_NEG * ball_velocity;

		/* A small bias releases static friction only when the ball is slow. */
		if ((error > BALL_DEADBAND_PX) &&
			(ball_velocity < BALL_CENTER_STILL_PX_S) &&
			(ball_velocity > -BALL_CENTER_STILL_PX_S) &&
			(command < BALL_CENTER_MIN_CMD_POS))
		{
			command = BALL_CENTER_MIN_CMD_POS;
		}
		else if ((error < -BALL_DEADBAND_PX) &&
			(ball_velocity < BALL_CENTER_STILL_PX_S) &&
			(ball_velocity > -BALL_CENTER_STILL_PX_S) &&
			(command > -BALL_CENTER_MIN_CMD_NEG))
		{
			command = -BALL_CENTER_MIN_CMD_NEG;
		}
	}
	else if ((error <= BALL_GUARD_ZONE_PX) &&
		(error >= -BALL_GUARD_ZONE_PX))
	{
		if (error >= 0.0f)
			command = BALL_GUARD_KP_POS * error -
				BALL_GUARD_KD_POS * ball_velocity;
		else
			command = BALL_GUARD_KP_NEG * error -
				BALL_GUARD_KD_NEG * ball_velocity;

		if ((error > 0.0f) &&
			(ball_velocity < BALL_CENTER_STILL_PX_S) &&
			(ball_velocity > -BALL_CENTER_STILL_PX_S) &&
			(command < BALL_GUARD_MIN_CMD_POS))
		{
			command = BALL_GUARD_MIN_CMD_POS;
		}
		else if ((error < 0.0f) &&
			(ball_velocity < BALL_CENTER_STILL_PX_S) &&
			(ball_velocity > -BALL_CENTER_STILL_PX_S) &&
			(command > -BALL_GUARD_MIN_CMD_NEG))
		{
			command = -BALL_GUARD_MIN_CMD_NEG;
		}
	}
	else if (error >= 0.0f)
		command = BALL_KP_POS * error - BALL_KD_POS * ball_velocity;
	else
		command = BALL_KP_NEG * error - BALL_KD_NEG * ball_velocity;

	/*
	 * Measured acceleration predicts the next velocity increase. Oppose it
	 * before it becomes position error, with smaller gain farther from O.
	 */
	if ((error <= BALL_SOFT_ZONE_PX) && (error >= -BALL_SOFT_ZONE_PX))
		acceleration_ff = BALL_CENTER_ACC_FF * ball_acceleration;
	else if ((error <= BALL_GUARD_ZONE_PX) &&
		(error >= -BALL_GUARD_ZONE_PX))
		acceleration_ff = BALL_GUARD_ACC_FF * ball_acceleration;
	else
		acceleration_ff = BALL_ACC_FF * ball_acceleration;
	command -= acceleration_ff;

	/*
	 * Start braking before O when the predicted stopping distance reaches the
	 * remaining distance to the +/-1 cm holding zone. This prevents a fast
	 * ball from crossing O before the servo can reverse the platform.
	 */
	brake_active = 0;
	if ((ball_velocity >= BALL_BRAKE_SPEED_PX_S) ||
		(ball_velocity <= -BALL_BRAKE_SPEED_PX_S))
	{
		ball_distance = (ball_x >= 0) ? (float)ball_x : -(float)ball_x;
		stopping_distance = (ball_velocity * ball_velocity) /
			(2.0f * BALL_BRAKE_DECEL_PX_S2);
		if (((ball_x * ball_velocity) < 0.0f) &&
			((stopping_distance + BALL_HOLD_ZONE_PX) >= ball_distance))
		{
			brake_active = 1;
		}
		if (ball_distance <= BALL_HOLD_ZONE_PX)
		{
			brake_active = 1;
		}
	}
	if (brake_active)
	{
		command -= BALL_BRAKE_KD * ball_velocity;
	}

	/*
	 * A large initial tilt overcomes static friction; after movement starts,
	 * PD control resumes with a smaller rolling command and less overshoot.
	 */
	if (((error <= BALL_TOLERANCE_PX) &&
		(error >= -BALL_TOLERANCE_PX)))
	{
		drive_mode = BALL_DRIVE_PD;
		drive_direction = 0;
	}
	else if (((drive_mode == BALL_DRIVE_PD) &&
		((error > BALL_RESTART_PX) || (error < -BALL_RESTART_PX))) ||
		((error > BALL_RESTART_PX) && (drive_direction < 0)) ||
		((error < -BALL_RESTART_PX) && (drive_direction > 0)))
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
		if ((ball_velocity < BALL_MOVE_EXIT_PX_S) &&
			(ball_velocity > -BALL_MOVE_EXIT_PX_S))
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

	pwm_step = SERVO_PWM_STEP;
	if (brake_active ||
		(ball_velocity >= BALL_BRAKE_SPEED_PX_S) ||
		(ball_velocity <= -BALL_BRAKE_SPEED_PX_S))
	{
		pwm_step = SERVO_FAST_PWM_STEP;
	}
	pwm_delta = LimitInt(requested_pwm - last_pwm,
		-pwm_step, pwm_step);
	last_pwm += pwm_delta;
	Position = last_pwm;
	TIM_SetCompare4(TIM4, last_pwm);
}
