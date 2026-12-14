#include "speed.h"
#include "motor.h"
#include "odometry.h"
#include "pid.h"

#pragma section all "cpu0_dsram"

#define SPEED_CONTROL_LEFT_FEEDBACK_SIGN   (-1)
#define SPEED_CONTROL_RIGHT_FEEDBACK_SIGN  (-1)

/* Gains are scaled by PID_GAIN_SCALE. The encoder resolution is only about
 * 14 counts per 10 ms at 80% duty, so a plain PID on counts cannot produce
 * enough duty. Instead the loop uses a feed-forward duty for the target plus a
 * proportional trim on the speed error. */
#define SPEED_CONTROL_KP  (200000)  /* 200 duty per count of error */
#define SPEED_CONTROL_KI  (0)
#define SPEED_CONTROL_KD  (0)

/* Duty that produced about 14 counts / 10 ms in testing: 8000 / 14. */
#define SPEED_CONTROL_DUTY_PER_COUNT (570)

/* Smallest duty applied while a non-zero target is active, so the wheels
 * actually break away from standstill. */
#define SPEED_CONTROL_MIN_DRIVE (600)

static pid_controller_t left_pid;
static pid_controller_t right_pid;
static volatile int16 left_target;
static volatile int16 right_target;
static volatile int16 left_measurement;
static volatile int16 right_measurement;
static volatile int16 left_output;
static volatile int16 right_output;
static volatile int16 left_raw;
static volatile int16 right_raw;

void speed_control_set_command(const motion_command_t *command)
{
    if(command == 0)
    {
        return;
    }

    if(command->enable == 0U || command->safety_stop != 0U)
    {
        left_target = 0;
        right_target = 0;
    }
    else
    {
        left_target = command->left_target;
        right_target = command->right_target;
    }
}

void speed_control_get_feedback(motion_feedback_t *feedback)
{
    if(feedback == 0)
    {
        return;
    }

    feedback->left_measurement = left_measurement;
    feedback->right_measurement = right_measurement;
    feedback->left_output = left_output;
    feedback->right_output = right_output;
    feedback->feedback_valid = 1U;
}

static int16 speed_control_apply_sign(int16 value, int32 sign)
{
    return (sign < 0) ? (int16)-value : value;
}

/* Keep a minimum duty in the direction of travel while a target is active, and
 * never exceed the motor's duty limit. */
static int32 speed_control_limit_duty(int32 output, int16 target)
{
    if(target > 0)
    {
        if(output < SPEED_CONTROL_MIN_DRIVE)
        {
            output = SPEED_CONTROL_MIN_DRIVE;
        }
    }
    else if(target < 0)
    {
        if(output > -SPEED_CONTROL_MIN_DRIVE)
        {
            output = -SPEED_CONTROL_MIN_DRIVE;
        }
    }
    else
    {
        return 0;
    }

    if(output > MOTOR_SPEED_MAX)
    {
        output = MOTOR_SPEED_MAX;
    }
    if(output < -MOTOR_SPEED_MAX)
    {
        output = -MOTOR_SPEED_MAX;
    }
    return output;
}

void speed_control_init(void)
{
    encoder_dir_init(TIM5_ENCODER,
                     TIM5_ENCODER_CH1_P10_3,
                     TIM5_ENCODER_CH2_P10_1);
    encoder_dir_init(TIM6_ENCODER,
                     TIM6_ENCODER_CH1_P20_3,
                     TIM6_ENCODER_CH2_P20_0);
    encoder_clear_count(TIM5_ENCODER);
    encoder_clear_count(TIM6_ENCODER);

    pid_init(&left_pid, SPEED_CONTROL_KP, SPEED_CONTROL_KI,
             SPEED_CONTROL_KD, -MOTOR_SPEED_MAX, MOTOR_SPEED_MAX);
    pid_init(&right_pid, SPEED_CONTROL_KP, SPEED_CONTROL_KI,
             SPEED_CONTROL_KD, -MOTOR_SPEED_MAX, MOTOR_SPEED_MAX);

    left_target = 0;
    right_target = 0;
    left_measurement = 0;
    right_measurement = 0;
    left_output = 0;
    right_output = 0;
}

void speed_control_set_target(int16 new_left_target, int16 new_right_target)
{
    motion_command_t command;

    command.left_target = new_left_target;
    command.right_target = new_right_target;
    command.enable = 1U;
    command.safety_stop = 0U;
    speed_control_set_command(&command);
}

void speed_control_update(void)
{
    int16 left_count;
    int16 right_count;
    int32 left_result;
    int32 right_result;

    left_count = encoder_get_count(TIM5_ENCODER);
    right_count = encoder_get_count(TIM6_ENCODER);
    encoder_clear_count(TIM5_ENCODER);
    encoder_clear_count(TIM6_ENCODER);

    left_raw = left_count;
    right_raw = right_count;

    left_measurement = speed_control_apply_sign(
        left_count, SPEED_CONTROL_LEFT_FEEDBACK_SIGN);
    right_measurement = speed_control_apply_sign(
        right_count, SPEED_CONTROL_RIGHT_FEEDBACK_SIGN);

    /* 编码器已在本函数开头清零，增量只有这一处能拿到，所以里程计必须
     * 在这里喂。手推车（目标速度为 0）时同样会累计，方便标定系数。 */
    odometry_update(left_measurement, right_measurement);

    if(left_target == 0)
    {
        pid_reset(&left_pid);
        left_result = 0;
    }
    else
    {
        left_result = ((int32)left_target * SPEED_CONTROL_DUTY_PER_COUNT)
                    + pid_update(&left_pid, left_target, left_measurement);
    }

    if(right_target == 0)
    {
        pid_reset(&right_pid);
        right_result = 0;
    }
    else
    {
        right_result = ((int32)right_target * SPEED_CONTROL_DUTY_PER_COUNT)
                     + pid_update(&right_pid, right_target, right_measurement);
    }

    left_result  = speed_control_limit_duty(left_result, left_target);
    right_result = speed_control_limit_duty(right_result, right_target);

    left_output = (int16)left_result;
    right_output = (int16)right_result;
    motor_set(left_output, right_output);
}

int16 speed_control_get_left_target(void)
{
    return left_target;
}

int16 speed_control_get_right_target(void)
{
    return right_target;
}

int16 speed_control_get_left_measurement(void)
{
    return left_measurement;
}

int16 speed_control_get_right_measurement(void)
{
    return right_measurement;
}

int16 speed_control_get_left_output(void)
{
    return left_output;
}

int16 speed_control_get_right_output(void)
{
    return right_output;
}

int16 speed_control_get_left_raw(void)
{
    return left_raw;
}

int16 speed_control_get_right_raw(void)
{
    return right_raw;
}

#pragma section all restore
