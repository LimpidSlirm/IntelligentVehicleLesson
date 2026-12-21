#include "control.h"
#include "chassis.h"
#include "pid.h"

#pragma section all "cpu0_dsram"

static pid_controller_t steer_pid;
static uint8 control_running;
static int16 control_angle;
static int16 control_error;

void control_init(void)
{
    /* 输出是相对中位的角度增量，因此限幅取到转向行程的两端。 */
    pid_init(&steer_pid,
             CONTROL_STEER_KP, CONTROL_STEER_KI, CONTROL_STEER_KD,
             CHASSIS_STEERING_MIN - CHASSIS_STEERING_NEUTRAL,
             CHASSIS_STEERING_MAX - CHASSIS_STEERING_NEUTRAL);

    control_running = 0U;
    control_angle = CHASSIS_STEERING_NEUTRAL;
    control_error = 0;

    chassis_center_steering();
    chassis_stop_immediate();
}

void control_enable(uint8 on)
{
    if(on != 0U)
    {
        pid_reset(&steer_pid);
        control_error = 0;
        control_angle = CHASSIS_STEERING_NEUTRAL;
        chassis_center_steering();
        control_running = 1U;
    }
    else
    {
        control_running = 0U;
        chassis_stop_immediate();
        chassis_center_steering();
        control_angle = CHASSIS_STEERING_NEUTRAL;
        control_error = 0;
    }
}

uint8 control_is_enabled(void)
{
    return control_running;
}

void control_update(int16 center_offset, uint8 line_valid)
{
    int32 output;

    if(0U == control_running)
    {
        return;
    }

    /* 丢线不猜方向：停车并退出闭环，需要重新按键启动。 */
    if(0U == line_valid)
    {
        control_enable(0U);
        return;
    }

    control_error = (int16)(center_offset * CONTROL_STEER_SIGN);
    output = pid_update(&steer_pid, (int32)control_error, 0);

    control_angle = (int16)(CHASSIS_STEERING_NEUTRAL + output);
    chassis_set_steering_angle(control_angle);

    /* 差速：内轮减、外轮加，量值与舵机偏离中位的角度成正比。
     * 增益按千分之一计数换算，避免在十几 counts 的量级上直接乘出上千。
     * 左轮减速按 CONTROL_DIFF_LEFT_PCT 打折：实测左轮被减速的阻尼偏大。 */
    {
        int32 diff = ((int32)(control_angle - CHASSIS_STEERING_NEUTRAL)
                      * CONTROL_DIFF_PER_DEG * CONTROL_DIFF_SIGN) / 100;
        int32 left_diff = diff;

        if(diff > 0)
        {
            left_diff = (diff * CONTROL_DIFF_LEFT_PCT) / 100;
        }
        int32 left = (int32)CONTROL_SPEED_TARGET - left_diff;
        int32 right = (int32)CONTROL_SPEED_TARGET + diff;

        if(left < 0)
        {
            left = 0;
        }
        if(right < 0)
        {
            right = 0;
        }

        chassis_set_wheel_speed((int16)left, (int16)right);
    }
}

int16 control_get_angle(void)
{
    return control_angle;
}

void control_hold_straight(void)
{
    if(0U == control_running)
    {
        return;
    }

    /* 路口直行：清掉 PID 状态，避免带着进路口前的积分/微分继续偏。 */
    pid_reset(&steer_pid);
    control_error = 0;
    control_angle = CHASSIS_STEERING_NEUTRAL;

    chassis_set_steering_angle(control_angle);
    chassis_set_wheel_speed(CONTROL_SPEED_TARGET, CONTROL_SPEED_TARGET);
}

int16 control_get_error(void)
{
    return control_error;
}

#pragma section all restore
