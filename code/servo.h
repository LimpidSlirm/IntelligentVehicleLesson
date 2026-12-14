#ifndef SERVO_H
#define SERVO_H

#include "zf_common_headfile.h"

#define SERVO_ANGLE_MIN       (0)
#define SERVO_ANGLE_MAX       (180)
#define SERVO_NEUTRAL_ANGLE   (90)

/* These defaults are common analog-servo values; verify them for the device. */
#define SERVO_PULSE_MIN_US    (500U)
#define SERVO_PULSE_MAX_US    (2500U)

/* Degrees moved per servo_update() call. 60 deg means the ramp is effectively
 * removed: the target pulse is applied within one 10 ms tick, so any remaining
 * slowness comes from the servo or its supply, not from this software. */
#define SERVO_SLEW_STEP_DEG   (60)

void servo_init(void);
void servo_set_angle(int16 angle);
void servo_center(void);
void servo_update(void);
void servo_hold(void);
int16 servo_get_target_angle(void);
int16 servo_get_current_angle(void);

#endif
