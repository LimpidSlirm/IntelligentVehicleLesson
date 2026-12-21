#ifndef CONTROL_H
#define CONTROL_H

#include "zf_common_headfile.h"

/* 巡线速度目标，单位与 speed_control 一致：每 10 ms 编码器计数。
 * 实测 80% 占空比时约 14 counts/10 ms，所以这里的量级是「十几」而不是上千。
 * 换舵机后打角变小、车跑得偏快，目标速度从 12 降到 10 再降到 8（约减速 33%）。 */
#define CONTROL_SPEED_TARGET    (8)

/* 转向 PID 增益，按 PID_GAIN_SCALE(1000) 缩放，需要在车上整定。
 * 换新舵机后打角行程变大，原 3000/20/300 在弯里甩尾过大，降为 1200/8/120：
 * Kp = 1200 表示偏差 10 像素给 12°，偏差 42 像素以上才打满行程。
 * Kd 用误差变化率提前阻尼：偏差每帧变化 10 像素约多给 1.2°。
 * 还甩尾就继续往 1000 降；弯转不过来再加回 1500~2000。 */
#define CONTROL_STEER_KP        (1200)
#define CONTROL_STEER_KI        (8)
#define CONTROL_STEER_KD        (120)

/* 正号表示：中线偏右（OFFS>0）时舵机角度增大。实测本车相反，故取 -1。 */
#define CONTROL_STEER_SIGN      (-1)

/* 差速转向：按转向偏离中位的角度差给左右轮加减速。
 * CONTROL_DIFF_PER_DEG 以千分之一计数为单位：20 表示每偏离 1° 差 0.02 counts，
 * 偏离 30° 即内外轮各差 6 counts（目标速度约 12 counts/10 ms）。
 * CONTROL_DIFF_SIGN 用于纠正差速方向：+1 表示「角度增大时右轮加速」。 */
#define CONTROL_DIFF_PER_DEG    (20)
#define CONTROL_DIFF_SIGN       (1)

/* 弯里左轮（内轮）减速的不对称系数（百分比）：左轮阻尼偏大，
 * 目标 - diff 里的 diff 只取 CONTROL_DIFF_LEFT_PCT%，右轮加速仍是 100%。 */
#define CONTROL_DIFF_LEFT_PCT   (75)

/* 初始化：舵机回中、电机停、闭环默认关闭（上电不会自己跑）。 */
void control_init(void);

/* 打开/关闭闭环。打开时清 PID 并回中；关闭时立即停车并回中。 */
void control_enable(uint8 on);

/* 当前是否处于闭环运行状态。 */
uint8 control_is_enabled(void);

/* 每帧调用：center_offset 为中线相对画面中心的像素偏差。 */
/* line_valid 为 0（丢线）时立即停车并退出闭环。 */
void control_update(int16 center_offset, uint8 line_valid);

/* 路口专用：清 PID、舵机回正、左右轮同速直行。 */
void control_hold_straight(void);

/* 供 TFT 显示用。 */
int16 control_get_angle(void);
int16 control_get_error(void);

#endif
