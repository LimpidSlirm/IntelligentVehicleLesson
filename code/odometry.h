#ifndef ODOMETRY_H
#define ODOMETRY_H

#include "zf_common_typedef.h"

/* 差分里程计：只用左右编码器增量推算车体位姿 (x, y, theta)。
 *
 * 输入来自 speed.c 每 10 ms 读到的增量 counts（已在那边做过符号修正），
 * 所以本模块不碰编码器硬件，只做积分，也不影响现有的速度环与舵机环。
 *
 * 两个系数必须实测后填入，否则位置全是错的：
 *   ODOMETRY_COUNTS_PER_METER  直推 1 m，把 left_total/right_total 的增量除以米数
 *   ODOMETRY_TRACK_WIDTH_M     两轮中心距，卷尺量
 *
 * 已知限制（不是实现问题，是模型问题）：
 *   没有陀螺仪，航向完全靠左右轮差推算。打滑、单轮悬空、原地打角都会让
 *   theta 直接跑偏，连续几圈必然发散。要真正可用，后续应接 IMU963RA 用
 *   陀螺仪积分航向，这里只保留位姿接口，将来换数据源不用改调用方。
 */
#define ODOMETRY_COUNTS_PER_METER   (1800.0f)
/* 两后轮**中心**间距。60 mm 是轮间的空档，不是中心距，用它当分母会把
 * 1 个 count 的左右差放大成 0.5°/10ms，直道也会被算成急转。 */
#define ODOMETRY_TRACK_WIDTH_M      (0.14f)

/* 轮半径 65 mm，只用于交叉校验和速度换算，不参与积分本身
 * （积分只需要 COUNTS_PER_METER 与轮距）。
 *
 *   轮周长        = 2 * pi * 0.065 = 0.4084 m
 *   一圈 counts   = 1800 * 0.4084  = 735
 *   每个 count    = 0.556 mm
 *
 * 735 counts/圈与"720 线编码器"几乎吻合（720 / 0.4084 = 1763 counts/m），
 * 说明 1800 这个数自洽。若实测推 1 m 得到明显偏离 1800 的值，
 * 优先怀疑这个换算，而不是轮半径。
 *
 * 速度换算：速度环目标 12 counts/10 ms -> 0.667 m/s（约 2.4 km/h）。
 */
#define ODOMETRY_WHEEL_RADIUS_M     (0.065f)
#define ODOMETRY_COUNTS_TO_MPS(c)   ((float)(c) * 100.0f / ODOMETRY_COUNTS_PER_METER)

/* 轴距 145 mm（前轴中心到后轴中心）。差分模型本身不用它，
 * 留给"舵机角 -> 前轮转角 -> dtheta = v*tan(delta)/L"的 Ackermann 融合用，
 * 那一版还没写。 */
#define ODOMETRY_WHEELBASE_M        (0.145f)

/* 实车实测（舵机打满 140、两侧轮同速画圈）：圆圈直径 1.16 m，即最小转弯半径
 * 约 0.58 m。结合轴距反推前轮最大转角：delta = atan(L / R) = atan(0.145/0.58)
 * ≈ 14.0°，对应舵机限幅两端（90 ± 50），即 **1 个舵机单位 ≈ 0.28° 前轮转角**。
 * Ackermann 融合用：dtheta = v * tan(delta) / L。 */
#define ODOMETRY_MIN_TURN_RADIUS_M  (0.58f)
#define ODOMETRY_MAX_WHEEL_ANGLE_DEG (14.0f)

/* 位姿。x 沿起步时车头方向，y 指向车的左侧，theta 逆时针为正。 */
typedef struct
{
    float x;                                            /* m */
    float y;                                            /* m */
    float theta;                                        /* rad，[-pi, pi] */
    float theta_unwrapped;                              /* rad，累计不折叠，可超 ±2pi */
    int32 left_total;                                   /* 左轮累计 counts（带符号，前进为正） */
    int32 right_total;                                  /* 右轮累计 counts */
} odometry_pose_t;

/* 清零位姿与累计量。上电静态变量已是 0，按键重定位时再调。 */
void odometry_init(void);
void odometry_reset(void);

/* 每 10 ms 由 speed_control_update() 调用，传左右轮的带符号增量。 */
void odometry_update(int16 left_delta, int16 right_delta);

/* 视觉给的路径曲率（1/m，左转为正），由 app 每帧更新一次。
 * 有效时航向改成 dtheta = kappa * ds —— 曲率是**直接观测**，
 * 不像舵机角那样只是指令，也不受打滑影响。valid=0 时退回舵机模型。 */
void odometry_set_path_curvature(float kappa, uint8 valid);

/* 初始化 IMU660RA 并标定陀螺仪零偏（调用时车必须静止）。
 * 返回 1 = 可用，此后航向由陀螺仪积分；返回 0 = 退回视觉曲率。 */
uint8 odometry_imu_init(void);

/* 运行中补一次开机失败的自检（调用时车必须静止，阻塞约 0.2~0.5 s）。 */
uint8 odometry_imu_retry(void);

/* 是否已经用上陀螺仪（TFT / 回传里显示用）。 */
uint8 odometry_imu_ready(void);

/* 最近一次积分时用的角速度（已扣零偏，单位 deg/s，左转为正）。
 * 随点云包回传，PC 端据此判定零偏漂移和航向符号是否反了，
 * 不需要人读屏幕。 */
float odometry_get_gyro_dps(void);

/* 取当前位姿的副本（结构体一次拷完，避免调用方读到一半被中断改写）。 */
void odometry_get_pose(odometry_pose_t *pose);

#endif
