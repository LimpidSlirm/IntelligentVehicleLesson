#include "odometry.h"
#include "servo.h"
#include "zf_common_headfile.h"
#include "zf_device_imu660ra.h"

#include <math.h>

#pragma section all "cpu0_dsram"

/* IMU 航向：陀螺仪直接测角速度，比"视觉曲率 x 里程"准一个数量级。
 * 优先级 IMU > 视觉曲率 > 舵机模型。 */
#define ODOMETRY_IMU_DT             (0.01f)     /* 10 ms 积分一次 */
#define ODOMETRY_IMU_SIGN           (1)         /* 车左转时 gyro_z 应为正，反了改 -1 */
#define ODOMETRY_IMU_ZERO_SAMPLES   (200)
#define ODOMETRY_IMU_TRIES          (3)         /* 开机自检重试次数 */
/* 外接 IMU 的杜邦线接触不良时，SPI 读回来是全 0 或全 FF（-1）。静态的陀螺仪
 * 三轴不可能一 bit 不差地卡住，连续 100 拍（1 s）这样就判掉线，退回视觉曲率。 */
#define ODOMETRY_IMU_DEAD_TICKS     (100U)

/* 1 个舵机角度单位 ≈ 0.28° 前轮转角。
 * 来源：舵机 140（偏离中位 50）实测最小转弯半径 0.58 m，
 * delta = atan(0.145/0.58) = 14.0°，14.0 / 50 ≈ 0.28。 */
#define ODOMETRY_SERVO_UNIT_DEG     (0.28f)

/* 前轮转角小于这个值时不采信自行车模型：tan(delta) 接近 0、除以轴距后
 * 对零漂极敏感，此时改用左右轮差更稳。 */
#define ODOMETRY_BICYCLE_MIN_DEG    (2.0f)

/* 舵机角增大的方向与"车向左转"是否一致。实车验证：车左转时 T 应变正；
 * 若实测相反，把这里改成 -1，地图立刻从镜像/乱缠变正常。 */
#define ODOMETRY_STEER_SIGN         (1)

/* 航向整体增益。实测"车实际转 90°、T 只显示 50°"，说明模型少算了 1.8 倍
 * （舵机角->前轮转角的 0.28°/单位 偏小，或最小半径估计偏大）。
 * 用它一次校准：gain = 实际转角 / 显示转角。 */
#define ODOMETRY_HEADING_GAIN       (1.8f)

#define ODOMETRY_RAD_PER_DEG        (0.017453293f)

static odometry_pose_t odometry_pose;
static float path_kappa;
static uint8 path_kappa_valid;
static uint8 imu_ready;
static uint16 imu_dead_ticks;
static float imu_bias_dps;
static float imu_rate_dps;          // 最近一次扣完零偏的角速度，回传用

/* 读一次陀螺；读回来全是 0 或全是 -1（0xFFFF）说明 SPI 上没人应答。 */
static uint8 odometry_gyro_sample(float *rate_dps)
{
    imu660ra_get_gyro();

    if(((0 == imu660ra_gyro_x) && (0 == imu660ra_gyro_y) && (0 == imu660ra_gyro_z))
       || ((-1 == imu660ra_gyro_x) && (-1 == imu660ra_gyro_y) && (-1 == imu660ra_gyro_z)))
    {
        if(imu_dead_ticks < ODOMETRY_IMU_DEAD_TICKS)
        {
            imu_dead_ticks++;
        }
        if(imu_dead_ticks >= ODOMETRY_IMU_DEAD_TICKS)
        {
            return 0U;
        }
    }
    else
    {
        imu_dead_ticks = 0U;
    }

    *rate_dps = imu660ra_gyro_transition(imu660ra_gyro_z);
    return 1U;
}

/* 一次尝试：初始化 IMU 并标定零偏（车必须静止）。 */
static uint8 odometry_imu_probe(void)
{
    int16 index;
    float sum = 0.0f;

    imu_ready = 0U;
    if(0 != imu660ra_init())
    {
        return 0U;
    }

    /* 接线松的时候自检/配置有可能碰巧通过，但数据寄存器读回来全是 0 或 FF。
     * 静止时的加速度至少有一个轴接近 ±1 g，用它确认芯片真的在回数据。 */
    imu660ra_get_acc();
    if(((0 == imu660ra_acc_x) && (0 == imu660ra_acc_y) && (0 == imu660ra_acc_z))
       || ((-1 == imu660ra_acc_x) && (-1 == imu660ra_acc_y) && (-1 == imu660ra_acc_z)))
    {
        return 0U;
    }
    imu_dead_ticks = 0U;

    for(index = 0; (int16)ODOMETRY_IMU_ZERO_SAMPLES > index; index++)
    {
        imu660ra_get_gyro();
        sum += imu660ra_gyro_transition(imu660ra_gyro_z);
        system_delay_ms(1);
    }
    imu_bias_dps = sum / (float)ODOMETRY_IMU_ZERO_SAMPLES;
    imu_ready = 1U;
    return 1U;
}

/* 初始化 IMU 并标定零偏（车必须静止）。失败返回 0，里程计自动退回视觉曲率。
 * 自检（读芯片 ID）在上电瞬间偶尔读不到，一次失败就退回视觉曲率代价太大
 * （曲率在弯里会少算十几度），所以连续试几次。 */
uint8 odometry_imu_init(void)
{
    uint8 attempt;

    for(attempt = 0U; attempt < ODOMETRY_IMU_TRIES; attempt++)
    {
        if(0U != odometry_imu_probe())
        {
            return 1U;
        }
        system_delay_ms(100);
    }
    return 0U;
}

/* 运行中补一次开机失败的 IMU（车必须静止）。成功后就切回陀螺仪航向。 */
uint8 odometry_imu_retry(void)
{
    if(imu_ready != 0U)
    {
        return 1U;
    }
    return odometry_imu_probe();
}

uint8 odometry_imu_ready(void)
{
    return imu_ready;
}

float odometry_get_gyro_dps(void)
{
    return imu_rate_dps;
}

void odometry_set_path_curvature(float kappa, uint8 valid){
    /* 限幅：环道半径 0.30 m 对应 3.33 /m，所以上限放到 4.0 才能留下环。
     * 再大的值当作无效，否则一帧错点就能把航向甩飞。 */
    if((valid != 0U) && (fabsf(kappa) <= 4.0f))
    {
        path_kappa = kappa;
        path_kappa_valid = 1U;
    }
    else
    {
        path_kappa_valid = 0U;
    }
}

/* 角度归一到 [-pi, pi]。用 while 不用 fmodf：增量很小，最多循环一次。 */
static float odometry_wrap_angle(float angle)
{
    while(angle > 3.14159265f)
    {
        angle -= 6.28318531f;
    }
    while(angle < -3.14159265f)
    {
        angle += 6.28318531f;
    }
    return angle;
}

void odometry_reset(void)
{
    odometry_pose.x = 0.0f;
    odometry_pose.y = 0.0f;
    odometry_pose.theta = 0.0f;
    odometry_pose.theta_unwrapped = 0.0f;
    odometry_pose.left_total = 0;
    odometry_pose.right_total = 0;
}

void odometry_init(void)
{
    odometry_reset();
}

void odometry_update(int16 left_delta, int16 right_delta)
{
    float left_m;
    float right_m;
    float distance;
    float delta_theta;
    float mid_theta;
    float wheel_deg;

    odometry_pose.left_total += left_delta;
    odometry_pose.right_total += right_delta;

    /* counts -> 米。两轮各自的行程，中心行程取平均。 */
    left_m  = (float)left_delta  / ODOMETRY_COUNTS_PER_METER;
    right_m = (float)right_delta / ODOMETRY_COUNTS_PER_METER;
    distance = (left_m + right_m) * 0.5f;

    /* 航向有两个来源，按前轮转角切换：
     *   转弯（|delta| 够大）用自行车模型 dtheta = ds * tan(delta) / L，
     *       这是转向车真正的运动学，受后轮打滑影响小；
     *   直行时 tan(delta) 趋零、对舵机中位误差极敏感，改用左右轮差。 */
    wheel_deg = ((float)servo_get_current_angle()
                 - (float)SERVO_NEUTRAL_ANGLE) * ODOMETRY_SERVO_UNIT_DEG
                * (float)ODOMETRY_STEER_SIGN;

    if(imu_ready != 0U)
    {
        float raw_dps;

        /* 陀螺仪优先级最高：直接测角速度，不依赖赛道是否可见。 */
        if(0U != odometry_gyro_sample(&raw_dps))
        {
            /* 零偏只在开机标定一次，跑一会儿温漂就会让直道也慢慢转。
             * 两轮都不动且读数本来就贴近当前零偏时才更新：手推转圈时两轮
             * 同样是 0，但那时读数是真的在转，绝不能拿来当零偏吸收掉。 */
            if((0 == left_delta) && (0 == right_delta) &&
               (fabsf(raw_dps - imu_bias_dps) < 3.0f))
            {
                imu_bias_dps += (raw_dps - imu_bias_dps) * 0.02f;
            }

            imu_rate_dps = (raw_dps - imu_bias_dps) * (float)ODOMETRY_IMU_SIGN;
            delta_theta = imu_rate_dps * ODOMETRY_IMU_DT * 0.017453293f;
        }
        else
        {
            /* 掉线：这一拍按不转算，之后的拍子退回视觉曲率，等车停了再重试。 */
            imu_ready = 0U;
            imu_rate_dps = 0.0f;
            delta_theta = 0.0f;
        }
    }
    else if(path_kappa_valid != 0U)
    {
        /* 曲率来自视觉（直接观测），最可信。 */
        delta_theta = path_kappa * distance;
    }
    else if(fabsf(wheel_deg) >= ODOMETRY_BICYCLE_MIN_DEG)
    {
        delta_theta = distance
                    * tanf(wheel_deg * ODOMETRY_RAD_PER_DEG)
                    / ODOMETRY_WHEELBASE_M
                    * ODOMETRY_HEADING_GAIN;
    }
    else
    {
        /* 直行不再用左右轮差：后轮中心距实测 60 mm（比轮径 130 mm 还小，
         * 物理上只能是"单轴双轮紧贴"，差速计数的量化噪声被除以 0.06 后
         * 每个 10 ms 能编出 0.5°，直道必然乱旋。直行就当航向不变。 */
        delta_theta = 0.0f;
    }

    /* 用本步的中点航向积分：直行时与旧航向等价，转弯时少半个步长的误差。 */
    mid_theta = odometry_pose.theta + (delta_theta * 0.5f);
    odometry_pose.x += distance * cosf(mid_theta);
    odometry_pose.y += distance * sinf(mid_theta);
    odometry_pose.theta = odometry_wrap_angle(odometry_pose.theta + delta_theta);
    odometry_pose.theta_unwrapped += delta_theta;
}

void odometry_get_pose(odometry_pose_t *pose)
{
    uint32 interrupt_state;

    if(pose == 0)
    {
        return;
    }

    /* odometry_update() 在 10 ms 中断里改写同一个结构体，直接赋值可能被中断
     * 插入而拷到"新 x + 旧 theta"的组合。拷贝期间关中断，保证是同一帧快照。 */
    interrupt_state = interrupt_global_disable();
    *pose = odometry_pose;
    interrupt_global_enable(interrupt_state);
}

#pragma section all restore
