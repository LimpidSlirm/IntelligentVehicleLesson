#include "app.h"
#include "app_config.h"
#include "chassis.h"
#include "control.h"
#include "ipm.h"
#include "key.h"
#include "motor.h"
#include "odometry.h"
#include "seekfree_assistant.h"
#include "servo.h"
#include "speed.h"
#include "vision.h"
#include "wifi_spi.h"
#include "zf_device_mt9v03x.h"

#pragma section all "cpu0_dsram"

// 6x8 font: 128 x 160 portrait, 21 characters per line.
#define TFT_DEBUG_LINE_HEIGHT   (10U)
#define TFT_DEBUG_LINE_CHARS    (21U)

// Binary frame preview. The panel stays in its default portrait orientation,
// so the usable area is 128 x 160 and the 188x120 frame is scaled to 128x40.
// 高度压到 40 是为了给第 11 行（y=110）的逆透视读数腾出干净的文字行。
#define APP_PREVIEW_X           (0U)
#define APP_PREVIEW_Y           (70U)
#define APP_PREVIEW_W           (128U)
#define APP_PREVIEW_H           (40U)

// Status text is redrawn through per-character SPI writes, so refresh it only
// every N frames instead of on every change.
#define APP_PREVIEW_ENABLE      (0)     /* 0 = 关掉底部预览图，让 7~10 行文字可见 */
#define APP_STATUS_DIV          (30U)

// Rows counted from the bottom of the frame by the centreline pass.
#define APP_CENTER_ROWS         (80U)

// How many bottom rows may be used to pick the edge-walk seeds. Bottom rows
// often carry reflections or noise; a bad seed starts the walk mid-frame.
#define APP_SEED_ROWS           (6U)

// The 128x80 preview costs more SPI time than everything else in the loop, and
// it delays the steering update. Redraw the picture only every N frames while
// the overlay points stay live every frame.
#define APP_TFT_IMAGE_DIV       (3U)

// 十字或 T 字路口：横向赛道会把某一侧边线一直连到图像边界，中线因此被拉向
// 一侧，表现为在路口乱拐。判据必须看“不对称”：一侧贴边、另一侧还停在画面
// 另一半，才说明多出来的是横向赛道。左右同时贴边是正常宽直道，不能算路口。
// 判为路口时保持上一帧的转向，但速度照常下发（否则车会直接停住）。
#define APP_CROSS_EDGE_MARGIN   (2)

// 种子行（底 6 行里选出来的那一行）的左右种子点至少隔这么多像素才算
// “一条赛道”。否则底行只剩一小块白斑（车斜着看、车头出了赛道）时，
// 空白带边缘贴着边界就会触发下面的“贴边”判据，直道被误判成路口。
#define APP_CROSS_MIN_SEED_W    (40)

// 远处行（底行往上 APP_ERROR_ROW_FAR 行）的赛道宽度超过近处行的这个百分比，
// 就认为横向多了赛道。150 表示宽 1.5 倍以上即判路口。
#define APP_CROSS_WIDEN_PCT     (150)

// 实测（12-14）：直道 远行宽 ≈160，路口 远行宽 ≈180（近处无成对边界）。
// 所以门槛取 170：只有远行左右两条边都在、且接近满画面宽才算路口。
// 原来写 120 太松——远行只看到一条边时，r-(-1) 的算术会算出 ≥120 的假宽度。
#define APP_CROSS_MIN_FAR_W     (170)

// Steering error is a weighted blend of centreline points above the bottom
// row. Using the bottom row alone reacts only once the corner is already under
// the car, which shows up as a late turn-in. Weights apply to the rows 0, 20
// and 40 above the bottom: near:mid:far = 3:2:1.
#define APP_ERROR_ROW_NEAR      (0U)
#define APP_ERROR_ROW_MID       (20U)
#define APP_ERROR_ROW_FAR       (40U)
#define APP_ERROR_W_NEAR        (3)
#define APP_ERROR_W_MID         (2)
#define APP_ERROR_W_FAR         (1)

// Otsu 在"图像几乎均匀"时无解，会返回 0。判据 gray > thr 下 thr=0 会把
// 所有非纯黑像素判成白，等于整幅全白。这种情况沿用上一次的有效阈值。
#define APP_THR_MIN             (20U)
#define APP_THR_MAX             (235U)

/* 舵机自检：置 1 时视觉、PID、速度环全部不参与，上电直接把舵机打到一个固定角
 * 并保持。改 APP_SERVO_TEST_ANGLE 换角度，测完把 APP_SERVO_TEST 改回 0。
 */
#define APP_SERVO_TEST          (0)
#define APP_SERVO_TEST_ANGLE    (140)
/* 自检时轮子照样转，车会沿着最小半径画圈，用来目测转弯半径和打滑。 */
#define APP_SERVO_TEST_SPEED    (8)

static char tft_debug_text[40];

/* 图传：KEY_1 短按发送一帧原始灰度到 PC（KEY_3 已损坏，改用 K1）。
 * WiFi 连不上只提示、不阻塞启动 —— 实车跑赛道并不依赖它。 */
#define APP_WIFI_RETRY          (5U)

/* 连续点云图传：K1 短按开/关，K1 长按仍发单帧灰度。
 * 每 APP_MAP_TX_EVERY 帧发一个紧凑包（约 110 字节，20 Hz 时 ~2 KB/s），
 * PC 端按位姿把点变换到世界系叠进栅格，就能实时建图。 */
#define APP_MAP_TX_EVERY        (3U)
#define APP_MAP_TX_POINTS       (16U)
#define APP_MAP_TX_MAGIC0       (0xA5U)
#define APP_MAP_TX_MAGIC1       (0x5AU)

uint8 image_copy[MT9V03X_H][MT9V03X_W];
static seekfree_assistant_camera_struct camera_information;
static uint8 wifi_ready;
static uint8 wifi_joined;
static uint8 send_request;
static uint16 send_count;
static uint8 map_tx_on;
static uint16 map_seq;
static uint16 map_tx_packets;
static uint8 map_stall_frames;
static uint8 camera_threshold;
static volatile uint32 camera_frame_count;
static volatile uint8 one_second_flag;
static int16 center_offset;
static int16 center_offset_mm;      // 米制横向偏差，正=中线在画面中心右侧
static int16 near_forward_mm;       // 近处行中线的逆透视落点（显示用）
static int16 near_lateral_mm;
static uint8 last_valid_threshold = 100U;
static uint8 show_gray;         // 0 = 显示二值图，1 = 显示原始灰度图
static uint8 status_threshold;
static uint8 status_show_gray = 0xFFU;
static uint8 status_div;
static uint8 crossing;
static int16 status_left;
static int16 status_right;
static int16 status_center;
static int16 status_offset;
static int16 status_angle;
static uint8 status_run;

// 整行用空格补齐后**只写一次**：先写空格再写文字是两次 SPI，
// 每行 2 次 × 7 行在 6 Hz 刷时会明显闪烁。
static void debug_tft_show(uint8 line, const char *text)
{
    char buffer[TFT_DEBUG_LINE_CHARS + 1U];
    uint8 index;

    for(index = 0U; TFT_DEBUG_LINE_CHARS > index; index++)
    {
        buffer[index] = ' ';
    }
    for(index = 0U; TFT_DEBUG_LINE_CHARS > index; index++)
    {
        if('\0' == text[index])
        {
            break;
        }
        buffer[index] = text[index];
    }
    buffer[TFT_DEBUG_LINE_CHARS] = '\0';
    tft180_show_string(0, line * TFT_DEBUG_LINE_HEIGHT, buffer);
}

#if (APP_PREVIEW_ENABLE != 0)
// Map one image column/row onto the preview area.
static uint16 app_preview_x (int16 x)
{
    return (uint16)(APP_PREVIEW_X + ((uint32)x * APP_PREVIEW_W) / VISION_W);
}

static uint16 app_preview_y (int16 y)
{
    return (uint16)(APP_PREVIEW_Y + ((uint32)y * APP_PREVIEW_H) / VISION_H);
}
#endif

// 用近处三个中线点（已 IPM 到车体系）求外接圆曲率。
// 曲率是**直接观测**：比舵机角（只是指令，有死区/间隙/侧偏）可靠，
// 也不受后轮打滑影响。三点取 0.18 / 0.30 / 0.45 m 附近。
static uint8 app_path_curvature(float *kappa)
{
    const float target[3] = {0.18f, 0.30f, 0.45f};
    float f[3] = {0.0f, 0.0f, 0.0f};
    float l[3] = {0.0f, 0.0f, 0.0f};
    float best[3] = {9.0f, 9.0f, 9.0f};
    uint8 got[3] = {0U, 0U, 0U};
    float ax;
    float ay;
    float bx;
    float by;
    float cross;
    float a;
    float b;
    float c;
    int16 index;
    uint8 slot;

    for(index = 0; index < vision_center_count; index++)
    {
        float forward_m;
        float left_m;

        if(0U == ipm_pixel_to_ground(vision_center[index].x,
                                     vision_center[index].y,
                                     &forward_m, &left_m))
        {
            continue;
        }
        // 每个目标距离取**最近**的那个点：中线点是稀疏的，
        // 用固定容差（±4 cm）常常一个都取不到，等于整段没航向。
        for(slot = 0U; slot < 3U; slot++)
        {
            float diff = fabsf(forward_m - target[slot]);

            if(diff < best[slot])
            {
                best[slot] = diff;
                f[slot] = forward_m;
                l[slot] = left_m;
                got[slot] = 1U;
            }
        }
    }
    if((0U == got[0]) || (0U == got[1]) || (0U == got[2]))
    {
        return 0U;
    }
    // 三点必须沿前进方向拉开，否则外接圆退化、曲率爆掉。
    if(((f[1] - f[0]) < 0.05f) || ((f[2] - f[1]) < 0.05f))
    {
        return 0U;
    }

    // 车体系 (x = 前进, y = 左)：三点外接圆，kappa = 2*叉积/(a*b*c)，左转为正。
    ax = f[1] - f[0];
    ay = l[1] - l[0];
    bx = f[2] - f[0];
    by = l[2] - l[0];
    cross = (ax * by) - (ay * bx);
    a = sqrtf(((f[2] - f[1]) * (f[2] - f[1])) + ((l[2] - l[1]) * (l[2] - l[1])));
    b = sqrtf((bx * bx) + (by * by));
    c = sqrtf((ax * ax) + (ay * ay));
    if((a < 0.001f) || (b < 0.001f) || (c < 0.001f))
    {
        return 0U;
    }
    *kappa = (2.0f * cross) / (a * b * c);
    return 1U;
}

#if (APP_PREVIEW_ENABLE != 0)
// Draw the selected frame, then overlay the three point lists so the actual
// detection result can be compared against the track on the panel itself.
static void app_draw_vision (void)
{
    const vision_point_struct *lists[3];
    const uint16 colors[3] = { RGB565_RED, RGB565_BLUE, RGB565_GREEN };
    const int16  counts[3] = { vision_edge_left_count,
                               vision_edge_right_count,
                               vision_center_count };
    static uint8 image_div;
    uint8 which;
    int16 index;

    if(0U == image_div)
    {
        if(show_gray != 0U)
        {
            // threshold 0 switches the driver to gray output.
            tft180_show_gray_image(APP_PREVIEW_X, APP_PREVIEW_Y, vision_gray,
                                   VISION_W, VISION_H,
                                   APP_PREVIEW_W, APP_PREVIEW_H, 0U);
        }
        else
        {
            // threshold 1 maps the 0/1 binary frame to black/white.
            tft180_show_gray_image(APP_PREVIEW_X, APP_PREVIEW_Y, vision_bin,
                                   VISION_W, VISION_H,
                                   APP_PREVIEW_W, APP_PREVIEW_H, 1U);
        }
    }

    image_div++;
    if(image_div >= APP_TFT_IMAGE_DIV)
    {
        image_div = 0U;
    }

    lists[0] = vision_edge_left;
    lists[1] = vision_edge_right;
    lists[2] = vision_center;

    for(which = 0U; which < 3U; which++)
    {
        for(index = 0; index < counts[which]; index++)
        {
            if((lists[which][index].x < 0) || (lists[which][index].y < 0))
            {
                continue;
            }

            tft180_draw_point(app_preview_x(lists[which][index].x),
                              app_preview_y(lists[which][index].y),
                              colors[which]);
        }
    }
}
#endif

static void app_put_i16(uint8 *buffer, uint16 offset, int16 value)
{
    buffer[offset]      = (uint8)((uint16)value & 0xFFU);
    buffer[offset + 1U] = (uint8)(((uint16)value >> 8) & 0xFFU);
}

// 一条边线：按等间隔抽稀后写进包，返回写入点数。
// 边线就是"类激光"的回波 —— 每行左右各一个边界点，反投影到地面后
// 和激光扫描得到的墙面点是一样的东西。
static uint8 app_pack_edges(const vision_point_struct *list, int16 count,
                            uint8 *packet, uint16 *offset)
{
    float forward_m;
    float left_m;
    int16 step;
    int16 index;
    uint8 packed = 0U;

    step = (count > (int16)APP_MAP_TX_POINTS)
           ? (int16)((count / (int16)APP_MAP_TX_POINTS) + 1)
           : 1;

    for(index = 0; (index < count) && (packed < APP_MAP_TX_POINTS); index += step)
    {
        if(0U == ipm_pixel_to_ground(list[index].x, list[index].y,
                                     &forward_m, &left_m))
        {
            continue;
        }
        app_put_i16(packet, *offset, (int16)(forward_m * 1000.0f));
        app_put_i16(packet, (uint16)(*offset + 2U), (int16)(left_m * 1000.0f));
        *offset += 4U;
        packed++;
    }
    return packed;
}

// 包格式（小端）：
//   [0..1] 0xA5 0x5A   [2..3] seq   [4..5] x cm   [6..7] y cm
//   [8..9] theta 0.01°   [10..11] kappa 0.001/m   [12] 左边线点数
//   [13] 右边线点数   [14] 中线点数
//   [15] diag 位：bit0=IMU 可用  bit1=视觉曲率有效
//   [16..17] 陀螺角速度 0.1 deg/s（已扣零偏，左转为正）
//   之后每点 4 字节：(前进 mm, 左偏 mm)，先全部左侧再全部右侧。
// 位姿用 cm 是为了 int16 能覆盖 ±327 m（赛道 94 m，mm 会溢出）。
// 陀螺角速度随包回传：8 字和环这种大转角路段，靠它就能在 PC 上判断
// 航向符号是否反了、零偏漂到了多少，不必让人读屏幕。
#define APP_MAP_TX_HEADER       (18U)

static void app_map_send(void)
{
    uint8 packet[APP_MAP_TX_HEADER + (APP_MAP_TX_POINTS * 2U * 4U)];
    odometry_pose_t pose;
    uint16 offset;
    float kappa = 0.0f;
    uint8 kappa_valid;

    if(wifi_ready == 0U)
    {
        return;
    }

    odometry_get_pose(&pose);
    kappa_valid = app_path_curvature(&kappa);

    packet[0] = APP_MAP_TX_MAGIC0;
    packet[1] = APP_MAP_TX_MAGIC1;
    app_put_i16(packet, 2U, (int16)map_seq++);
    app_put_i16(packet, 4U, (int16)(pose.x * 100.0f));
    app_put_i16(packet, 6U, (int16)(pose.y * 100.0f));
    app_put_i16(packet, 8U, (int16)(pose.theta * 5729.57795f));
    // 曲率随包回传（0.001/m）。无效时写 32767，PC 端据此统计航向可用率。
    app_put_i16(packet, 10U, (kappa_valid != 0U) ? (int16)(kappa * 1000.0f)
                                                 : (int16)32767);
    packet[14] = (uint8)((vision_center_count > 255) ? 255
                                                     : vision_center_count);
    packet[15] = (uint8)(((0U != odometry_imu_ready()) ? 0x01U : 0x00U)
                       | ((0U != kappa_valid) ? 0x02U : 0x00U));
    app_put_i16(packet, 16U, (int16)(odometry_get_gyro_dps() * 10.0f));
    offset = APP_MAP_TX_HEADER;

    packet[12] = app_pack_edges(vision_edge_left, vision_edge_left_count,
                                packet, &offset);
    packet[13] = app_pack_edges(vision_edge_right, vision_edge_right_count,
                                packet, &offset);

    (void)wifi_send_buffer(packet, (uint32)offset);
    map_tx_packets++;
}

// WiFi + TCP 只服务图传（KEY_1 单次发一帧）。连不上就直接跳过，绝不阻塞：
// 建立 TCP 连接（阻塞，库内部要等超时，所以只在开机和长按 KEY_4 时调）。
// 状态不在这里画：TFT 第 0~6 行每 10 帧被状态刷新覆盖，画上去只会一闪而过。
static uint8 app_wifi_try_connect(void)
{
    if(0 != wifi_socket_connect("TCP", APP_TARGET_IP, APP_TARGET_PORT,
                                APP_LOCAL_PORT))
    {
        uart_write_string(UART_0, "TCP FAIL\r\n");
        return 0U;
    }
    uart_write_string(UART_0, "TCP OK\r\n");
    wifi_ready = 1U;
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
    return 1U;
}

static void app_wifi_init(void)
{
    uint8 attempt;

    wifi_ready = 0U;
    wifi_joined = 0U;
    for(attempt = 0U; attempt < APP_WIFI_RETRY; attempt++)
    {
        if(0 == wifi_init(APP_WIFI_SSID, APP_WIFI_PASSWORD))
        {
            wifi_joined = 1U;
            break;
        }
        uart_write_string(UART_0, "WIFI FAIL STEP=");
        uart_write_byte(UART_0, (uint8)('0' + wifi_init_step));
        uart_write_string(UART_0, "\r\n");
        // 1 = 模块没响应（SPI/供电），2 = 读 MAC 后中断，3 = 连热点失败（SSID/密码/频段）
        sprintf(tft_debug_text, "WIFI fail step %d", (int)wifi_init_step);
        debug_tft_show(10, tft_debug_text);
        system_delay_ms(50);
    }

    // 只试一次：TCP 连不上不要在开机时死等（库内部超时要好几秒），
    // 之后长按 KEY_4 可以手动重连。
    if(wifi_joined != 0U)
    {
        debug_tft_show(10, "WIFI OK");
        (void)app_wifi_try_connect();
    }
}

static void app_camera_init(void)
{
    while(mt9v03x_init())
    {
        uart_write_string(UART_0, "CAM FAIL\r\n");
        debug_tft_show(7, "CAM : init fail");
        debug_tft_show(8, "CAM : retry ...");
        system_delay_ms(100);
    }
    uart_write_string(UART_0, "CAM OK\r\n");
    debug_tft_show(7, "CAM : init OK");
    if(mt9v03x_set_exposure_time(100U))
    {
        uart_write_string(UART_0, "CAM EXP SET FAIL\r\n");
        debug_tft_show(8, "CAM exp set fail");
    }
    else
    {
        uart_write_string(UART_0, "CAM EXP=100\r\n");
        debug_tft_show(8, "CAM exp: 100");
    }

    seekfree_assistant_camera_config(&camera_information,
                                     SEEKFREE_ASSISTANT_CAMERA_TYPE_MT9V03X,
                                     MT9V03X_W, MT9V03X_H, image_copy[0]);
}

// Steering error blends three centreline rows above the bottom (3:2:1).
// OFFS is the blended centre_x minus the frame's horizontal middle:
// negative means the midline sits left of centre, positive means right.
// 米制偏差（center_offset_mm）不是把像素偏差直接乘系数，而是**每一行各自**
// 用逆透视换成横向米数再加权平均：远行 1 像素对应更大的横向距离，
// 先平均像素再加权会把远近混成同一个量纲，PID 在近处过冲、远处迟钝。
static void app_update_offset (void)
{
    const uint8 rows[3] =
    {
        APP_ERROR_ROW_NEAR, APP_ERROR_ROW_MID, APP_ERROR_ROW_FAR
    };
    const int32 weights[3] =
    {
        APP_ERROR_W_NEAR, APP_ERROR_W_MID, APP_ERROR_W_FAR
    };
    int32 sum_x = 0;
    int32 sum_mm = 0;
    int32 sum_w = 0;
    uint8 which;

    for(which = 0U; which < 3U; which++)
    {
        int32 target_y = (int32)VISION_H - 1 - (int32)rows[which];
        int16 best = -1;
        int32 best_gap = 0;
        int16 index;
        float forward_m;
        float left_m;

        for(index = 0; index < vision_center_count; index++)
        {
            int32 gap = (int32)vision_center[index].y - target_y;

            if(gap < 0)
            {
                gap = -gap;
            }
            if((best < 0) || (gap < best_gap))
            {
                best_gap = gap;
                best = index;
            }
        }

        if(best >= 0)
        {
            sum_x += (int32)vision_center[best].x * weights[which];
            sum_w += weights[which];

            // 该行中线点反投影到地面。left 为正，取负号换成"右为正"，
            // 与像素偏差 OFFS 的方向约定保持一致。
            if(0U != ipm_pixel_to_ground(vision_center[best].x,
                                         vision_center[best].y,
                                         &forward_m, &left_m))
            {
                sum_mm += (-(int32)(left_m * 1000.0f)) * weights[which];

                if(APP_ERROR_ROW_NEAR == rows[which])
                {
                    near_forward_mm = (int16)(forward_m * 1000.0f);
                    near_lateral_mm = (int16)(-left_m * 1000.0f);
                }
            }
        }
    }

    if(sum_w > 0)
    {
        center_offset = (int16)((sum_x / sum_w) - (VISION_W / 2));
        center_offset_mm = (int16)(sum_mm / sum_w);
    }
    else
    {
        center_offset = 0;
        center_offset_mm = 0;
    }
}

// 一侧贴边、另一侧仍停在画面的另一半，或者远处某一行明显比近处行宽，都说明
// 画面里多了横向赛道。远处更宽是路口最可靠的征兆：车头处赛道本来就占满视野，
// 单看底行反而看不出来。
static uint8 app_at_crossing (void)
{
    const int16 middle = (int16)(VISION_W / 2);
    int16 near_l;
    int16 near_r;
    int16 far_l;
    int16 far_r;

    if((vision_edge_left_start.x < 0) || (vision_edge_right_start.x < 0))
    {
        return 0U;
    }

    // 种子行左右种子点之间至少是一条“有宽度”的赛道，才继续判路口。
    // 底行只剩边缘上一小块白斑（车斜摆/车头出赛道）时不判。
    if((int32)(vision_edge_right_start.x - vision_edge_left_start.x) <
       (int32)APP_CROSS_MIN_SEED_W)
    {
        return 0U;
    }

    if((vision_edge_left_start.x <= APP_CROSS_EDGE_MARGIN) &&
       (vision_edge_right_start.x <  middle))
    {
        return 1U;
    }

    if((vision_edge_right_start.x >= (int16)(VISION_W - 1 - APP_CROSS_EDGE_MARGIN)) &&
       (vision_edge_left_start.x >  middle))
    {
        return 1U;
    }

    if((VISION_OK == vision_row_extent((uint8_t)(VISION_H - 1 - APP_ERROR_ROW_NEAR),
                                       &near_l, &near_r)) &&
       (VISION_OK == vision_row_extent((uint8_t)(VISION_H - 1 - APP_ERROR_ROW_FAR),
                                       &far_l, &far_r)))
    {
        // 缺边时占位值是 -1，直接 r - l 会把 -1 算进去（远行只剩右边时会算出
        // 一个 ≈x+1 的假宽度），所以必须先确认这一行左右两条边都在。
        int32 near_w = ((near_l >= 0) && (near_r > near_l))
                       ? ((int32)near_r - (int32)near_l) : -1;
        int32 far_w  = ((far_l >= 0) && (far_r > far_l))
                       ? ((int32)far_r - (int32)far_l) : -1;

        if((near_w > 0) && (far_w > 0) &&
           ((far_w * 100) > (near_w * APP_CROSS_WIDEN_PCT)))
        {
            return 1U;
        }

        // 近处行没有成对边界、远处行左右两条边都在且接近满宽：典型的路口画面。
        if((near_w < 0) && (far_w >= APP_CROSS_MIN_FAR_W))
        {
            return 1U;
        }
    }

    return 0U;
}

void app_pit_1ms(void)
{
    static uint16 tick;

    tick++;
    if(tick >= 1000U)
    {
        tick = 0U;
        one_second_flag = 1U;
    }
}

void app_init(void)
{
    tft180_init();
    // tft180_init() 结尾会调 tft180_debug_init()，把 TFT 注册成 zf_common_debug 的
    // 调试屏幕。之后任何驱动里的 zf_log/zf_assert（比如 imu660ra_init 自检失败
    // 时的 zf_log）都会先 tft180_clear() 再按 8 px 行距把日志打到屏上，状态文字
    // 会被清掉并与日志重叠。这里重调 debug_init()，把调试输出改回串口。
    debug_init();
    tft180_set_font(TFT180_6X8_FONT);
    tft180_set_color(RGB565_GREEN, RGB565_BLACK);
    tft180_clear();
    debug_tft_show(0, "--- VISION DEBUG ---");

    // WiFi 必须最先初始化：motor/encoder/servo 的引脚配置会破坏 SPI 传输。
    app_wifi_init();
    key_module_init();
    motor_init();
    speed_control_init();
    servo_init();
    chassis_init();

    vision_init();
    app_camera_init();
    control_init();
    // IMU 失败不阻塞：航向会自动退回视觉曲率。
    debug_tft_show(9, (0U != odometry_imu_init()) ? "IMU: OK (gyro)"
                                                  : "IMU: fail (vision)");

    // The PIT scans keys and updates the motor ramp every millisecond.
    pit_ms_init(CCU60_CH0, 1);
}

void app_task(void)
{
#if (APP_SERVO_TEST != 0)
    // 舵机自检模式：只打一个固定角，别的控制一律不参与。
    static uint8 servo_test_done;

    if(0U == servo_test_done)
    {
        servo_test_done = 1U;
        chassis_set_steering_angle(APP_SERVO_TEST_ANGLE);
        chassis_set_wheel_speed(APP_SERVO_TEST_SPEED, APP_SERVO_TEST_SPEED);

        sprintf(tft_debug_text, "SERVO test: %d", (int)APP_SERVO_TEST_ANGLE);
        debug_tft_show(0, tft_debug_text);
    }

    // 每 100 ms 刷一次实际角度和左右速度，方便看有没有跟过去。
    {
        static uint8 servo_test_div;

        servo_test_div++;
        if(servo_test_div >= 10U)
        {
            servo_test_div = 0U;
            sprintf(tft_debug_text, "now:%d", (int)servo_get_current_angle());
            debug_tft_show(1, tft_debug_text);
            sprintf(tft_debug_text, "SPD:%d/%d",
                    (int)speed_control_get_left_measurement(),
                    (int)speed_control_get_right_measurement());
            debug_tft_show(2, tft_debug_text);
        }
    }
    return;
#endif

    uint8 raw_threshold;
    key_event_enum event;
    odometry_pose_t pose;

    if(mt9v03x_finish_flag)
    {
        mt9v03x_finish_flag = 0U;
        memcpy(vision_gray, mt9v03x_image[0], MT9V03X_IMAGE_SIZE);
        // Reject the degenerate threshold instead of letting it through:
        // holding the last good value keeps the binary frame usable.
        raw_threshold = vision_otsu_threshold_default();
        if((raw_threshold >= APP_THR_MIN) && (raw_threshold <= APP_THR_MAX))
        {
            last_valid_threshold = raw_threshold;
        }
        camera_threshold = last_valid_threshold;
        vision_binarize(vision_gray, VISION_W, VISION_H,
                        camera_threshold, vision_bin);
        vision_open_3x3(vision_bin, VISION_W, VISION_H);
        vision_close_3x3(vision_bin, VISION_W, VISION_H);

        // Seed both boundary walks from the most reliable bottom row: a noisy
        // bottom pixel would otherwise start the walk in the middle of the frame.
        vision_find_start_row(VISION_W, VISION_H, APP_SEED_ROWS,
                              &vision_edge_left_start,
                              &vision_edge_right_start);

        // find_edge clears its own count when it runs. When the seed is
        // invalid it is not called at all, so clear the count here: otherwise
        // the previous frame's points would survive and get drawn as if they
        // belonged to this frame.
        if(vision_edge_left_start.x >= 0)
        {
            vision_find_edge(vision_edge_left_start, vision_edge_left,
                             VISION_POINTS, 1, VISION_W, VISION_H);
        }
        else
        {
            vision_edge_left_count = 0;
        }

        if(vision_edge_right_start.x >= 0)
        {
            vision_find_edge(vision_edge_right_start, vision_edge_right,
                             VISION_POINTS, 0, VISION_W, VISION_H);
        }
        else
        {
            vision_edge_right_count = 0;
        }

        vision_find_center(VISION_W, VISION_H, APP_CENTER_ROWS);

        // 航向优先用视觉曲率：曲率是直接观测，转弯时不再依赖舵机指令。
        // 必须先算完曲率再传，不能写成 f(kappa, g(&kappa))：实参求值顺序未定义。
        {
            float kappa = 0.0f;
            uint8 kappa_valid = app_path_curvature(&kappa);

            odometry_set_path_curvature(kappa, kappa_valid);
        }

        // Update the steering first: drawing the preview blocks on SPI, and
        // the servo should not wait for it.
        crossing = app_at_crossing();
        if(0U == crossing)
        {
            app_update_offset();
            control_update(center_offset_mm,
                           (vision_center_count > 0) ? 1U : 0U);
        }
        else
        {
            // 路口直行：回正而不是保持上一帧角度，否则进路口前正在打角时
            // 会一直偏着穿过路口。
            control_hold_straight();
        }

        camera_frame_count++;
#if (APP_PREVIEW_ENABLE != 0)
        app_draw_vision();
#endif

        // 图传：一次只发一帧。发送期间主循环被占住，所以按键触发而不是常开。
        if((send_request != 0U) && (wifi_ready != 0U))
        {
            send_request = 0U;
            memcpy(image_copy[0], vision_gray, MT9V03X_IMAGE_SIZE);
            seekfree_assistant_camera_send(&camera_information);
            send_count++;
        }

        // 连续点云：按帧间隔抽稀发送，避免把主循环拖住。
        // 堵转保护：闭环在跑但两轮反馈都是 0，说明车被拦住或轮子打滑，
        // 这时里程计会继续"前进"，把错误点涂满地图，所以暂停发送。
        if((control_is_enabled() != 0U)
           && (0 == speed_control_get_left_measurement())
           && (0 == speed_control_get_right_measurement()))
        {
            if(map_stall_frames < 250U)
            {
                map_stall_frames++;
            }
        }
        else
        {
            map_stall_frames = 0U;
        }

        if((map_tx_on != 0U)
           && (map_stall_frames < 30U)
           && ((camera_frame_count % APP_MAP_TX_EVERY) == 0U))
        {
            app_map_send();
        }
    }

    // Status text costs a lot of SPI time (per-character pixel writes) and the
    // angle changes every frame, so throttle it instead of redrawing on change.
    status_div++;
    if(status_div >= APP_STATUS_DIV)
    {
        status_div = 0U;

        status_threshold = camera_threshold;
        status_show_gray = show_gray;
        status_left      = vision_edge_left_count;
        status_right     = vision_edge_right_count;
        status_center    = vision_center_count;
        status_offset    = center_offset;
        status_angle     = control_get_angle();
        status_run       = control_is_enabled();

        sprintf(tft_debug_text, "THR :%d FPS:%d",
                (int)camera_threshold, (int)camera_frame_count);
        debug_tft_show(0, tft_debug_text);
        sprintf(tft_debug_text, "L:%2d R:%2d C:%2d",
                (int)status_left, (int)status_right, (int)status_center);
        debug_tft_show(1, tft_debug_text);
        sprintf(tft_debug_text, "OFFS:%d A:%d C:%d",
                (int)status_offset,
                (int)status_angle,
                (int)servo_get_current_angle());
        debug_tft_show(2, tft_debug_text);
        // 状态行必须"一眼能看到"，所以 WiFi / TCP / 点云全并进这一行：
        // 单独 debug_tft_show 到 0~6 行会被状态刷新立刻覆盖，一闪就没。
        //   W1 = 已加入热点，T1 = TCP 已连，X1 = 正在发点云
        sprintf(tft_debug_text, "MODE:%s W%d T%d X%d",
                (crossing != 0U) ? "CRS" : ((status_run != 0U) ? "RUN" : "STP"),
                (int)wifi_joined,
                (int)wifi_ready,
                (int)map_tx_on);
        debug_tft_show(3, tft_debug_text);
        sprintf(tft_debug_text, "SPD:%d/%d",
                (int)speed_control_get_left_measurement(),
                (int)speed_control_get_right_measurement());
        debug_tft_show(4, tft_debug_text);
        sprintf(tft_debug_text, "ENC:%d/%d",
                (int)speed_control_get_left_raw(),
                (int)speed_control_get_right_raw());
        debug_tft_show(5, tft_debug_text);

        // Near/far track width, used to build the crossing threshold.
        {
            int16 near_l;
            int16 near_r;
            int16 far_l;
            int16 far_r;
            int32 near_w = -1;
            int32 far_w = -1;

            if(VISION_OK == vision_row_extent(
                    (uint8_t)(VISION_H - 1 - APP_ERROR_ROW_NEAR), &near_l, &near_r))
            {
                near_w = (int32)near_r - (int32)near_l;
            }
            if(VISION_OK == vision_row_extent(
                    (uint8_t)(VISION_H - 1 - APP_ERROR_ROW_FAR), &far_l, &far_r))
            {
                far_w = (int32)far_r - (int32)far_l;
            }

            sprintf(tft_debug_text, "W:%d/%d", (int)near_w, (int)far_w);
            debug_tft_show(6, tft_debug_text);
        }

        // 里程计：预览图只占 y=70~109，屏幕下面还空着，用 12~15 行。
        // 一律整数打印（cm / 度 / counts），避免在板子上走浮点 printf。
        // 推车标定时看 L/R 的累计 counts，跑车时看 x/y/theta。
        odometry_get_pose(&pose);
        sprintf(tft_debug_text, "X:%+d Y:%+d cm",
                (int)(pose.x * 100.0f), (int)(pose.y * 100.0f));
        debug_tft_show(12, tft_debug_text);
        // T 归一化到 ±180，绕圈后看不出转了几圈；Tt 是累计角度，不折叠。
        sprintf(tft_debug_text, "T:%+d Tt:%+d",
                (int)(pose.theta * 57.295779f),
                (int)(pose.theta_unwrapped * 57.295779f));
        debug_tft_show(13, tft_debug_text);
        sprintf(tft_debug_text, "L:%d", (int)pose.left_total);
        debug_tft_show(14, tft_debug_text);
        sprintf(tft_debug_text, "R:%d", (int)pose.right_total);
        debug_tft_show(15, tft_debug_text);

        // 逆透视读数：近处行中线落在地面的 (前进距离, 横向偏移)，单位 mm。
        // L 与 PID 用的米制偏差同号：正 = 中线在车中心右侧。
        sprintf(tft_debug_text, "F:%dmm L:%+dmm",
                (int)near_forward_mm, (int)near_lateral_mm);
        debug_tft_show(11, tft_debug_text);
    }

    if(one_second_flag)
    {
        one_second_flag = 0U;
        camera_frame_count = 0U;
    }

    // 板上只有 KEY_4 能用：
    //   短按 = 启停闭环
    //   长按 = 没连上就重新加入热点并连 TCP；已连上就开/关连续点云
    event = key_module_get_event(KEY_4);
    if(event == KEY_EVT_LONG)
    {
        if(wifi_ready == 0U)
        {
            // 之前只重连 TCP，没加入热点时按了也没用；现在整套重来。
            app_wifi_init();
        }
        else
        {
            map_tx_on = (uint8)!map_tx_on;
        }
        status_div = APP_STATUS_DIV;   // 让状态行立刻刷新，别等下一拍
    }
    else if(event == KEY_EVT_SHORT)
    {
        control_enable((uint8)!control_is_enabled());
    }

    event = key_module_get_event(KEY_2);
    if(event == KEY_EVT_SHORT || event == KEY_EVT_LONG)
    {
        control_enable(0U);
        chassis_stop_immediate();
    }
}

#pragma section all restore
