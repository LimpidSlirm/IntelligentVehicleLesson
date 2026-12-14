#include "app.h"
#include "chassis.h"
#include "control.h"
#include "key.h"
#include "motor.h"
#include "servo.h"
#include "speed.h"
#include "servo.h"
#include "speed.h"
#include "vision.h"
#include "zf_device_mt9v03x.h"

#pragma section all "cpu0_dsram"

// 6x8 font: 128 x 160 portrait, 21 characters per line.
#define TFT_DEBUG_LINE_HEIGHT   (10U)
#define TFT_DEBUG_LINE_CHARS    (21U)

// Binary frame preview. The panel stays in its default portrait orientation,
// so the usable area is 128 x 160 and the 188x120 frame is scaled to 128x80.
#define APP_PREVIEW_X           (0U)
#define APP_PREVIEW_Y           (70U)
#define APP_PREVIEW_W           (128U)
#define APP_PREVIEW_H           (50U)

// Status text is redrawn through per-character SPI writes, so refresh it only
// every N frames instead of on every change.
#define APP_STATUS_DIV          (10U)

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

// 远处行（底行往上 APP_ERROR_ROW_FAR 行）的赛道宽度超过近处行的这个百分比，
// 就认为横向多了赛道。150 表示宽 1.5 倍以上即判路口。
#define APP_CROSS_WIDEN_PCT     (150)

// 实测：直道 W=171/160，路口 W=0/180。路口时近处行没有有效的左右点对
// （宽度算成 0），远处行却接近满画面宽，因此这种情况同样判为路口。
#define APP_CROSS_MIN_FAR_W     (120)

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

static char tft_debug_text[40];
static uint8 camera_threshold;
static volatile uint32 camera_frame_count;
static volatile uint8 one_second_flag;
static int16 center_offset;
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

// Clear the whole line before writing, truncate long text: writing past the
// right edge would trip the driver assertion.
static void debug_tft_show(uint8 line, const char *text)
{
    char buffer[TFT_DEBUG_LINE_CHARS + 1U];
    uint8 index = 0U;

    for(index = 0U; TFT_DEBUG_LINE_CHARS > index; index++)
    {
        buffer[index] = ' ';
    }
    buffer[TFT_DEBUG_LINE_CHARS] = '\0';
    tft180_show_string(0, line * TFT_DEBUG_LINE_HEIGHT, buffer);

    index = 0U;
    while(('\0' != text[index]) && (TFT_DEBUG_LINE_CHARS > index))
    {
        buffer[index] = text[index];
        index++;
    }
    buffer[index] = '\0';
    tft180_show_string(0, line * TFT_DEBUG_LINE_HEIGHT, buffer);
}

// Map one image column/row onto the preview area.
static uint16 app_preview_x (int16 x)
{
    return (uint16)(APP_PREVIEW_X + ((uint32)x * APP_PREVIEW_W) / VISION_W);
}

static uint16 app_preview_y (int16 y)
{
    return (uint16)(APP_PREVIEW_Y + ((uint32)y * APP_PREVIEW_H) / VISION_H);
}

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
}

// Steering error blends three centreline rows above the bottom (3:2:1).
// OFFS is the blended centre_x minus the frame's horizontal middle:
// negative means the midline sits left of centre, positive means right.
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
    int32 sum_w = 0;
    uint8 which;

    for(which = 0U; which < 3U; which++)
    {
        int32 target_y = (int32)VISION_H - 1 - (int32)rows[which];
        int16 best = -1;
        int32 best_gap = 0;
        int16 index;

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
        }
    }

    if(sum_w > 0)
    {
        center_offset = (int16)((sum_x / sum_w) - (VISION_W / 2));
    }
    else
    {
        center_offset = 0;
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
        int32 near_w = (int32)near_r - (int32)near_l;
        int32 far_w  = (int32)far_r - (int32)far_l;

        if((near_w > 0) && (far_w > 0) &&
           ((far_w * 100) > (near_w * APP_CROSS_WIDEN_PCT)))
        {
            return 1U;
        }

        // 近处行没有成对边界、远处行却接近满宽：典型的路口画面。
        if((near_w <= 0) && (far_w >= APP_CROSS_MIN_FAR_W))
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
    tft180_set_font(TFT180_6X8_FONT);
    tft180_set_color(RGB565_GREEN, RGB565_BLACK);
    tft180_clear();
    debug_tft_show(0, "--- VISION DEBUG ---");

    key_module_init();
    motor_init();
    speed_control_init();
    servo_init();
    chassis_init();

    vision_init();
    app_camera_init();
    control_init();
    debug_tft_show(9, "VISION: running");

    // The PIT scans keys and updates the motor ramp every millisecond.
    pit_ms_init(CCU60_CH0, 1);
}

void app_task(void)
{
    uint8 raw_threshold;
    key_event_enum event;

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

        // Update the steering first: drawing the preview blocks on SPI, and
        // the servo should not wait for it.
        crossing = app_at_crossing();
        if(0U == crossing)
        {
            app_update_offset();
            control_update(center_offset,
                           (vision_center_count > 0) ? 1U : 0U);
        }
        else
        {
            // 路口直行：回正而不是保持上一帧角度，否则进路口前正在打角时
            // 会一直偏着穿过路口。
            control_hold_straight();
        }

        camera_frame_count++;
        app_draw_vision();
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
        sprintf(tft_debug_text, "MODE:%s %s",
                (show_gray != 0U) ? "GRY" : "BIN",
                (crossing != 0U) ? "CROSS" : ((status_run != 0U) ? "RUN" : "STOP"));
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
    }

    if(one_second_flag)
    {
        one_second_flag = 0U;
        camera_frame_count = 0U;
    }

    // P11.3 is the only key that still works: short press starts or stops the
    // closed loop, long press switches the preview between binary and gray.
    event = key_module_get_event(KEY_4);
    if(event == KEY_EVT_LONG)
    {
        show_gray = (uint8)!show_gray;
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
