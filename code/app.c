#include "app.h"
#include "chassis.h"
#include "key.h"
#include "motor.h"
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
#define APP_PREVIEW_Y           (40U)
#define APP_PREVIEW_W           (128U)
#define APP_PREVIEW_H           (80U)

// Rows counted from the bottom of the frame by the centreline pass.
#define APP_CENTER_ROWS         (80U)

// How many bottom rows may be used to pick the edge-walk seeds. Bottom rows
// often carry reflections or noise; a bad seed starts the walk mid-frame.
#define APP_SEED_ROWS           (6U)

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
static int16 status_left;
static int16 status_right;
static int16 status_center;
static int16 status_offset;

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
    uint8 which;
    int16 index;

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
        camera_frame_count++;

        app_draw_vision();
    }

    // Per-frame counters and the bottom-row centreline offset. OFFS is
    // centre_x minus the frame's horizontal middle: negative means the
    // midline sits left of centre, positive means right.
    if(vision_center_count > 0)
    {
        center_offset = (int16)(vision_center[vision_center_count - 1].x
                                - (VISION_W / 2));
    }
    else
    {
        center_offset = 0;
    }

    // Rewriting the status lines every loop would cost more SPI time than the
    // preview itself, so only touch them when a value actually changed.
    if((camera_threshold   != status_threshold) ||
       (show_gray          != status_show_gray) ||
       (vision_edge_left_count  != status_left) ||
       (vision_edge_right_count != status_right) ||
       (vision_center_count     != status_center) ||
       (center_offset          != status_offset))
    {
        status_threshold = camera_threshold;
        status_show_gray = show_gray;
        status_left      = vision_edge_left_count;
        status_right     = vision_edge_right_count;
        status_center    = vision_center_count;
        status_offset    = center_offset;

        sprintf(tft_debug_text, "THR :%d FPS:%d",
                (int)camera_threshold, (int)camera_frame_count);
        debug_tft_show(0, tft_debug_text);
        sprintf(tft_debug_text, "L:%2d R:%2d C:%2d",
                (int)status_left, (int)status_right, (int)status_center);
        debug_tft_show(1, tft_debug_text);
        sprintf(tft_debug_text, "OFFS:%d", (int)center_offset);
        debug_tft_show(2, tft_debug_text);
        sprintf(tft_debug_text, "MODE:%s", (show_gray != 0U) ? "GRY" : "BIN");
        debug_tft_show(3, tft_debug_text);
    }

    if(one_second_flag)
    {
        one_second_flag = 0U;
        camera_frame_count = 0U;
    }

    event = key_module_get_event(KEY_4);
    if(event == KEY_EVT_SHORT || event == KEY_EVT_LONG)
    {
        show_gray = (uint8)!show_gray;
    }

    event = key_module_get_event(KEY_2);
    if(event == KEY_EVT_SHORT || event == KEY_EVT_LONG)
    {
        chassis_stop_immediate();
    }
}

#pragma section all restore
