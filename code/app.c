#include "app.h"
#include "app_config.h"
#include "chassis.h"
#include "key.h"
#include "motor.h"
#include "servo.h"
#include "speed.h"
#include "wifi_spi.h"
#include "seekfree_assistant.h"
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

// Otsu 在"图像几乎均匀"时无解，会返回 0。判据 gray > thr 下 thr=0 会把
// 所有非纯黑像素判成白，等于整幅全白。这种情况沿用上一次的有效阈值。
#define APP_THR_MIN             (20U)
#define APP_THR_MAX             (235U)

// TFT 预览与 WiFi 图传每 N 帧做一次。算法本身仍逐帧运行，
// OFFS 保持实时；整幅 188x120 每帧都发会明显拖低帧率。
#define APP_OUTPUT_DIV          (3U)

// The binarized frame is copied before sending so a new frame cannot
// tear the one that is being transmitted.
uint8 image_copy[MT9V03X_H][MT9V03X_W];

static seekfree_assistant_camera_struct camera_information;
static char tft_debug_text[40];
static uint8 camera_threshold;
static volatile uint32 camera_frame_count;
static volatile uint8 one_second_flag;
static int16 center_offset;
static uint8 last_valid_threshold = 100U;
static uint8 output_div;
static uint8 raw_stream;        // 0 = 二值图，1 = 原始灰度图
static uint8 status_threshold;
static uint8 status_raw_stream = 0xFFU;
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

// Draw the binary frame, then overlay the three point lists so the actual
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

    // threshold 1 turns the 0/1 binary frame into black/white pixels.
    tft180_show_gray_image(APP_PREVIEW_X, APP_PREVIEW_Y, vision_bin,
                           VISION_W, VISION_H,
                           APP_PREVIEW_W, APP_PREVIEW_H, 1U);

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
// The WiFi module shares SPI_3 with nothing else, but its init must stay
// before motor/encoder/servo init: their pin setup breaks the SPI transfer.
static void app_wifi_init(void)
{
    while(wifi_init(APP_WIFI_SSID, APP_WIFI_PASSWORD))
    {
        // wifi_init_step tells which stage broke:
        //   1 = module not answering over SPI
        //   2 = stopped after reading the MAC
        //   3 = could not join the access point
        sprintf(tft_debug_text, "WiFi fail step %d", (int)wifi_init_step);
        debug_tft_show(1, tft_debug_text);
        debug_tft_show(2, "WiFi: retry ...");

        uart_write_string(UART_0, "WIFI FAIL STEP=");
        uart_write_byte(UART_0, (uint8)('0' + wifi_init_step));
        uart_write_string(UART_0, "\r\n");

        system_delay_ms(100);
    }
    uart_write_string(UART_0, "WIFI OK\r\n");
    debug_tft_show(1, "WiFi: connected");
    debug_tft_show(2, "");

    uart_write_string(UART_0, "VER:");
    uart_write_string(UART_0, wifi_version);
    uart_write_string(UART_0, "\r\nMAC:");
    uart_write_string(UART_0, wifi_mac_addr);
    uart_write_string(UART_0, "\r\nIP :");
    uart_write_string(UART_0, wifi_ip_addr_port);
    uart_write_string(UART_0, "\r\n");

    sprintf(tft_debug_text, "Ver :%s", wifi_version);
    debug_tft_show(3, tft_debug_text);
    sprintf(tft_debug_text, "MAC :%s", wifi_mac_addr);
    debug_tft_show(4, tft_debug_text);
    sprintf(tft_debug_text, "IP  :%s", wifi_ip_addr_port);
    debug_tft_show(5, tft_debug_text);

    while(wifi_socket_connect("TCP", APP_TARGET_IP, APP_TARGET_PORT, APP_LOCAL_PORT))
    {
        uart_write_string(UART_0, "TCP FAIL\r\n");
        debug_tft_show(6, "TCP : connect fail");
        debug_tft_show(7, "TCP : retry ...");
        system_delay_ms(100);
    }
    uart_write_string(UART_0, "TCP OK\r\n");
    debug_tft_show(6, "TCP : connected");
    debug_tft_show(7, "");

    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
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
    debug_tft_show(0, "--- WIFI CAMERA ---");

    app_wifi_init();
    key_module_init();
    motor_init();
    speed_control_init();
    servo_init();
    chassis_init();

    vision_init();
    app_camera_init();
    debug_tft_show(9, "IMG : streaming");

    // The PIT scans keys and updates the motor ramp every millisecond.
    pit_ms_init(CCU60_CH0, 1);
}

void app_task(void)
{
    uint32 index;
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

        // Seed both boundary walks on the bottom row: vision_find_jump returns
        // the outermost white pixel of that row, which is what the
        // eight-neighbour walk needs to keep its inner/outer side straight.
        vision_edge_left_start  = vision_find_jump(vision_bin, VISION_W, VISION_H,
                                                  VISION_H - 1U, 1);
        vision_edge_right_start = vision_find_jump(vision_bin, VISION_W, VISION_H,
                                                   VISION_H - 1U, 0);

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

        output_div++;
        if(output_div >= APP_OUTPUT_DIV)
        {
            output_div = 0U;

            app_draw_vision();

            if(raw_stream != 0U)
            {
                // 原始灰度：用来判断是不是过曝导致 Otsu 退化
                memcpy(image_copy[0], vision_gray, VISION_PIXELS);
            }
            else
            {
                for(index = 0U; index < VISION_PIXELS; index++)
                {
                    image_copy[0][index] = (vision_bin[index] != 0U) ? 0xFFU : 0x00U;
                }
            }
            seekfree_assistant_camera_send(&camera_information);
        }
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
       (raw_stream         != status_raw_stream) ||
       (vision_edge_left_count  != status_left) ||
       (vision_edge_right_count != status_right) ||
       (vision_center_count     != status_center) ||
       (center_offset          != status_offset))
    {
        status_threshold = camera_threshold;
        status_raw_stream = raw_stream;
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
        sprintf(tft_debug_text, "MODE:%s", (raw_stream != 0U) ? "GRY" : "BIN");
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
        raw_stream = (uint8)!raw_stream;
    }

    event = key_module_get_event(KEY_2);
    if(event == KEY_EVT_SHORT || event == KEY_EVT_LONG)
    {
        chassis_stop_immediate();
    }
}

#pragma section all restore
