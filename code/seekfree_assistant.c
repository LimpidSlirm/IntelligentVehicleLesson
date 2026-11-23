/*********************************************************************************************************************
* RT1064DVL6A Opensourec Library 鍗筹紙RT1064DVL6A 寮€婧愬簱锛夋槸涓€涓熀浜庡畼鏂?SDK 鎺ュ彛鐨勭涓夋柟寮€婧愬簱
* Copyright (c) 2022 SEEKFREE 逐飞科技
* 
* 本文件是 RT1064DVL6A 开源库的一部分
* 
* RT1064DVL6A 寮€婧愬簱 鏄厤璐硅蒋浠?
* 鎮ㄥ彲浠ユ牴鎹嚜鐢辫蒋浠跺熀閲戜細鍙戝竷鐨?GPL锛圙NU General Public License锛屽嵆 GNU閫氱敤鍏叡璁稿彲璇侊級鐨勬潯娆?
* 鍗?GPL 鐨勭3鐗堬紙鍗?GPL3.0锛夋垨锛堟偍閫夋嫨鐨勶級浠讳綍鍚庢潵鐨勭増鏈紝閲嶆柊鍙戝竷鍜?鎴栦慨鏀瑰畠
* 
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 鏇村缁嗚妭璇峰弬瑙?GPL
* 
* 鎮ㄥ簲璇ュ湪鏀跺埌鏈紑婧愬簱鐨勫悓鏃舵敹鍒颁竴浠?GPL 鐨勫壇鏈?
* 如果没有，请参阅<https://www.gnu.org/licenses/>
* 
* 棰濆娉ㄦ槑锛?
* 鏈紑婧愬簱浣跨敤 GPL3.0 寮€婧愯鍙瘉鍗忚 浠ヤ笂璁稿彲鐢虫槑涓鸿瘧鏂囩増鏈?
* 璁稿彲鐢虫槑鑻辨枃鐗堝湪 libraries/doc 鏂囦欢澶逛笅鐨?GPL3_permission_statement.txt 鏂囦欢涓?
* 璁稿彲璇佸壇鏈湪 libraries 鏂囦欢澶逛笅 鍗宠鏂囦欢澶逛笅鐨?LICENSE 鏂囦欢
* 娆㈣繋鍚勪綅浣跨敤骞朵紶鎾湰绋嬪簭 浣嗕慨鏀瑰唴瀹规椂蹇呴』淇濈暀閫愰绉戞妧鐨勭増鏉冨０鏄庯紙鍗虫湰澹版槑锛?
* 
* 文件名称          seekfree_assistant
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 寮€鍙戠幆澧?         ADS v1.9.4
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
* 
* 修改记录
* 鏃ユ湡             浣滆€?            澶囨敞
* 2024-1-11        SeekFree         first version
********************************************************************************************************************/

#include "zf_common_debug.h"
#include "zf_driver_uart.h"
#include "zf_device_wireless_uart.h"
#include "zf_device_bluetooth_ch9141.h"
#include "zf_device_wifi_uart.h"
#include "wifi_spi.h"

#include "seekfree_assistant.h"

// 通信命令枚举
typedef enum
{
    SEEKFREE_ASSISTANT_SEND_CCD_CMD                 = 0x01  ,
    SEEKFREE_ASSISTANT_SEND_CAMERA_CMD                      ,
    SEEKFREE_ASSISTANT_SEND_CAMERA_BOUNDARY_CMD             ,
    SEEKFREE_ASSISTANT_SEND_CAMERA_RECTANGULAR_CMD          ,

    SEEKFREE_ASSISTANT_SEND_OSCILLOSCOPE_CMD        = 0x10  ,

    SEEKFREE_ASSISTANT_RECEIVE_DEBUG_PARAM_CMD      = 0x20  ,
}seekfree_assistant_cmd_type_enum;

#define SEEKFREE_ASSISTANT_SEND_HEAD                ( 0xAA  )                   // 单片机往上位机发送的帧头
#define SEEKFREE_ASSISTANT_RECEIVE_HEAD             ( 0x55  )                   // 上位机往单片机发送的帧头

// 鏁版嵁鍙戦€佸嚱鏁版寚閽堢粦瀹?
extern uint32 seekfree_assistant_transfer (const uint8 *buff, uint32 length);
seekfree_assistant_transfer_callback_function seekfree_assistant_transfer_callback = seekfree_assistant_transfer;

// 数据接收函数指针绑定
extern uint32 seekfree_assistant_receive (uint8 *buff, uint32 length);
seekfree_assistant_receive_callback_function seekfree_assistant_receive_callback  = seekfree_assistant_receive;

#if (SEEKFREE_ASSISTANT_DEBUG_PARAM_ENABLE)
#include "zf_common_fifo.h"
static uint8 seekfree_assistant_debug_param_buffer[SEEKFREE_ASSISTANT_DEBUG_PARAM_BUFFER_SIZE];
static fifo_struct  seekfree_assistant_debug_param_fifo =
{   
    .buffer    = seekfree_assistant_debug_param_buffer, 
    .execution = FIFO_IDLE, 
    .type      = FIFO_DATA_8BIT,    
    .head      = 0, 
    .end       = 0, 
    .size      = SEEKFREE_ASSISTANT_DEBUG_PARAM_BUFFER_SIZE,    
    .max       = SEEKFREE_ASSISTANT_DEBUG_PARAM_BUFFER_SIZE,    
};
#endif

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜姹傚拰鍑芥暟
// 参数说明     *buffer                 需要校验的数据地址
// 参数说明     length                  校验长度
// 杩斿洖鍙傛暟     uint8                   鍜屽€?
// 使用示例
//-------------------------------------------------------------------------------------------------------------------
static uint8 seekfree_assistant_sum (void *buffer, uint32 length)
{
    uint8 temp_sum = 0;
    uint8 *ptr = (uint8 *)buffer;

    while(length--)
    {
        temp_sum += *ptr ++;
    }

    return temp_sum;
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CCD 鍥惧儚 閰嶇疆
// 鍙傛暟璇存槑     *ccd_obj                CCD 鏁版嵁缁撴瀯浣?
// 参数说明     data_type               数据类型 详见 seekfree_assistant_data_type_enum
// 参数说明     channel_index           CCD 通道
// 参数说明     channel_color           通道要使用的颜色
// 参数说明     data_lenght             CCD 数据长度
// 鍙傛暟璇存槑     *data_buffer            CCD 鏁版嵁缂撳啿鍖?
// 返回参数     void
// 使用示例     seekfree_assistant_ccd_config(ccd_obj, data_type, channel_index, channel_color, data_lenght, data_buffer);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_ccd_config (
    seekfree_assistant_ccd_struct *ccd_obj,
    seekfree_assistant_data_type_enum data_type,
    uint8   channel_index,
    uint16  channel_color,
    uint16  data_lenght,
    void    *data_buffer)
{
    zf_assert(NULL != ccd_obj);
    zf_assert(NULL != data_buffer);

    memset(ccd_obj, 0, sizeof(seekfree_assistant_ccd_struct));
    ccd_obj->config.head                    = SEEKFREE_ASSISTANT_SEND_HEAD;
    ccd_obj->config.cmd                     = SEEKFREE_ASSISTANT_SEND_CCD_CMD;
    ccd_obj->config.channel_index           = channel_index;

    uint16 data_max = 256;
    uint8  loop_count = SEEKFREE_ASSISTANT_CCD_RESOLUTION_DEFAULT;
    loop_count = (2 >= loop_count) ? (loop_count) : (2);
    for(uint8 i = 0; loop_count > i; i ++)
    {
        data_max *= 4;
    }

    #if (SEEKFREE_ASSISTANT_STC_DATA_ENABLE)
    // 濡傛灉鏄?STC 閭ｄ箞澶у皬绔弽涓€涓?
    ccd_obj->config.data_lenght_buffer[0]   = (uint8)((data_lenght      >> 8) & 0x00FF);
    ccd_obj->config.data_lenght_buffer[1]   = (uint8)((data_lenght      >> 0) & 0x00FF);
    ccd_obj->config.channel_color_buffer[0] = (uint8)((channel_color    >> 8) & 0x00FF);
    ccd_obj->config.channel_color_buffer[1] = (uint8)((channel_color    >> 0) & 0x00FF);
    ccd_obj->config.channel_data_max[0]     = (uint8)((data_max         >> 8) & 0x00FF);
    ccd_obj->config.channel_data_max[1]     = (uint8)((data_max         >> 0) & 0x00FF);
    #else
    ccd_obj->config.data_lenght_buffer[0]   = (uint8)((data_lenght      >> 0) & 0x00FF);
    ccd_obj->config.data_lenght_buffer[1]   = (uint8)((data_lenght      >> 8) & 0x00FF);
    ccd_obj->config.channel_color_buffer[0] = (uint8)((channel_color    >> 0) & 0x00FF);
    ccd_obj->config.channel_color_buffer[1] = (uint8)((channel_color    >> 8) & 0x00FF);
    ccd_obj->config.channel_data_max[0]     = (uint8)((data_max         >> 0) & 0x00FF);
    ccd_obj->config.channel_data_max[1]     = (uint8)((data_max         >> 8) & 0x00FF);
    #endif

    if(     SEEKFREE_ASSISTANT_STC_DATA_ENABLE
        &&  SEEKFREE_ASSISTANT_DATA_TYPE_UINT16 == data_type)
    {   // 濡傛灉鏄?uint16 绫诲瀷鏁版嵁 涓旀槸 STC 鍗曠墖鏈?閭ｄ箞鏁版嵁绫诲瀷淇敼涓?0x02
        ccd_obj->config.data_type           = data_type + 1;
    }
    else
    {   // 鍚﹀垯鐨勮瘽灏辨甯?uint8 鏁版嵁鎴栬€?uint16 鏁版嵁
        ccd_obj->config.data_type           = data_type;
    }

    // 璁板綍瀹為檯鏁版嵁瀛楄妭鏁?濡傛灉鏄?uint16 鍒欓渶瑕佺炕鍊嶆暟鎹暱搴?
    ccd_obj->buffer_byte_size               = data_lenght * ((data_type) ? (2) : (1));
    // 鐒跺悗璁板綍瀵瑰簲鏁版嵁缂撳啿鍖?
    ccd_obj->data_buffer                    = data_buffer;

    // 鍜屾牎楠岃绠?
    ccd_obj->config.check_sum  = SEEKFREE_ASSISTANT_SEND_HEAD;
    ccd_obj->config.check_sum += seekfree_assistant_sum(
        &(ccd_obj->config.cmd),
        sizeof(ccd_obj->config) - 2);
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CCD 鍥惧儚 鍙戦€佸嚱鏁?
// 鍙傛暟璇存槑     *ccd_obj                CCD 鏁版嵁缁撴瀯浣?
// 返回参数     void
// 使用示例     seekfree_assistant_ccd_send(ccd_obj);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_ccd_send (seekfree_assistant_ccd_struct *ccd_obj)
{
    seekfree_assistant_transfer_callback(
        (const uint8 *)ccd_obj,
        sizeof(ccd_obj->config));
    seekfree_assistant_transfer_callback(
        (const uint8 *)(ccd_obj->data_buffer),
        ccd_obj->buffer_byte_size);
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CAMERA 鍥惧儚 閰嶇疆
// 鍙傛暟璇存槑     *camera_obj             CAMERA 鏁版嵁缁撴瀯浣?
// 参数说明     camera_type             CAMERA 类型 详见 seekfree_assistant_camera_type_enum
// 参数说明     image_width             CAMERA 图像宽度
// 参数说明     image_height            CAMERA 图像高度
// 鍙傛暟璇存槑     *data_buffer            CAMERA 鍥惧儚缂撳啿鍖?
// 返回参数     void
// 使用示例     seekfree_assistant_camera_config(camera_obj, camera_type, image_width, image_height, data_buffer);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_camera_config (
    seekfree_assistant_camera_struct *camera_obj,
    seekfree_assistant_camera_type_enum camera_type,
    uint16  image_width,
    uint16  image_height,
    void    *data_buffer)
{
    zf_assert(NULL != camera_obj);

    memset(camera_obj, 0, sizeof(seekfree_assistant_camera_struct));
    camera_obj->config.head                     = SEEKFREE_ASSISTANT_SEND_HEAD;
    camera_obj->config.cmd                      = SEEKFREE_ASSISTANT_SEND_CAMERA_CMD;
    camera_obj->config.camera_type              = camera_type;

    #if (SEEKFREE_ASSISTANT_STC_DATA_ENABLE)
    // 濡傛灉鏄?STC 閭ｄ箞澶у皬绔弽涓€涓?
    camera_obj->config.image_width_buffer[0]    = (uint8)((image_width  >> 8) & 0x00FF);
    camera_obj->config.image_width_buffer[1]    = (uint8)((image_width  >> 0) & 0x00FF);
    camera_obj->config.image_height_buffer[0]   = (uint8)((image_height >> 8) & 0x00FF);
    camera_obj->config.image_height_buffer[1]   = (uint8)((image_height >> 0) & 0x00FF);
    #else
    camera_obj->config.image_width_buffer[0]    = (uint8)((image_width  >> 0) & 0x00FF);
    camera_obj->config.image_width_buffer[1]    = (uint8)((image_width  >> 8) & 0x00FF);
    camera_obj->config.image_height_buffer[0]   = (uint8)((image_height >> 0) & 0x00FF);
    camera_obj->config.image_height_buffer[1]   = (uint8)((image_height >> 8) & 0x00FF);
    #endif

    if(     SEEKFREE_ASSISTANT_STC_DATA_ENABLE
        &&  SEEKFREE_ASSISTANT_CAMERA_TYPE_RGB565 == camera_type
        &&  NULL != data_buffer)
    {
        camera_obj->config.data_type            = 0x02;
    }
    else
    {
        camera_obj->config.data_type            = (NULL == data_buffer) ? (0x00) : (0x01);
    }

    // 濡傛灉鏄?RGB565 鍥惧儚 閭ｄ箞鏁版嵁瀛楄妭鏁扮炕鍊?
    camera_obj->buffer_byte_size                = 
            image_width * image_height
        *   ((SEEKFREE_ASSISTANT_CAMERA_TYPE_RGB565 == camera_type) ? (2) : (1));
    camera_obj->buffer_byte_size                = 
            (SEEKFREE_ASSISTANT_CAMERA_TYPE_BINARY == camera_type)
        ?   (camera_obj->buffer_byte_size / 8)
        :   (camera_obj->buffer_byte_size);
    camera_obj->data_buffer                     = data_buffer;

    // 鍜屾牎楠岃绠?
    camera_obj->config.check_sum  = SEEKFREE_ASSISTANT_SEND_HEAD;
    camera_obj->config.check_sum += seekfree_assistant_sum(
        &(camera_obj->config.cmd),
        sizeof(camera_obj->config) - 2);
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CAMERA 鍥惧儚 鍙戦€佸嚱鏁?
// 鍙傛暟璇存槑     *camera_obj             CAMERA 鏁版嵁缁撴瀯浣?
// 返回参数     void
// 使用示例     seekfree_assistant_camera_send(camera_obj);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_camera_send (seekfree_assistant_camera_struct *camera_obj)
{
    seekfree_assistant_transfer_callback(
        (const uint8 *)camera_obj,
        sizeof(camera_obj->config));
    if(NULL != camera_obj->data_buffer)
    {
        seekfree_assistant_transfer_callback(
            (const uint8 *)(camera_obj->data_buffer),
            camera_obj->buffer_byte_size);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CAMERA 杈圭嚎 閰嶇疆
// 鍙傛暟璇存槑     *camera_boundary_obj    CAMERA 杈圭嚎 鏁版嵁缁撴瀯浣?
// 参数说明     data_type               数据类型 详见 seekfree_assistant_data_type_enum
// 参数说明     color                   要使用的颜色
// 参数说明     boundary_lenght         CAMERA 边线 长度
// 鍙傛暟璇存槑     *data_buffer            CAMERA 杈圭嚎 鍥惧儚缂撳啿鍖?
// 返回参数     void
// 使用示例     seekfree_assistant_camera_boundary_config(camera_boundary_obj, data_type, color, boundary_lenght, data_buffer);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_camera_boundary_config (
    seekfree_assistant_camera_boundary_struct *camera_boundary_obj,
    seekfree_assistant_data_type_enum data_type,
    uint16  color,
    uint16  boundary_lenght,
    void    *data_buffer)
{
    zf_assert(NULL != camera_boundary_obj);
    zf_assert(NULL != data_buffer);

    memset(camera_boundary_obj, 0, sizeof(seekfree_assistant_camera_boundary_struct));
    camera_boundary_obj->config.head                = SEEKFREE_ASSISTANT_SEND_HEAD;
    camera_boundary_obj->config.cmd                 = SEEKFREE_ASSISTANT_SEND_CAMERA_BOUNDARY_CMD;

    if(     SEEKFREE_ASSISTANT_STC_DATA_ENABLE
        &&  SEEKFREE_ASSISTANT_DATA_TYPE_UINT16 == data_type)
    {   // 濡傛灉鏄?uint16 绫诲瀷鏁版嵁 涓旀槸 STC 鍗曠墖鏈?閭ｄ箞鏁版嵁绫诲瀷淇敼涓?0x02
        camera_boundary_obj->config.data_type       = data_type + 1;
    }
    else
    {   // 鍚﹀垯鐨勮瘽灏辨甯?uint8 鏁版嵁鎴栬€?uint16 鏁版嵁
        camera_boundary_obj->config.data_type       = data_type;
    }

    #if (SEEKFREE_ASSISTANT_STC_DATA_ENABLE)
    // 濡傛灉鏄?STC 閭ｄ箞澶у皬绔弽涓€涓?
    camera_boundary_obj->config.boundary_lenght_buffer[0]   = (uint8)((boundary_lenght  >> 8) & 0x00FF);
    camera_boundary_obj->config.boundary_lenght_buffer[1]   = (uint8)((boundary_lenght  >> 0) & 0x00FF);
    camera_boundary_obj->config.color_buffer[0]             = (uint8)((color            >> 8) & 0x00FF);
    camera_boundary_obj->config.color_buffer[1]             = (uint8)((color            >> 0) & 0x00FF);
    #else
    camera_boundary_obj->config.boundary_lenght_buffer[0]   = (uint8)((boundary_lenght  >> 0) & 0x00FF);
    camera_boundary_obj->config.boundary_lenght_buffer[1]   = (uint8)((boundary_lenght  >> 8) & 0x00FF);
    camera_boundary_obj->config.color_buffer[0]             = (uint8)((color            >> 0) & 0x00FF);
    camera_boundary_obj->config.color_buffer[1]             = (uint8)((color            >> 8) & 0x00FF);
    #endif

    camera_boundary_obj->buffer_byte_size   = 
            boundary_lenght * 2
        *   ((SEEKFREE_ASSISTANT_DATA_TYPE_UINT8 == data_type) ? (1) : (2));
    camera_boundary_obj->data_buffer        = data_buffer;

    // 鍜屾牎楠岃绠?
    camera_boundary_obj->config.check_sum  = SEEKFREE_ASSISTANT_SEND_HEAD;
    camera_boundary_obj->config.check_sum += seekfree_assistant_sum(
        &(camera_boundary_obj->config.cmd),
        sizeof(camera_boundary_obj->config) - 2);
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CAMERA 杈圭嚎 鍙戦€佸嚱鏁?
// 鍙傛暟璇存槑     *camera_boundary_obj    CAMERA 杈圭嚎 鏁版嵁缁撴瀯浣?
// 返回参数     void
// 使用示例     seekfree_assistant_camera_boundary_send(camera_boundary_obj);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_camera_boundary_send (seekfree_assistant_camera_boundary_struct *camera_boundary_obj)
{
    seekfree_assistant_transfer_callback(
        (const uint8 *)camera_boundary_obj,
        sizeof(camera_boundary_obj->config));
    seekfree_assistant_transfer_callback(
        (const uint8 *)(camera_boundary_obj->data_buffer),
        camera_boundary_obj->buffer_byte_size);
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CAMERA 鐭╁舰妗嗙嚎 鍙戦€佸嚱鏁?
// 鍙傛暟璇存槑     x                       X 杞村潗鏍?
// 鍙傛暟璇存槑     y                       Y 杞村潗鏍?缂撳啿
// 参数说明     width                   矩形宽度
// 参数说明     height                  矩形高度
// 参数说明     color                   矩形颜色
// 返回参数     void
// 使用示例     seekfree_assistant_camera_rectangular_send(x, y, width, height, color);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_camera_rectangular_send (uint16 x, uint16 y, uint16 width, uint16 height, uint16 color)
{
    seekfree_assistant_camera_rectangular_struct camera_rectangular_obj;
    memset(&camera_rectangular_obj, 0, sizeof(seekfree_assistant_camera_rectangular_struct));
    camera_rectangular_obj.head     = SEEKFREE_ASSISTANT_SEND_HEAD;
    camera_rectangular_obj.cmd      = SEEKFREE_ASSISTANT_SEND_CAMERA_RECTANGULAR_CMD;

    #if (SEEKFREE_ASSISTANT_STC_DATA_ENABLE)
    // 濡傛灉鏄?STC 閭ｄ箞澶у皬绔弽涓€涓?
    camera_rectangular_obj.x_axis_buffer[0]     = (uint8)((x        >> 8) & 0x00FF);
    camera_rectangular_obj.x_axis_buffer[1]     = (uint8)((x        >> 0) & 0x00FF);
    camera_rectangular_obj.y_axis_buffer[0]     = (uint8)((y        >> 8) & 0x00FF);
    camera_rectangular_obj.y_axis_buffer[1]     = (uint8)((y        >> 0) & 0x00FF);
    camera_rectangular_obj.width_buffer[0]      = (uint8)((width    >> 8) & 0x00FF);
    camera_rectangular_obj.width_buffer[1]      = (uint8)((width    >> 0) & 0x00FF);
    camera_rectangular_obj.height_buffer[0]     = (uint8)((height   >> 8) & 0x00FF);
    camera_rectangular_obj.height_buffer[1]     = (uint8)((height   >> 0) & 0x00FF);
    camera_rectangular_obj.color_buffer[0]      = (uint8)((color    >> 8) & 0x00FF);
    camera_rectangular_obj.color_buffer[1]      = (uint8)((color    >> 0) & 0x00FF);
    #else
    camera_rectangular_obj.x_axis_buffer[0]     = (uint8)((x        >> 0) & 0x00FF);
    camera_rectangular_obj.x_axis_buffer[1]     = (uint8)((x        >> 8) & 0x00FF);
    camera_rectangular_obj.y_axis_buffer[0]     = (uint8)((y        >> 0) & 0x00FF);
    camera_rectangular_obj.y_axis_buffer[1]     = (uint8)((y        >> 8) & 0x00FF);
    camera_rectangular_obj.width_buffer[0]      = (uint8)((width    >> 0) & 0x00FF);
    camera_rectangular_obj.width_buffer[1]      = (uint8)((width    >> 8) & 0x00FF);
    camera_rectangular_obj.height_buffer[0]     = (uint8)((height   >> 0) & 0x00FF);
    camera_rectangular_obj.height_buffer[1]     = (uint8)((height   >> 8) & 0x00FF);
    camera_rectangular_obj.color_buffer[0]      = (uint8)((color    >> 0) & 0x00FF);
    camera_rectangular_obj.color_buffer[1]      = (uint8)((color    >> 8) & 0x00FF);
    #endif

    // 鍜屾牎楠岃绠?
    camera_rectangular_obj.check_sum            = SEEKFREE_ASSISTANT_SEND_HEAD;
    camera_rectangular_obj.check_sum           += seekfree_assistant_sum(
        &(camera_rectangular_obj.cmd),
        sizeof(camera_rectangular_obj) - 2);

    seekfree_assistant_transfer_callback(
        (const uint8 *)&camera_rectangular_obj,
        sizeof(camera_rectangular_obj));
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 铏氭嫙绀烘尝鍣?閰嶇疆
// 参数说明     *oscilloscope_obj       示波器数据结构体
// 鍙傛暟璇存槑     channel_max             鏈€澶ч€氶亾鏁伴噺 鑼冨洿鏄?[1, SEEKFREE_ASSISTANT_OSCILLOSCOPE_MAX] 瓒呰繃鑼冨洿浼氱缉闄愬埌杩欎釜鑼冨洿
// 返回参数     void
// 使用示例     seekfree_assistant_oscilloscope_config(oscilloscope_obj, SEEKFREE_ASSISTANT_OSCILLOSCOPE_MAX);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_oscilloscope_config (
    seekfree_assistant_oscilloscope_struct *oscilloscope_obj,
    uint8 channel_max,
    void *data_buffer)
{
    zf_assert(NULL != oscilloscope_obj);
    zf_assert(NULL != data_buffer);

    memset(oscilloscope_obj, 0, sizeof(seekfree_assistant_oscilloscope_struct));
    oscilloscope_obj->config.head           = SEEKFREE_ASSISTANT_SEND_HEAD;
    oscilloscope_obj->config.cmd            = SEEKFREE_ASSISTANT_SEND_OSCILLOSCOPE_CMD;
    oscilloscope_obj->config.channel_max    = 
            (SEEKFREE_ASSISTANT_OSCILLOSCOPE_MAX <= channel_max)
        ?   (SEEKFREE_ASSISTANT_OSCILLOSCOPE_MAX)
        :   ((0 == channel_max) ? (1) : (channel_max));
    oscilloscope_obj->config.data_type      = (SEEKFREE_ASSISTANT_STC_DATA_ENABLE) ? (0x01) : (0x00);
    oscilloscope_obj->buffer_byte_size      = oscilloscope_obj->config.channel_max * 4;
    oscilloscope_obj->data_buffer           = data_buffer;
}

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 铏氭嫙绀烘尝鍣?鍙戦€佸嚱鏁?
// 参数说明     *seekfree_assistant_oscilloscope  示波器数据结构体
// 返回参数     void
// 使用示例     seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_oscilloscope_send (seekfree_assistant_oscilloscope_struct *oscilloscope_obj)
{
    // 鍜屾牎楠岃绠?
    oscilloscope_obj->config.check_sum  = SEEKFREE_ASSISTANT_SEND_HEAD;
    oscilloscope_obj->config.check_sum += seekfree_assistant_sum(
        &(oscilloscope_obj->config.cmd),
        sizeof(oscilloscope_obj->config) - 2);
    oscilloscope_obj->config.check_sum += seekfree_assistant_sum(
        (oscilloscope_obj->data_buffer),
        oscilloscope_obj->buffer_byte_size);

    seekfree_assistant_transfer_callback(
        (const uint8 *)oscilloscope_obj,
        sizeof(oscilloscope_obj->config));
    seekfree_assistant_transfer_callback(
        (const uint8 *)(oscilloscope_obj->data_buffer),
        oscilloscope_obj->buffer_byte_size);
}

#if (SEEKFREE_ASSISTANT_DEBUG_PARAM_ENABLE)
//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 铏氭嫙绀烘尝鍣?鍙戦€佸嚱鏁?
// 参数说明     *debug_param_obj        示波器数据结构体
// 返回参数     void
// 使用示例     seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_debug_param_analysis (seekfree_assistant_debug_param_struct *debug_param_obj)
{
    zf_assert(NULL != debug_param_obj);

    seekfree_assistant_debug_param_cmd_struct debug_param_cmd_obj;              // 新建一个数据包
    uint8   *debug_param_cmd_pointer = (uint8 *)&debug_param_cmd_obj;           // 用一个指针指向数据包方便操作
    uint8   temp_sum = 0xFF;                                                    // 鏍￠獙鍜屼复鏃跺彉閲?
    uint32  read_length = 0;                                                    // 璇诲彇闀垮害鐢ㄤ复鏃跺彉閲?

    // 尝试读取一个数据包
    // 濡傛灉涓嶆槸鑷畾涔夌殑浼犺緭鏂瑰紡鍒欎粠鎺ユ敹鍥炶皟涓鍙栨暟鎹?
    read_length = seekfree_assistant_receive_callback(
        debug_param_cmd_pointer,
        sizeof(seekfree_assistant_debug_param_cmd_struct));
    if(read_length)
    {   // 濡傛灉鏈夋暟鎹?灏嗚鍙栧埌鐨勬暟鎹啓鍏IFO
        fifo_write_buffer(
            &seekfree_assistant_debug_param_fifo,
            debug_param_cmd_pointer,
            read_length);
    }

    while(  sizeof(seekfree_assistant_debug_param_cmd_struct)
        <=  fifo_used(&seekfree_assistant_debug_param_fifo))
    {   // 濡傛灉 FIFO 涓暟鎹噺澶т簬涓€涓暟鎹寘 閭ｄ箞灏辫繘琛岃В鏋?
        // 直接读一个数据包长度
        read_length = sizeof(seekfree_assistant_debug_param_cmd_struct);
        fifo_read_buffer(
            &seekfree_assistant_debug_param_fifo,
            debug_param_cmd_pointer,
            &read_length,
            FIFO_READ_ONLY);

        if(     SEEKFREE_ASSISTANT_RECEIVE_HEAD == debug_param_cmd_pointer[0]
            &&  SEEKFREE_ASSISTANT_RECEIVE_DEBUG_PARAM_CMD == debug_param_cmd_pointer[2])
        {   // 鐩存帴鍖归厤涓婂抚澶?骞朵笖鍔熻兘瀛椾篃鍖归厤
            temp_sum = debug_param_cmd_obj.check_sum;                           // 璇诲彇鏁版嵁鍖呯殑鏍￠獙鍜?
            debug_param_cmd_obj.check_sum = 0;                                  // 娓呯┖鍖呭唴鏍￠獙鍜屽€?鏂逛究璁＄畻鏁村寘鏍￠獙鍜?
            if( temp_sum ==  seekfree_assistant_sum(debug_param_cmd_pointer, sizeof(seekfree_assistant_debug_param_cmd_struct)))
            {   // 鍜屾牎楠屾垚鍔熶繚瀛樻暟鎹?
                debug_param_obj->data[debug_param_cmd_obj.channel_index - 1] = debug_param_cmd_obj.dat.data_float;
                #if (SEEKFREE_ASSISTANT_STC_DATA_ENABLE)
                // 濡傛灉鏄?STC 閭ｄ箞澶у皬绔弽涓€涓?
                debug_param_obj->dat.data_buffer[0] ^= debug_param_obj->dat.data_buffer[3];
                debug_param_obj->dat.data_buffer[3] ^= debug_param_obj->dat.data_buffer[0];
                debug_param_obj->dat.data_buffer[0] ^= debug_param_obj->dat.data_buffer[3];
                debug_param_obj->dat.data_buffer[1] ^= debug_param_obj->dat.data_buffer[2];
                debug_param_obj->dat.data_buffer[2] ^= debug_param_obj->dat.data_buffer[1];
                debug_param_obj->dat.data_buffer[1] ^= debug_param_obj->dat.data_buffer[2];
                #endif
                debug_param_obj->update_flag[debug_param_cmd_obj.channel_index - 1] = 1;
                temp_sum = 0x00;
            }
            else
            {   // 濡傛灉鏍￠獙鍜屽尮閰嶉敊璇?缃綅涓存椂鏍￠獙鍜屼负 0xFF 琛ㄧず瑙ｆ瀽閿欒
                temp_sum = 0xFF;
            }
        }
        else
        {   // 如果匹配不上帧头和功能字 置位临时校验和为 0xFF 表示解析错误
            temp_sum = 0xFF;
        }

        if(0xFF == temp_sum)
        {   // 濡傛灉璺戝畬涓€閬嶅寘瑙ｆ瀽鍚庝复鏃舵牎楠屽拰涓?0xFF 閭ｄ箞灏辨槸瑙ｆ瀽閿欒 浠庢暟鎹腑瀵绘壘涓嬩竴涓抚澶?
            for(read_length = 1; sizeof(seekfree_assistant_debug_param_cmd_struct) > read_length; read_length ++)
            {   // 因为读取的一整包 所以最大遍历一整包
                if(SEEKFREE_ASSISTANT_RECEIVE_HEAD == debug_param_cmd_pointer[read_length])
                {   // 鎵惧埌涓嬩釜甯уご灏遍€€鍑?
                    break;
                }
            }
        }

        // 涓㈠純鏃犻渶浣跨敤鐨勬暟鎹?
        fifo_read_buffer(
            &seekfree_assistant_debug_param_fifo,
            debug_param_cmd_pointer,
            &read_length,
            FIFO_READ_AND_CLEAN);
    }
}
#endif

// transport binding and interface init (merged from seekfree_assistant_interface)

uint32 seekfree_assistant_transfer (const uint8 *buff, uint32 length)
{
    
    // 当选择自定义通讯方式时 需要自行完成数据发送功能
    return length;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     逐飞助手接收数据函数
// 参数说明     *buff           需要接收的数据地址
// 参数说明     length          要接收的数据最大长度
// 返回参数     uint32          接收到的数据长度
// 使用示例
//-------------------------------------------------------------------------------------------------------------------
uint32 seekfree_assistant_receive (uint8 *buff, uint32 length)
{
    // 当选择自定义通讯方式时 需要自行完成数据接收功能
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     逐飞助手接口 初始化
// 参数说明
// 返回参数     void
// 使用示例     seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI); 使用高速WIFI SPI模块进行数据收发
// 备注         需要自行调用设备的初始化，例如使用无线转串口进行数据的收发，则需要自行调用无线转串口的初始化，然后再调用seekfree_assistant_interface_init完成逐飞助手的接口初始化
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_interface_init (seekfree_assistant_transfer_device_enum transfer_device)
{
    switch(transfer_device)
    {
        case SEEKFREE_ASSISTANT_DEBUG_UART:
        {
            seekfree_assistant_transfer_callback = debug_send_buffer;
            seekfree_assistant_receive_callback = debug_read_ring_buffer;
        }break;
        
        case SEEKFREE_ASSISTANT_WIRELESS_UART:
        {
            seekfree_assistant_transfer_callback = wireless_uart_send_buffer;
            seekfree_assistant_receive_callback = wireless_uart_read_buffer;
        }break;
        
        case SEEKFREE_ASSISTANT_CH9141:
        {
            seekfree_assistant_transfer_callback = bluetooth_ch9141_send_buffer;
            seekfree_assistant_receive_callback = bluetooth_ch9141_read_buffer;
        }break;
        
        case SEEKFREE_ASSISTANT_WIFI_UART:
        {
            seekfree_assistant_transfer_callback = wifi_uart_send_buffer;
            seekfree_assistant_receive_callback = wifi_uart_read_buffer;
        }break;
        
        case SEEKFREE_ASSISTANT_WIFI_SPI:
        {
            seekfree_assistant_transfer_callback = wifi_send_buffer;
            seekfree_assistant_receive_callback = wifi_read_buffer;
        }break;
        
        case SEEKFREE_ASSISTANT_CUSTOM:
        {         
            // 根据自己的需求 自行实现seekfree_assistant_transfer与seekfree_assistant_receive函数，完成数据的收发
            
        }break;
    }
}
