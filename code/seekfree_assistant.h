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
#ifndef _seekfree_assistant_h_
#define _seekfree_assistant_h_

#include "zf_common_typedef.h"

// CCD 数据类型枚举
typedef enum
{
    SEEKFREE_ASSISTANT_DATA_TYPE_UINT8                      ,
    SEEKFREE_ASSISTANT_DATA_TYPE_UINT16                     ,
}seekfree_assistant_data_type_enum;

// CCD 数据类型枚举
typedef enum
{
    SEEKFREE_ASSISTANT_CCD_RESOLUTION_8BIT                  ,                   // 8位分辨率
    SEEKFREE_ASSISTANT_CCD_RESOLUTION_10BIT                 ,                   // 10位分辨率
    SEEKFREE_ASSISTANT_CCD_RESOLUTION_12BIT                 ,                   // 12位分辨率
}seekfree_assistant_ccd_resolution_enum;

// 鎽勫儚澶寸被鍨嬫灇涓?
typedef enum
{
    // 按照图像类型定义
    SEEKFREE_ASSISTANT_CAMERA_TYPE_BINARY           = 0x01  ,
    SEEKFREE_ASSISTANT_CAMERA_TYPE_GRAY                     ,
    SEEKFREE_ASSISTANT_CAMERA_TYPE_RGB565                   ,

    // 鎽勫儚澶村瀷鍙峰尮閰嶅畾涔?
    SEEKFREE_ASSISTANT_CAMERA_TYPE_OV7725_BIN       = 0x01  ,
    SEEKFREE_ASSISTANT_CAMERA_TYPE_MT9V03X                  ,
    SEEKFREE_ASSISTANT_CAMERA_TYPE_SCC8660                  ,
}seekfree_assistant_camera_type_enum;

#define SEEKFREE_ASSISTANT_STC_DATA_ENABLE          ( 0     )                   // STC 单片机需要使能这个宏定义

#define SEEKFREE_ASSISTANT_OSCILLOSCOPE_MAX         ( 16    )                   // 定义示波器的最大通道数量
#define SEEKFREE_ASSISTANT_CCD_RESOLUTION_DEFAULT   ( SEEKFREE_ASSISTANT_CCD_RESOLUTION_12BIT ) // 榛樿 CCD 鐨勭簿搴?鐢ㄦ潵纭涓婁綅鏈虹旱杞撮暱搴?

#define SEEKFREE_ASSISTANT_DEBUG_PARAM_ENABLE       ( 1     )                   // 1：使能参数调节的功能  0：关闭参数调节的功能
#if (SEEKFREE_ASSISTANT_DEBUG_PARAM_ENABLE)
#define SEEKFREE_ASSISTANT_DEBUG_PARAM_MAX          ( 8     )                   // 定义调试参数的最大通道数量
#define SEEKFREE_ASSISTANT_DEBUG_PARAM_BUFFER_SIZE  ( 64    )                   // 定义调试参数的缓冲区大小
#endif

typedef struct
{
    struct
    {
        uint8   head                        ;                                   // 帧头
        uint8   check_sum                   ;                                   // 鍜屾牎楠?
        uint8   cmd                         ;                                   // 鍛戒护鍔熻兘瀛?
        uint8   channel_index               ;                                   // 通道索引
        uint8   data_lenght_buffer[2]       ;                                   // CCD 数据长度 缓冲
        uint8   channel_color_buffer[2]     ;                                   // 通道颜色 缓冲
        uint8   channel_data_max[2]         ;                                   // 閫氶亾鏈€澶у€?缂撳啿
        uint8   data_type                   ;                                   // 鏁版嵁绫诲瀷 鐢ㄤ簬纭澶у皬绔?
        uint8   reserve                     ;                                   // 保留
    }config;
    uint16      buffer_byte_size            ;                                   // 鏁版嵁缂撳啿鍖?瀹為檯瀛楄妭澶у皬
    void        *data_buffer                ;                                   // 鏁版嵁缂撳啿鍖?
}seekfree_assistant_ccd_struct;

typedef struct
{
    struct
    {
        uint8   head                        ;                                   // 帧头
        uint8   check_sum                   ;                                   // 鍜屾牎楠?
        uint8   cmd                         ;                                   // 鍛戒护鍔熻兘瀛?
        uint8   camera_type                 ;                                   // 鎽勫儚澶寸被鍨?
        uint8   image_width_buffer[2]       ;                                   // 图像宽度 缓冲
        uint8   image_height_buffer[2]      ;                                   // 图像高度 缓冲
        uint8   data_type                   ;                                   // 鏁版嵁绫诲瀷 鐢ㄤ簬纭澶у皬绔?
        uint8   reserve[3]                  ;                                   // 保留
    }config;
    uint32      buffer_byte_size            ;                                   // 鏁版嵁缂撳啿鍖?瀹為檯瀛楄妭澶у皬
    void        *data_buffer                ;                                   // 鏁版嵁缂撳啿鍖?
}seekfree_assistant_camera_struct;

typedef struct
{
    struct
    {
        uint8   head                        ;                                   // 帧头
        uint8   check_sum                   ;                                   // 鍜屾牎楠?
        uint8   cmd                         ;                                   // 鍛戒护鍔熻兘瀛?
        uint8   data_type                   ;                                   // 鏁版嵁绫诲瀷 鐢ㄤ簬纭澶у皬绔?
        uint8   boundary_lenght_buffer[2]   ;                                   // 边线长度 缓冲
        uint8   color_buffer[2]             ;                                   // 通道颜色 缓冲
    }config;
    uint32      buffer_byte_size            ;                                   // 鏁版嵁缂撳啿鍖?瀹為檯瀛楄妭澶у皬
    void        *data_buffer                ;                                   // 鏁版嵁缂撳啿鍖?
}seekfree_assistant_camera_boundary_struct;

typedef struct
{
    uint8       head                        ;                                   // 帧头
    uint8       check_sum                   ;                                   // 鍜屾牎楠?
    uint8       cmd                         ;                                   // 鍛戒护鍔熻兘瀛?
    uint8       reserve                     ;                                   // 保留
    uint8       x_axis_buffer[2]            ;                                   // X 杞村潗鏍?缂撳啿
    uint8       y_axis_buffer[2]            ;                                   // Y 杞村潗鏍?缂撳啿
    uint8       width_buffer[2]             ;                                   // 矩形宽度 缓冲
    uint8       height_buffer[2]            ;                                   // 矩形高度 缓冲
    uint8       color_buffer[2]             ;                                   // 矩形颜色 缓冲
}seekfree_assistant_camera_rectangular_struct;

typedef struct
{
    struct
    {
        uint8   head                        ;                                   // 帧头
        uint8   check_sum                   ;                                   // 鍜屾牎楠?
        uint8   cmd                         ;                                   // 鍛戒护鍔熻兘瀛?
        uint8   channel_max                 ;                                   // 通道数量
        uint8   data_type                   ;                                   // 鏁版嵁绫诲瀷 鐢ㄤ簬纭澶у皬绔?
        uint8   reserve[3]                  ;                                   // 保留
    }config;
    uint32      buffer_byte_size            ;                                   // 鏁版嵁缂撳啿鍖?瀹為檯瀛楄妭澶у皬
    void        *data_buffer                ;                                   // 鏁版嵁缂撳啿鍖?
}seekfree_assistant_oscilloscope_struct;

typedef union
{
    uint8   data_uint8[4]                   ;
    float   data_float                      ;
}seekfree_assistant_param_struct;

typedef struct
{
    uint8       head                        ;                                   // 帧头
    uint8       check_sum                   ;                                   // 鍜屾牎楠?
    uint8       cmd                         ;                                   // 鍛戒护鍔熻兘瀛?
    uint8       channel_index               ;                                   // 通道索引
    seekfree_assistant_param_struct dat     ;                                   // 涓€涓暟鎹?

}seekfree_assistant_debug_param_cmd_struct;

typedef struct
{
    uint8 x;
    uint8 y;
}seekfree_assistant_camera_boundary_uint8_struct;


typedef struct
{
    uint8 x;
    uint8 y;
}seekfree_assistant_camera_boundary_uint16_struct;

typedef struct
{
    float   data[SEEKFREE_ASSISTANT_DEBUG_PARAM_MAX]        ;
    uint8   update_flag[SEEKFREE_ASSISTANT_DEBUG_PARAM_MAX] ;
}seekfree_assistant_debug_param_struct;

typedef enum
{
    SEEKFREE_ASSISTANT_DEBUG_UART,      // 调试串口    使用的串口由DEBUG_UART_INDEX宏定义指定
    SEEKFREE_ASSISTANT_WIRELESS_UART,   // 无线转串口
    SEEKFREE_ASSISTANT_CH9141,          // CH9141蓝牙
    SEEKFREE_ASSISTANT_WIFI_UART,       // WIFI转串口
    SEEKFREE_ASSISTANT_WIFI_SPI,        // 高速WIFI SPI
    SEEKFREE_ASSISTANT_CUSTOM,          // 自定义通讯方式 需要自行seekfree_assistant_transfer与seekfree_assistant_receive函数
}seekfree_assistant_transfer_device_enum;

typedef uint32 (*seekfree_assistant_transfer_callback_function) (const uint8 *buff, uint32 length);
typedef uint32 (*seekfree_assistant_receive_callback_function)  (uint8 *buff, uint32 length);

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
    void    *data_buffer);

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CCD 鍥惧儚 鍙戦€佸嚱鏁?
// 鍙傛暟璇存槑     *ccd_obj            CCD 鏁版嵁缁撴瀯浣?
// 返回参数     void
// 使用示例     seekfree_assistant_ccd_send(ccd_obj);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_ccd_send (seekfree_assistant_ccd_struct *ccd_obj);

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
    void    *data_buffer);

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CAMERA 鍥惧儚 鍙戦€佸嚱鏁?
// 鍙傛暟璇存槑     *camera_obj             CAMERA 鏁版嵁缁撴瀯浣?
// 返回参数     void
// 使用示例     seekfree_assistant_camera_send(camera_obj);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_camera_send (seekfree_assistant_camera_struct *camera_obj);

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
    void    *data_buffer);

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 CAMERA 杈圭嚎 鍙戦€佸嚱鏁?
// 鍙傛暟璇存槑     *camera_boundary_obj    CAMERA 杈圭嚎 鏁版嵁缁撴瀯浣?
// 返回参数     void
// 使用示例     seekfree_assistant_camera_boundary_send(camera_boundary_obj);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_camera_boundary_send (seekfree_assistant_camera_boundary_struct *camera_boundary_obj);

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
void seekfree_assistant_camera_rectangular_send (uint16 x, uint16 y, uint16 width, uint16 height, uint16 color);

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 铏氭嫙绀烘尝鍣?閰嶇疆
// 参数说明     *oscilloscope_obj       示波器数据结构体
// 鍙傛暟璇存槑     channel_max             鏈€澶ч€氶亾鏁伴噺 鑼冨洿鏄?[1, 16] 瓒呰繃鑼冨洿浼氱缉闄愬埌杩欎釜鑼冨洿
// 返回参数     void
// 使用示例     seekfree_assistant_oscilloscope_config(oscilloscope_obj, 16);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_oscilloscope_config (
    seekfree_assistant_oscilloscope_struct *oscilloscope_obj,
    uint8 channel_max,
    void *data_buffer);

//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 铏氭嫙绀烘尝鍣?鍙戦€佸嚱鏁?
// 参数说明     *seekfree_assistant_oscilloscope  示波器数据结构体
// 返回参数     void
// 使用示例     seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_oscilloscope_send (seekfree_assistant_oscilloscope_struct *oscilloscope_obj);

#if (SEEKFREE_ASSISTANT_DEBUG_PARAM_ENABLE)
//-------------------------------------------------------------------------------------------------------------------
// 鍑芥暟绠€浠?    閫愰鍔╂墜 铏氭嫙绀烘尝鍣?鍙戦€佸嚱鏁?
// 参数说明     *debug_param_obj        示波器数据结构体
// 返回参数     void
// 使用示例     seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
//-------------------------------------------------------------------------------------------------------------------
void seekfree_assistant_debug_param_analysis (seekfree_assistant_debug_param_struct *debug_param_obj);
#endif

// Bind the transport used by the assistant (merged from seekfree_assistant_interface)
void    seekfree_assistant_interface_init   (seekfree_assistant_transfer_device_enum transfer_device);

#endif
