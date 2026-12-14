/*********************************************************************************************************************
* 文件名称          vision_host
* 功能描述         把 vision/vision.c 的开放函数逐个导出，供 Python(ctypes) 调用
*
* 与 vision 模块的分工
* -------------------
*   本文件**不实现任何算法**，也不改变参数语义。
*   每个导出函数就是对应 vision 函数的一层薄包装，只做两件事：
*       ① 把 Python 传来的指针/标量转成 C 调用
*       ② 把结果通过返回值/出参交回去
*
*   这样验证台看到的行为**就是固件里会有的行为**，不存在"桌面特供"路径。
*
* 为什么用扁平指针参数，不直接导出结构体
* --------------------------------------
*   Python 用 ctypes 按字节逐字段映射结构体，一旦 C 侧字段宽度、对齐或顺序变了，
*   映射就错位，而错位不会报错，只会算出乱数 —— 这种 bug 极难查。
*   当前 vision 模块的接口本来就只有指针和标量，没有结构体，所以直接照抄。
*
* ⚠ 平台守卫是必须的
* -------------------
*   本项目的 CDT 索引会扫描整个工程，放在 tools/ 下的 .c 也会被生成 subdir.mk
*   编进固件。而 TASKING 不认 __declspec。实测报过：
*       ctc E272: undeclared identifier "NULL"
*       amk E452: target '...vision_host.src' returned exit code 1
*   位置拦不住，只有守卫能拦住。
*
* 维护规则
* --------
*   vision.h 增加/修改开放函数后，本文件与 clib.py **必须同步**。
*   两者签名不一致时，clib.py 启动会抛异常（它有逐项核对），不会静默算错。
********************************************************************************************************************/

#if defined(_WIN32) || defined(__CYGWIN__)

#include <stddef.h>

#include "../vision/vision.h"

#define VL_EXPORT __declspec(dllexport)

//====================================================尺寸查询====================================================

VL_EXPORT int32_t vl_width (void)
{
    return VISION_W;
}

VL_EXPORT int32_t vl_height (void)
{
    return VISION_H;
}

VL_EXPORT int32_t vl_pixels (void)
{
    return VISION_PIXELS;
}

VL_EXPORT int32_t vl_points (void)
{
    return VISION_POINTS;
}

//====================================================常量查询====================================================
// Python 侧不硬编码这些值，而是问 DLL —— 避免两边改了一边忘了另一边。
VL_EXPORT int32_t vl_err_ok (void)
{
    return VISION_OK;
}

VL_EXPORT int32_t vl_err_param (void)
{
    return VISION_ERR_PARAM;
}

VL_EXPORT int32_t vl_thr_safe_dark (void)
{
    return VISION_THR_SAFE_DARK;
}

//====================================================① 大津法====================================================

VL_EXPORT int32_t vl_otsu_threshold (const uint8_t *gray, uint8_t w, uint8_t h)
{
    // 直接转发，不做任何加工。
    // 参数校验在 vision_otsu_threshold 内部完成，这里**不重复也不拦截** ——
    // 若在这里拦截，"验证台通过但固件 HardFault" 的情况就复现不出来了。
    return (int32_t)vision_otsu_threshold(gray, w, h);
}

//====================================================①b 大津法（无参）====================================================
// 直接读 vision_gray 与编译期尺寸，不接受任何参数。
// 这一层同样不拦截：vision 模块内部怎么算，这里就怎么转发。
VL_EXPORT int32_t vl_otsu_threshold_default (void)
{
    return (int32_t)vision_otsu_threshold_default();
}

//====================================================② 二值化====================================================

VL_EXPORT int32_t vl_binarize (const uint8_t *gray, uint8_t w, uint8_t h,
                               uint8_t thr, uint8_t *bin_out)
{
    return vision_binarize(gray, w, h, thr, bin_out);
}

//====================================================③ 开运算====================================================

VL_EXPORT int32_t vl_open_3x3 (uint8_t *bin, uint8_t w, uint8_t h)
{
    return vision_open_3x3(bin, w, h);
}

//====================================================③a 闭运算====================================================

VL_EXPORT int32_t vl_close_3x3 (uint8_t *bin, uint8_t w, uint8_t h)
{
    return vision_close_3x3(bin, w, h);
}

//====================================================③b 边缘跳变点====================================================
// 返回值用 int16_t 出参，避免 Python 侧处理结构体布局。
VL_EXPORT int32_t vl_find_jump (const uint8_t *bin, uint8_t w, uint8_t h,
                               uint8_t y, int32_t is_left, int32_t *xy_out)
{
    vision_point_struct p;

    if(NULL == xy_out)                                          return -1;

    p = vision_find_jump(bin, w, h, y, is_left);
    xy_out[0] = (int32_t)p.x;
    xy_out[1] = (int32_t)p.y;
    return 0;
}

//====================================================④ 八邻域边缘查找====================================================

VL_EXPORT int32_t vl_find_edge (int32_t sx, int32_t sy, int32_t capacity,
                                int32_t is_left, uint8_t w, uint8_t h)
{
    vision_point_struct st;

    // 起始点用两个 int32 传，避免 Python 侧处理结构体布局。
    // 超范围时如实传下去，让 vision_find_edge 自己去校验，
    // 这样"验证台通过但固件出错"的情况才复现得出来。
    if(sx < -32768)                                             sx = -32768;
    if(sx >  32767)                                             sx =  32767;
    if(sy < -32768)                                             sy = -32768;
    if(sy >  32767)                                             sy =  32767;

    st.x = (int16_t)sx;
    st.y = (int16_t)sy;

    if(NULL == NULL)                                            { /* 占位，保持括号对齐习惯 */ }

    if(is_left)
    {
        return vision_find_edge(st, vision_edge_left,  capacity, 1, w, h);
    }
    return vision_find_edge(st, vision_edge_right, capacity, 0, w, h);
}

//====================================================④b 中线计算====================================================

VL_EXPORT int32_t vl_find_center (uint8_t w, uint8_t h, uint8_t row_count)
{
    return vision_find_center(w, h, row_count);
}

//====================================================起始点访问====================================================

VL_EXPORT int32_t vl_get_start (int32_t is_left, int32_t *xy)
{
    if(NULL == xy)                                              return -1;

    if(is_left)
    {
        xy[0] = (int32_t)vision_edge_left_start.x;
        xy[1] = (int32_t)vision_edge_left_start.y;
    }
    else
    {
        xy[0] = (int32_t)vision_edge_right_start.x;
        xy[1] = (int32_t)vision_edge_right_start.y;
    }
    return 0;
}

VL_EXPORT int32_t vl_set_start (int32_t is_left, int32_t x, int32_t y)
{
    if(x < -32768)                                              x = -32768;
    if(x >  32767)                                              x =  32767;
    if(y < -32768)                                              y = -32768;
    if(y >  32767)                                              y =  32767;

    if(is_left)
    {
        vision_edge_left_start.x  = (int16_t)x;
        vision_edge_left_start.y  = (int16_t)y;
    }
    else
    {
        vision_edge_right_start.x = (int16_t)x;
        vision_edge_right_start.y = (int16_t)y;
    }
    return 0;
}

//====================================================二值图访问====================================================

VL_EXPORT void vl_get_bin (uint8_t *dst, int32_t n)
{
    int32_t i;

    if(NULL == dst)                                             return;
    if(n > VISION_PIXELS)                                       n = VISION_PIXELS;
    if(n < 0)                                                   return;

    for(i = 0; i < n; i++)                                      dst[i] = vision_bin[i];
}

VL_EXPORT void vl_set_bin (const uint8_t *src, int32_t n)
{
    int32_t i;

    if(NULL == src)                                             return;
    if(n > VISION_PIXELS)                                       n = VISION_PIXELS;
    if(n < 0)                                                   return;

    for(i = 0; i < n; i++)                                      vision_bin[i] = src[i];
}

//====================================================③ 初始化====================================================

VL_EXPORT void vl_init (void)
{
    vision_init();
}

//====================================================全局数组访问====================================================
// vision 模块的灰度图是全局数组。Python 侧不便直接取全局符号地址，
// 所以提供两个拷贝入口：读出 / 写入。

VL_EXPORT void vl_get_gray (uint8_t *dst, int32_t n)
{
    int32_t i;

    if(NULL == dst)                                             return;
    if(n > VISION_PIXELS)                                       n = VISION_PIXELS;
    if(n < 0)                                                   return;

    for(i = 0; i < n; i++)                                      dst[i] = vision_gray[i];
}

VL_EXPORT void vl_set_gray (const uint8_t *src, int32_t n)
{
    int32_t i;

    if(NULL == src)                                             return;
    if(n > VISION_PIXELS)                                       n = VISION_PIXELS;
    if(n < 0)                                                   return;

    for(i = 0; i < n; i++)                                      vision_gray[i] = src[i];
}

//====================================================点数组访问====================================================
// which: 0 = 左边界，1 = 右边界，2 = 中线
//
// 点结构体 { int16_t x; int16_t y; } 在 Python 侧按 int16 两元组处理，
// 所以这里摊平成 xy[2*n] = {x0,y0,x1,y1,...}，避免跨语言的结构体布局问题。
//
// 返回实际拷贝的点数。which 越界返回 -1。

VL_EXPORT int32_t vl_get_points (int32_t which, int16_t *xy, int32_t n)
{
    const vision_point_struct *src;
    int32_t i;

    if(NULL == xy)                                              return -1;
    if(n > VISION_POINTS)                                       n = VISION_POINTS;
    if(n < 0)                                                   return -1;

    switch(which)
    {
        case 0:  src = vision_edge_left;    break;
        case 1:  src = vision_edge_right;   break;
        case 2:  src = vision_center;       break;
        default: return -1;
    }

    for(i = 0; i < n; i++)
    {
        xy[i * 2]     = src[i].x;
        xy[i * 2 + 1] = src[i].y;
    }
    return n;
}

VL_EXPORT int32_t vl_set_points (int32_t which, const int16_t *xy, int32_t n)
{
    vision_point_struct *dst;
    int32_t i;

    if(NULL == xy)                                              return -1;
    if(n > VISION_POINTS)                                       n = VISION_POINTS;
    if(n < 0)                                                   return -1;

    switch(which)
    {
        case 0:  dst = vision_edge_left;    break;
        case 1:  dst = vision_edge_right;   break;
        case 2:  dst = vision_center;       break;
        default: return -1;
    }

    for(i = 0; i < n; i++)
    {
        dst[i].x = xy[i * 2];
        dst[i].y = xy[i * 2 + 1];
    }
    return n;
}

//====================================================数值变量访问====================================================
// which: 0 = 左边界点数，1 = 右边界点数，2 = 中线点数
//
// 注：count 是 int16_t，用 int32_t 出参以免 Python 侧处理有符号扩展。

VL_EXPORT int32_t vl_get_count (int32_t which)
{
    switch(which)
    {
        case 0:  return (int32_t)vision_edge_left_count;
        case 1:  return (int32_t)vision_edge_right_count;
        case 2:  return (int32_t)vision_center_count;
        default: return -1;
    }
}

VL_EXPORT int32_t vl_set_count (int32_t which, int32_t v)
{
    if(v < -32768)                                              v = -32768;
    if(v >  32767)                                              v =  32767;

    switch(which)
    {
        case 0:  vision_edge_left_count  = (int16_t)v;  return 0;
        case 1:  vision_edge_right_count = (int16_t)v;  return 0;
        case 2:  vision_center_count     = (int16_t)v;  return 0;
        default: return -1;
    }
}

#else
// 非 Windows 目标：本文件不参与构建。留一个声明，避免空编译单元告警。
typedef int vision_host_desktop_only_t;
#endif
