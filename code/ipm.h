#ifndef IPM_H
#define IPM_H

#include "zf_common_typedef.h"

/* 逆透视（IPM）：像素坐标 <-> 地面坐标，用单应矩阵做。
 *
 * 做法来自课程第十二课《10逆透视》：把 H 阵当未知数、取参考点解出来，
 * 再用 Hd（像素 -> 地面）转换坐标。本文件里的两个矩阵是**离线解好写死的**，
 * 板子上只做乘加和除法，不跑求解。
 *
 * 标定来源（实测）：相机高 230 mm、画面中心十字落地点 300 mm、
 * 画面底边落地点 100 mm => 俯角 37.5°、fx = fy = 106 px、cx = 94、cy = 60。
 * 由此推出：可见地面约 0.099 m（底边）~ 1.639 m（顶边）。
 *
 * 坐标约定（与 camera_scan.c / sim_camera_scan.py 一致）：
 *     forward_m  车头正前方为正，单位 m
 *     left_m     车的左侧为正，单位 m
 *     u, v       像素列/行，u 向右增大，v 向下增大（0 = 图像顶行）
 *
 * 标定参数一变（换镜头、改安装高度/俯角），这两个矩阵必须重新求解，
 * 不能只改注释 —— 它们是求解结果，不是可调参数。
 */

/* 像素 -> 地面。返回 1 有效；0 表示该像素落在地平线以上（物理上没有落点）。 */
uint8 ipm_pixel_to_ground(int16 u, int16 v, float *forward_m, float *left_m);

/* 地面 -> 像素。返回 1 有效且落在画面内；0 表示落在画面外。 */
uint8 ipm_ground_to_pixel(float forward_m, float left_m, float *u, float *v);

#endif
