#include "ipm.h"

/* 逆透视单应矩阵，离线由标定参数解出（见 ipm.h 的标定来源）。
 *
 * 求解输入（像素 -> 地面，四组对应点）：
 *     (  0, 119) -> F = 0.099528, L = +0.194186
 *     (187, 119) -> F = 0.099528, L = -0.192120
 *     (  0,  78) -> F = 0.213449, L = +0.274334
 *     (187,  78) -> F = 0.213449, L = -0.271415
 *
 * 矩阵结构上看得出物理含义：F 只与行 v 有关（行决定距离），
 * L 对列 u 线性、斜率随 v 变化（远行同样 1 列对应更大的横向距离）。
 */
static const float ipm_hd[3][3] =                     /* 像素 -> 地面 */
{
    {  0.000000000f, -0.008271454f,  1.638921520f },
    { -0.013587349f,  0.000000000f,  1.277210804f },
    {  0.000000000f,  0.046867690f,  1.000000000f },
};

static const float ipm_h[3][3] =                      /* 地面 -> 像素 */
{
    {  51.779030330f, -73.597874160f,   9.138232898f },
    { -11.753102160f,   0.000000000f,  19.262412060f },
    {   0.550840748f,   0.000000000f,   0.097215244f },
};

/* 齐次坐标乘一个 3x3 矩阵，再除以 w。w <= 0 表示落在相机后方。 */
static uint8 ipm_apply(const float matrix[3][3], float a, float b,
                       float *out_a, float *out_b)
{
    float w;

    w = (matrix[2][0] * a) + (matrix[2][1] * b) + matrix[2][2];
    if(w <= 0.0f)
    {
        return 0U;
    }

    *out_a = ((matrix[0][0] * a) + (matrix[0][1] * b) + matrix[0][2]) / w;
    *out_b = ((matrix[1][0] * a) + (matrix[1][1] * b) + matrix[1][2]) / w;
    return 1U;
}

uint8 ipm_pixel_to_ground(int16 u, int16 v, float *forward_m, float *left_m)
{
    float f;
    float l;

    if((forward_m == 0) || (left_m == 0))
    {
        return 0U;
    }
    if((u < 0) || (u >= 188) || (v < 0) || (v >= 120))
    {
        return 0U;
    }
    if(0U == ipm_apply(ipm_hd, (float)u, (float)v, &f, &l))
    {
        return 0U;
    }
    if(f <= 0.0f)
    {
        return 0U;                                    /* 落点在车后，没有物理意义 */
    }

    *forward_m = f;
    *left_m = l;
    return 1U;
}

uint8 ipm_ground_to_pixel(float forward_m, float left_m, float *u, float *v)
{
    float pu;
    float pv;

    if((u == 0) || (v == 0))
    {
        return 0U;
    }
    if(0U == ipm_apply(ipm_h, forward_m, left_m, &pu, &pv))
    {
        return 0U;
    }
    if((pu < 0.0f) || (pu > 187.0f) || (pv < 0.0f) || (pv > 119.0f))
    {
        return 0U;
    }

    *u = pu;
    *v = pv;
    return 1U;
}
