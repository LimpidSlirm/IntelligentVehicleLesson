#include "morphology.h"

#pragma section all "cpu0_dsram"

#define MORPHOLOGY_MAX_WIDTH   (188U)
#define MORPHOLOGY_MAX_HEIGHT  (120U)

/* Holds the eroded frame so the dilation pass reads an unmodified picture. */
static uint8 morphology_temp[MORPHOLOGY_MAX_HEIGHT][MORPHOLOGY_MAX_WIDTH];

static uint16 morphology_clamp(int16 value, uint16 limit)
{
    if(value < 0)
    {
        return 0U;
    }
    if(value >= (int16)limit)
    {
        return (uint16)(limit - 1U);
    }
    return (uint16)value;
}

void morphology_open_binary(const uint8 *src, uint8 *dst, uint16 width, uint16 height)
{
    uint16 row;
    uint16 col;
    uint16 near_row;
    uint16 near_col;
    int16 dy;
    int16 dx;
    uint8 best;

    if((src == 0) || (dst == 0) || (width == 0U) || (height == 0U)
       || (width > MORPHOLOGY_MAX_WIDTH) || (height > MORPHOLOGY_MAX_HEIGHT))
    {
        return;
    }

    /* Erosion: keep white only when the whole 3x3 neighbourhood is white. */
    for(row = 0U; row < height; row++)
    {
        for(col = 0U; col < width; col++)
        {
            best = 0xFFU;
            for(dy = -1; dy <= 1; dy++)
            {
                near_row = morphology_clamp((int16)row + dy, height);
                for(dx = -1; dx <= 1; dx++)
                {
                    near_col = morphology_clamp((int16)col + dx, width);
                    if(src[(near_row * width) + near_col] < best)
                    {
                        best = src[(near_row * width) + near_col];
                    }
                }
            }
            morphology_temp[row][col] = best;
        }
    }

    /* Dilation: any white neighbour makes the pixel white again. */
    for(row = 0U; row < height; row++)
    {
        for(col = 0U; col < width; col++)
        {
            best = 0x00U;
            for(dy = -1; dy <= 1; dy++)
            {
                near_row = morphology_clamp((int16)row + dy, height);
                for(dx = -1; dx <= 1; dx++)
                {
                    near_col = morphology_clamp((int16)col + dx, width);
                    if(morphology_temp[near_row][near_col] > best)
                    {
                        best = morphology_temp[near_row][near_col];
                    }
                }
            }
            dst[(row * width) + col] = best;
        }
    }
}

#pragma section all restore
