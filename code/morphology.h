#ifndef MORPHOLOGY_H
#define MORPHOLOGY_H

#include "zf_common_typedef.h"

/* 3x3 opening (erode then dilate) on a 0x00/0xFF binary image.
 * Border pixels are clamped to the nearest valid pixel, so a line touching
 * the image edge is not eaten away by the erosion pass.
 * dst may be the same buffer as src: the eroded frame is kept internally
 * before the dilation pass starts. */
void morphology_open_binary(const uint8 *src, uint8 *dst, uint16 width, uint16 height);

#endif
