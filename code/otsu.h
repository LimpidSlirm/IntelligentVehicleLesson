#ifndef OTSU_H
#define OTSU_H

#include "zf_common_typedef.h"

/* Return the gray level that maximizes the between-class variance. */
uint8 otsu_calculate_threshold(const uint8 *image, uint16 width, uint16 height);

/* Map every pixel above the threshold to 255 and the rest to 0. */
void otsu_binarize_image(const uint8 *image, uint8 *output, uint32 pixel_count, uint8 threshold);

#endif
