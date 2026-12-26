#ifndef GX_AXIS_PACK_H
#define GX_AXIS_PACK_H
#include "axes.h"
#include "zdt_xs.h"

extern const uint8_t axis_id[AXIS_COUNT];

/* Validate the full target set before sending a single batch. */
bool Axes_Pack(const uint8_t ids[AXIS_COUNT], const AxisTarget targets[AXIS_COUNT],
               ZdtBatch *out);
#endif
