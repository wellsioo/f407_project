#ifndef GX_AXES_H
#define GX_AXES_H
#include <stdint.h>

/* Top of the plan view = front. Logical slots are NOT connector numbers. */
typedef enum { FL, FR, RL, RR, ROTATE, LIFT, REACH, AXIS_COUNT } Axis;
#define WHEEL_COUNT 4U
#define WHEEL_MASK  0x0FU

typedef enum { AX_SKIP, AX_SPEED, AX_ABSOLUTE, AX_RELATIVE, AX_STOP } AxisMode;
typedef struct {
    AxisMode mode;
    int32_t target;        /* signed rpm or signed position pulses */
    uint8_t accel;         /* Emm acceleration level */
    uint16_t limit;        /* position speed in rpm */
} AxisTarget;

#endif
