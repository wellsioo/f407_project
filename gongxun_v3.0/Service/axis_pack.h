#ifndef GX_AXIS_PACK_H
#define GX_AXIS_PACK_H
#include "axes.h"
#include "zdt_xs.h"

extern const uint8_t axis_id[AXIS_COUNT];

struct RaceConfig;
bool Axes_Road(void);
bool Axes_Monitor(void);
bool Axes_Overload(uint8_t id, uint32_t ma);
void Axes_Configure(const struct RaceConfig *config);
bool Axes_X(uint8_t id);
uint16_t Axes_Ramp(uint8_t id);
uint16_t Axes_FinishRpm(uint8_t id);
bool Axes_Match(uint8_t id, uint32_t options);
void Axes_WheelType(uint8_t id, uint32_t options);
bool Axes_Position(ZdtFrame *out, uint8_t id, bool negative, uint16_t rpm, uint8_t accel,
                   uint32_t pulses, ZdtPositionMode mode);

/* Validate the full target set before one UART submission. */
bool Axes_Pack(const uint8_t ids[AXIS_COUNT], const AxisTarget targets[AXIS_COUNT],
               ZdtBatch *out);
#endif
