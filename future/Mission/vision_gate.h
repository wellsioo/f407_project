#ifndef GX_VISION_GATE_H
#define GX_VISION_GATE_H
#include "race.h"

typedef enum { IMAGE_WAIT, IMAGE_CORRECT, IMAGE_READY, IMAGE_UNSAFE } ImageDecision;
typedef enum {
    FRAME_OK, FRAME_OLD, FRAME_STALE, FRAME_CONFIDENCE,
    FRAME_COLOR, FRAME_SLOT, FRAME_UNSTABLE, FRAME_OFFSET
} FrameCheck;

const char *VisionGate_Name(FrameCheck result);
FrameCheck VisionGate_Check(const Alignment *a, const RaceConfig *cfg,
                             const Action *target, const Observation *image);
ImageDecision VisionGate_Update(Alignment *a, const RaceConfig *cfg,
                                const Action *target, const Observation *image,
                                FrameCheck result, bool observe_only);
#endif
