#include "vision_gate.h"
#include <stdlib.h>

const char *VisionGate_Name(FrameCheck result)
{
    static const char *const names[] = {
        "ok", "old", "stale", "confidence", "color", "slot", "unstable", "offset"
    };
    return (unsigned)result <= FRAME_OFFSET ? names[result] : "-";
}

static int32_t round_pulses(int32_t scaled)
{
    return (scaled + (scaled >= 0 ? 50 : -50)) / 100;
}

/* 两轴在安全高度依次微调。每次修正后必须重新看，
 * 累计行程按绝对值计，防止正负震荡绕过幅度限制。 */
static ImageDecision correct(Alignment *a, const RaceConfig *c, const Action *target,
                             const Observation *img)
{
    ToolPose p = c->pose[Recipe_Pose(target->where)];
    int32_t dr = round_pulses(c->rotate_x100 * img->dx + c->rotate_y100 * img->dy);
    int32_t de = round_pulses(c->reach_x100 * img->dx + c->reach_y100 * img->dy);
    if ((!dr && !de) || ++a->retries > c->adjust_tries) return IMAGE_UNSAFE;
    a->cost_rotate += (int32_t)labs(dr);
    a->cost_reach += (int32_t)labs(de);
    if (a->cost_rotate > c->adjust_limit || a->cost_reach > c->adjust_limit)
        return IMAGE_UNSAFE;
    int32_t nr = a->rotate + dr;
    int32_t ne = a->reach + de;
    if (!RaceConfig_InRange(c, ARM_ROTATE, p.rotate + nr) ||
        !RaceConfig_InRange(c, ARM_REACH, p.reach + ne) ||
        (p.reach + ne - c->folded_reach) * c->reach_sign < 0)
        return IMAGE_UNSAFE;
    a->rotate = nr;
    a->reach = ne;
    return IMAGE_CORRECT;
}

/* 每次只返回第一项不满足的条件，方便先排查识别问题，再调纠偏矩阵。 */
FrameCheck VisionGate_Check(const Alignment *a, const RaceConfig *c,
                             const Action *target, const Observation *img)
{
    if (a->seen && (img->frame == a->last_frame ||
        img->frame - a->last_frame >= 0x80000000U)) return FRAME_OLD;
    if (img->age_ms > (uint32_t)c->age_ms) return FRAME_STALE;
    if (img->confidence < c->confidence) return FRAME_CONFIDENCE;
    if (img->color != target->color) return FRAME_COLOR;
    if (img->slot != target->where.slot) return FRAME_SLOT;
    if (!img->stable) return FRAME_UNSTABLE;
    if (abs(img->dx) > c->pixel_tol || abs(img->dy) > c->pixel_tol) return FRAME_OFFSET;
    return FRAME_OK;
}

ImageDecision VisionGate_Update(Alignment *a, const RaceConfig *c,
                                const Action *target, const Observation *img,
                                FrameCheck result, bool observe_only)
{
    /* 同一帧即使被发了很多次，也只采信一次。允许帧号正常回绕。 */
    if (result == FRAME_OLD) return IMAGE_WAIT;
    a->last_frame = img->frame;
    a->seen = true;
    if (result != FRAME_OK) {
        a->consecutive = 0;
        if (observe_only || target->type != AIM || result != FRAME_OFFSET) return IMAGE_WAIT;
        return correct(a, c, target, img);
    }
    if (a->consecutive < c->stable_frames) ++a->consecutive;
    if (observe_only || a->consecutive < c->stable_frames) return IMAGE_WAIT;
    a->consecutive = 0;
    return IMAGE_READY;
}
