#ifndef GX_DISPATCH_H
#define GX_DISPATCH_H
#include "mission.h"

/* Decoded task text only. A future Pi transport can submit the same value. */
bool Dispatch_SubmitCode(const MissionInput *input);
bool Dispatch_TakeReview(Mission *review);
#endif
