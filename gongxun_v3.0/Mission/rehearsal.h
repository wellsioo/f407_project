#ifndef GX_REHEARSAL_H
#define GX_REHEARSAL_H
#include "race.h"

/* 只生成回包。无串口、GPIO、计时器依赖，不能连接真实执行器。 */
typedef enum { EMPTY_MAP, CENTER_POST, BLOCKED_FIELD, FROZEN_CAMERA } Scenario;
typedef struct { char code[16]; Scenario scene; uint32_t frame; } Rehearsal;
bool Rehearsal_Init(Rehearsal *sim, const char *code, unsigned scene);
void Rehearsal_Respond(Rehearsal *sim, const RaceOrder *order, RaceReply *reply);
#endif
