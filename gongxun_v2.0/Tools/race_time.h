#ifndef GX_RACE_TIME_H
#define GX_RACE_TIME_H
#include "race.h"

/* 电脑专用的时间估算。各项单位为 ms，绝不把预测当作动作完成的依据。 */
typedef struct {
    int32_t axis[ARM_AXES];
    uint32_t chassis, arm, servo, sensing, waiting;
    unsigned wait_per_piece;
} TimeBudget;

void Time_Start(TimeBudget *time, const RaceConfig *c, unsigned wait_per_piece);
void Time_Add(TimeBudget *time, const Race *race, const Action *action);
uint32_t Time_Total(const TimeBudget *time);
#endif
