#ifndef GX_RACE_STATUS_H
#define GX_RACE_STATUS_H
#include "race.h"
#define RACE_LINE_SIZE 280U
void RaceStatus_Format(char out[RACE_LINE_SIZE], const Race *race, const char *mode);
void RaceStatus_Sight(char out[RACE_LINE_SIZE], const Sight *s, unsigned needed);
#endif
