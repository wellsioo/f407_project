#ifndef GX_FAULT_LOG_H
#define GX_FAULT_LOG_H

#include "race.h"
#include <stdbool.h>
#include <stdint.h>

#define FAULT_LINE_SIZE 200U

typedef struct {
    uint16_t seq;
    uint8_t code_id;
    uint8_t stage;
    uint8_t action;
    uint8_t batch;
    uint8_t item;
    uint8_t pick;
    uint8_t put;
    uint8_t tolerated;
    uint32_t elapsed_ms;
    int16_t x_mm;
    int16_t y_mm;
} FaultRecord;

uint8_t Fault_Id(const char *error);
const char *Fault_Name(uint8_t id);
void Fault_Code(const char *error, char out[5]);
void FaultLog_Init(void);
void FaultLog_Record(const Race *race, const char *error_override, MatchStage stage_override);
const FaultRecord *FaultLog_Last(void);
void FaultLog_Clear(void);
void FaultLog_Format(char *out, unsigned size);

#endif
