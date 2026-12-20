#ifndef GONGXUN_TASK_CODE_H
#define GONGXUN_TASK_CODE_H

#include <stdbool.h>
#include <stdint.h>

/* [batch][move index]. Values are numeric color and station IDs starting at 1. */
typedef struct {
    uint8_t color[2][3];
    uint8_t processing[2][3];
    uint8_t storage[2][3];
} TaskCode;

/* Input must be a NUL-terminated string without CR/LF. Failure preserves *out. */
bool TaskCode_Parse(const char *line, TaskCode *out);

#endif
