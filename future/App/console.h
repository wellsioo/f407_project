#ifndef GX_CONSOLE_H
#define GX_CONSOLE_H
#include <stdbool.h>
#include <stdint.h>
#include "serial.h"

typedef struct {
    char data[80];
    uint8_t length;
    bool discard;
    uint32_t last_ms;
} LineReader;
typedef void (*LineHandler)(char *line, uint32_t now);
void Console_Print(const char *format, ...);
void Console_Poll(Port port, LineReader *reader, LineHandler handler, uint32_t now);
bool Console_Number(const char *token, uint32_t max, uint32_t *value);
#endif
