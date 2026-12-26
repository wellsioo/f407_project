#include "console.h"
#include <stdio.h>
#include <stdarg.h>

void Console_Print(const char *format, ...)
{
    char text[384];
    va_list args;
    int n;
    va_start(args, format);
    n = vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    if (n > 0 && n < (int)sizeof(text)) {
        (void)Serial_Write(PORT_DEBUG, (const uint8_t *)text, (uint16_t)n);
    }
}

bool Console_Number(const char *token, uint32_t max, uint32_t *value)
{
    uint32_t n = 0;
    if (!token || !*token) return false;
    while (*token) {
        unsigned digit = (unsigned)(*token++ - '0');
        if (digit > 9U || digit > max || n > (max - digit) / 10U) return false;
        n = 10U * n + digit;
    }
    *value = n;
    return true;
}

void Console_Poll(Port port, LineReader *r, LineHandler handler, uint32_t now)
{
    uint8_t ch;
    unsigned budget = 96U;
    if (Serial_RxFault(port)) {
        r->discard = true;
        r->last_ms = now;
    }
    if (r->discard && !r->length && now - r->last_ms >= 300U) r->discard = false;
    if (r->length && now - r->last_ms > 3000U) r->discard = true;
    while (budget-- && Serial_Read(port, &ch)) {
        r->last_ms = now;
        if (ch == '\r' || ch == '\n') {
            if (r->discard) {
                Console_Print("ERR port=%u invalid/long/expired line\r\n", (unsigned)port + 1U);
            } else if (r->length) {
                r->data[r->length] = '\0';
                handler(r->data, now);
            }
            r->discard = false;
            r->length = 0;
        } else if (ch < 32U || ch > 126U || r->length >= sizeof(r->data) - 1U) {
            r->discard = true;
        } else if (!r->discard) {
            r->data[r->length++] = (char)ch;
        }
    }
}
