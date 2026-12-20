#include "task_code.h"

#include <stddef.h>

/* Each triplet must contain three distinct IDs in the allowed range. */
static bool parse_triplet(const char *s, char max_digit, uint8_t digits[3])
{
    unsigned i;
    for (i = 0U; i < 3U; ++i) {
        if (s[i] < '1' || s[i] > max_digit) {
            return false;
        }
        digits[i] = (uint8_t)(s[i] - '0');
    }
    return digits[0] != digits[1] && digits[1] != digits[2] && digits[0] != digits[2];
}

bool TaskCode_Parse(const char *line, TaskCode *out)
{
    TaskCode parsed;
    uint8_t first_slot[7] = {0};
    unsigned i;
    if (line == NULL || out == NULL) {
        return false;
    }
    /* Check in wire order so a short string stops at its first NUL. */
    if (!parse_triplet(line, '6', parsed.color[0]) || line[3] != '+' ||
        !parse_triplet(line + 4, '3', parsed.processing[0]) || line[7] != '+' ||
        !parse_triplet(line + 8, '6', parsed.color[1]) || line[11] != '+' ||
        !parse_triplet(line + 12, '3', parsed.processing[1]) || line[15] != '\0') {
        return false;
    }
    for (i = 0U; i < 3U; ++i) {
        parsed.storage[0][i] = parsed.processing[0][i];
        first_slot[parsed.color[0][i]] = parsed.storage[0][i];
    }
    /* A second-layer piece must sit on the first piece of the same color. */
    for (i = 0U; i < 3U; ++i) {
        parsed.storage[1][i] = first_slot[parsed.color[1][i]];
        if (parsed.storage[1][i] == 0U) {
            return false;
        }
    }
    *out = parsed;
    return true;
}
