#include "task_code.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void check_rejections(void)
{
    static const char *const invalid[] = {
        NULL, "", "1", "156+123+516+23", "156+123+516+231\r", "156+123+516+231\n",
        "156+123+516+231 ", "156-123+516+231", "156+123/516+231", "156+123+516=231",
        "156+123+516+2A1", "056+123+516+231", "176+123+516+231", "115+123+516+231",
        "156+121+516+231", "156+124+516+231", "156+123+511+231", "156+123+514+231",
        "156+123+516+221", "156+123+516+230"
    };
    TaskCode expected;
    TaskCode task;
    unsigned i;
    assert(TaskCode_Parse("156+123+516+231", &expected));
    assert(expected.storage[1][0] == 2U && expected.storage[1][1] == 1U &&
           expected.storage[1][2] == 3U);
    assert(!TaskCode_Parse("156+123+516+231", NULL));
    task = expected;
    for (i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        assert(!TaskCode_Parse(invalid[i], &task));
        assert(memcmp(&task, &expected, sizeof(task)) == 0);
    }
}

static void check_all_permutations(void)
{
    static const char *const order[] = {"123","132","213","231","312","321"};
    unsigned a, b, c, slot0, slot1, sequence, index;
    unsigned cases = 0;
    char line[] = "123+123+123+123";
    TaskCode task;
    for (a = 1U; a <= 6U; ++a) {
        for (b = 1U; b <= 6U; ++b) {
            for (c = 1U; c <= 6U; ++c) {
                if (a == b || a == c || b == c) {
                    continue;
                }
                line[0] = (char)('0' + a);
                line[1] = (char)('0' + b);
                line[2] = (char)('0' + c);
                for (slot0 = 0U; slot0 < 6U; ++slot0) {
                    memcpy(line + 4, order[slot0], 3U);
                    for (sequence = 0U; sequence < 6U; ++sequence) {
                        for (index = 0U; index < 3U; ++index) {
                            line[8U + index] = line[order[sequence][index] - '1'];
                        }
                        for (slot1 = 0U; slot1 < 6U; ++slot1) {
                            memcpy(line + 12, order[slot1], 3U);
                            assert(TaskCode_Parse(line, &task));
                            for (index = 0U; index < 3U; ++index) {
                                unsigned lower = (unsigned)(order[sequence][index] - '1');
                                assert(task.color[1][index] == line[8U + index] - '0');
                                assert(task.processing[1][index] == line[12U + index] - '0');
                                assert(task.storage[0][index] == line[4U + index] - '0');
                                assert(task.storage[1][index] == line[4U + lower] - '0');
                            }
                            cases++;
                        }
                    }
                }
            }
        }
    }
    assert(cases == 25920U);
}

int main(void)
{
    check_rejections();
    check_all_permutations();
    puts("Task code tests passed (25920 valid codes plus malformed inputs)");
    return 0;
}
