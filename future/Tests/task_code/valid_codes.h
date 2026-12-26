#ifndef GX_TEST_VALID_CODES_H
#define GX_TEST_VALID_CODES_H

#include "task_code.h"
#include <assert.h>
#include <string.h>

/* 两批共用三种颜色。遍历第一批有序三色、两个加工排列和第二批抓取排列。
 * 独立按第一批对应颜色推导同色上层，随后交给物料账或整场对照测试。 */
static void check_all_permutations(void (*check)(const char *))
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
                            check(line);
                            cases++;
                        }
                    }
                }
            }
        }
    }
    assert(cases == 25920U);
}

#endif
