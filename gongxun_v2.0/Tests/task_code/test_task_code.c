#include "valid_codes.h"
#include "match.h"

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

/* 每种任务码都实际走一遍物料账，防止只验证了解码器。 */
static void check_inventory(const char *line)
{
    Match m;
    Transfer t;
    unsigned count = 0;
    Match_Start(&m);
    while (Match_Stage(&m) != FINISH) {
        MatchStage stage = Match_Stage(&m);
        bool travel = stage == GO_QR || stage == READ_QR || stage == GO_RAW ||
                      stage == GO_PROCESS || stage == GO_STORE || stage == RETURN_HOME;
        assert(Match_CanDrive(&m) == travel);
        if (travel) {
            Match wrong = m;
            wrong.actual.tray[1] = 7; /* 车上多料、少料或拿错颜色都不能开车 */
            assert(!Match_CanDrive(&wrong));
            wrong = m;
            wrong.actual.process[0] = 1;
            assert(!Match_CanDrive(&wrong));
            if (stage == RETURN_HOME) {
                wrong = m;
                wrong.actual.top[2] = 0;
                assert(!Match_CanDrive(&wrong));
            }
        }
        if (stage == READ_QR) {
            assert(Match_AcceptCode(&m, line));
            assert(!Match_AcceptCode(&m, line));
        } else if (Match_Transfer(&m, &t)) {
            assert(Match_Commit(&m, &t));
            assert(!Match_Commit(&m, &t));
            ++count;
        } else Match_Advance(&m);
    }
    assert(count == 24 && m.actual.picked == 12 && m.actual.placed == 12);
    assert(!memcmp(m.actual.base, m.actual.top, 3));
    assert(!memcmp(m.actual.tray, "\0\0\0", 3));
    assert(!memcmp(m.actual.process, "\0\0\0", 3));
}

int main(void)
{
    check_rejections();
    check_all_permutations(check_inventory);
    puts("Task code tests passed (25920 valid codes plus malformed inputs)");
    return 0;
}
