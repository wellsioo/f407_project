/* 电脑演练入口。只链接可移植比赛逻辑，不链接硬件驱动。 */
#include "rehearsal.h"
#include "race_status.h"
#include "race_time.h"
#include "board.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void Board_FaultSave(const uint32_t words[4]) { (void)words; }
bool Board_FaultLoad(uint32_t words[4]) { (void)words; return false; }
void Board_FaultClear(void) {}

int main(int argc, char **argv)
{
    RaceConfig cfg;
    Race race;
    TimeBudget budget;
    unsigned wait_ms = 3000;
    RaceReply reply;
    Rehearsal sim;
    unsigned i, scene, previous = 999U;
    uint32_t now = 0;
    char line[RACE_LINE_SIZE];
    RaceConfig_Default(&cfg);
    if (argc < 3) return 2;
    scene = (unsigned)atoi(argv[2]);
    if (!Rehearsal_Init(&sim, argv[1], scene)) return 2;
    /* WPF 通过 stdin 传递本次编辑的完整参数，避免命令行转义和临时文件。 */
    if ((argc == 4 || argc == 5) && !strcmp(argv[3], "--config")) {
        unsigned long hash;
        for (i = 0; i < race_field_count; ++i) {
            long value;
            if (scanf("%ld", &value) != 1 ||
                !RaceConfig_Set(&cfg, &race_fields[i], (int32_t)value)) return 2;
        }
        if (scanf("%lu", &hash) != 1 || hash != RaceConfig_Hash(&cfg)) return 2;
    }
    if (argc == 5) {
        char *end;
        unsigned long value = strtoul(argv[4], &end, 10);
        if (!*argv[4] || *end || value > 22000UL) return 2;
        wait_ms = (unsigned)value;
    }
    Time_Start(&budget, &cfg, wait_ms);
    Race_Begin(&race, &cfg, 0, 0, NULL);
    while (race.state == RACE_RUNNING) {
        const RaceOrder *o = Race_Next(&race, now);
        unsigned completed = race.match.actual.picked + race.match.actual.placed;
        if (o) {
            if (previous != completed || o->action.type == DRIVE_LINE ||
                o->action.type == SCAN_MAP || o->action.type == UPDATE_DISPLAY) {
                RaceStatus_Format(line, &race, "dry");
                /* ms 是演练时钟，budget_ms 是走到此动作前的累计估算。 */
                printf("%s budget_ms=%u\n", line, (unsigned)Time_Total(&budget));
                previous = completed;
            }
            Time_Add(&budget, &race, &o->action);
            Rehearsal_Respond(&sim, o, &reply);
            Race_Reply(&race, &reply, now);
        }
        now += 25; /* 虚拟时基，仅检查流程，不能据此估算实车成绩 */
    }
    RaceStatus_Format(line, &race, "dry");
    if (race.state == RACE_DONE) {
        printf("%s estimate=%u chassis=%u arm=%u servo=%u sensing=%u waiting=%u limit=%ld\n",
               line, (unsigned)Time_Total(&budget), (unsigned)budget.chassis,
               (unsigned)budget.arm, (unsigned)budget.servo, (unsigned)budget.sensing,
               (unsigned)budget.waiting, (long)cfg.round_ms);
    } else printf("%s budget_ms=%u\n", line, (unsigned)Time_Total(&budget));
    return 0;
}
