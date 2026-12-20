/**
 * @file gx_task.c
 * @brief 单板任务校验。每轮 18 步，其中第 1、6、14 步是上位机到站确认。
 * @note 盘位状态来自指令完成记录，无法替代物料传感器反馈。
 */
#include "gx_task.h"

GxTask gx_task;

enum { PICK = 1, PLACE, RETRIEVE, STORE, STACK, RETRACT };

int gx_task_can_drive(const GxTask *task) {
    switch (task->completed) {
    case 0: case 5: case 13: case 18: case 23: case 31: case 36:
        return 1;
    default:
        return 0;
    }
}

int gx_task_preview(const GxTask *current, uint16_t step, uint16_t location,
                    uint16_t operation, GxTask *next) {
    const unsigned expected = current->completed + 1u +
        (current->completed < 36 && gx_task_can_drive(current));
    if (step != expected || step > 36) return 0;

    const unsigned lap = step <= 18 ? 1 : 2;
    const unsigned index = step - 18 * (lap - 1);
    const unsigned slot = location & 255u, ring = location >> 8;
    const unsigned op = operation & 255u;
    if ((operation >> 8) != lap || slot > 3 || ring > 3) return 0;

    GxTask t = *current;
    if (index == 5 || index == 13 || index == 18) {
        if (op != RETRACT || location || t.process) return 0;
        if (t.slots != (index == 18 ? 0 : 7)) return 0;
        if (index == 18 && (lap == 1 ? t.base : t.stack) != 7) return 0;
    } else {
        if (!slot) return 0;
        const unsigned bit = 1u << (slot - 1);
        const unsigned target = ring ? 1u << (ring - 1) : 0;
        if (index >= 2 && index <= 4) {
            if (op != PICK || slot != index - 1 || ring || (t.slots & bit)) return 0;
            t.slots |= bit;
        } else if (index >= 7 && index <= 9) {
            if (op != PLACE || slot != index - 6 || !ring ||
                !(t.slots & bit) || (t.process & target)) return 0;
            t.slots &= ~bit;
            t.process |= target;
            t.ring_for[slot - 1] = ring;
        } else if (index >= 10 && index <= 12) {
            if (op != RETRIEVE || slot != index - 9 || !ring ||
                t.ring_for[slot - 1] != ring || !(t.process & target) ||
                (t.slots & bit)) return 0;
            t.process &= ~target;
            t.slots |= bit;
        } else if (index >= 15 && index <= 17) {
            if (slot != index - 14 || !ring || !(t.slots & bit)) return 0;
            if (lap == 1) {
                if (op != STORE || (t.base & target) || t.ring_for[slot - 1] != ring) return 0;
                t.base |= target;
            } else {
                if (op != STACK || !(t.base & target) || (t.stack & target)) return 0;
                t.stack |= target;
            }
            t.slots &= ~bit;
        } else return 0;
    }
    t.completed = (uint8_t)step;
    *next = t;
    return 1;
}
