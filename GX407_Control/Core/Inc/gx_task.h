/**
 * @file gx_task.h
 * @brief 2027 工创赛三盘搬运。与 ROS 2 共用 1 至 37 的任务步号。
 */
#pragma once
#include <stdint.h>

/** @brief 每一位代表一个盘位或环位。仅在整个动作成功后提交。 */
typedef struct {
    uint8_t completed;     /**< 最近完成的机械动作步号。 */
    uint8_t slots;         /**< 三个转盘槽位的逻辑占用。 */
    uint8_t process;       /**< 加工区环位占用。 */
    uint8_t base;          /**< 暂存区第一层。 */
    uint8_t stack;         /**< 暂存区第二层。 */
    uint8_t ring_for[3];   /**< 本轮各槽对应的加工环。 */
} GxTask;

extern GxTask gx_task;

/** @brief 预演 FP4 指令，拒绝跳步、重复占位和错环取料。 */
int gx_task_preview(const GxTask *current, uint16_t step, uint16_t location,
                    uint16_t operation, GxTask *next);

/** @brief 仅允许在初始姿态或收臂动作完成后移动底盘。 */
int gx_task_can_drive(const GxTask *task);
