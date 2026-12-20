#ifndef GX_FP_DRIVE_H
#define GX_FP_DRIVE_H

#include "race_config.h"

/* FP 坐标系：右、下为正，航向顺时针为正，单位 mm / 0.01°。 */
typedef struct {
    uint16_t x, y, yaw;
    bool busy, valid;
    const char *error;
} FpDriveState;

/* mission 单写。先确认静止和新鲜姿态，x/y/yaw 必须来自同一实测起点。 */
bool FpDrive_Begin(const RaceConfig *cfg, uint16_t x, uint16_t y, uint16_t yaw, uint32_t now);
/* 仅在接收有效且已授权的 FP3 时更新，有效期不会由 Poll 自行延长。 */
bool FpDrive_Target(uint16_t x, uint16_t y, uint16_t yaw, uint32_t now);
void FpDrive_Poll(uint32_t now);
void FpDrive_Stop(void);
FpDriveState FpDrive_Read(void);

#endif
