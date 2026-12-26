#ifndef GX_RACE_IO_H
#define GX_RACE_IO_H
#include "race.h"
#include "drive.h"

typedef enum { RACE_IO_FULL, RACE_IO_BLIND, RACE_IO_CHASSIS } RaceIoMode;

typedef struct {
    uint32_t ticket, started;
    HeadingSample initial;
    FieldPoint remainder;  /* 规划位置减轮式里程位置，沿下一段对应轴补回 */
    FieldPoint encoder_position, imu_position; /* 两种传感器独立累计 */
    FieldPoint control_position; /* 选定定位源累积的场地坐标，不在路点吸附到规划值 */
    const char *imu_issue;
    float imu_yaw_offset;
    int drive_heading;      /* 当前直线的场地航向，度 */
    int8_t drive_x, drive_y; /* 车体系定距方向。每段只有一个轴为 ±1 */
    bool checking_stop, wheels_checked;
    bool waiting_xy;
    PositionSource source;
    uint16_t test_rpm, turn_rpm;
    bool pose_control;
    RaceIoMode mode;
    int32_t arm_pos[ARM_AXES];
    uint8_t arm_known;
    bool arm_collision;
} RaceIo;

void RaceIo_Travel(const RaceConfig *cfg, TravelCalibration *travel);
bool RaceIo_Open(const RaceConfig *cfg, uint32_t now);
bool RaceIo_OpenMode(const RaceConfig *cfg, RaceIoMode mode, uint32_t now);
bool RaceIo_Ready(uint32_t now);
bool RaceIo_ReadyMode(RaceIoMode mode, uint32_t now);
void RaceIo_Start(RaceIo *io, const RaceConfig *cfg);
void RaceIo_StartMode(RaceIo *io, const RaceConfig *cfg, RaceIoMode mode);
void RaceIo_Poll(RaceIo *io, Race *race, uint32_t now);
FieldPoint RaceIo_EncoderPosition(const RaceIo *io);
FieldPoint RaceIo_ControlPosition(const RaceIo *io);
const char *RaceIo_ImuPosition(const RaceIo *io, uint32_t now, bool finish, FieldPoint *position);
void RaceIo_Stop(void);
#endif
