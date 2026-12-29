#ifndef GX_RACE_CONFIG_H
#define GX_RACE_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* 场地左下为原点，车头沿 +X，车左沿 +Y。所有点均为车体中心，单位 mm。 */
typedef struct { int32_t x, y; } FieldPoint;
typedef enum { DOCK_QR, DOCK_RAW, DOCK_PROCESS, DOCK_STORE, DOCK_COUNT } Dock;

typedef enum { ARM_ROTATE, ARM_LIFT, ARM_REACH, ARM_AXES } ArmAxis;
typedef struct {
    int32_t min, max;       /* 相对本次人工零点的有符号脉冲，已包含安装方向 */
    int32_t rpm, ppr;       /* 电机轴 RPM、每转脉冲数 */
} AxisLimit;

typedef enum { CLAW, TRAY, SCANNER, SERVO_ROLES } ServoRole;
typedef struct {
    int32_t port, low, high, wait_ms;
} ServoLimit;

typedef struct { int32_t rotate, lift, reach; } ToolPose;
typedef enum {
    RAW_POSE,
    TRAY_1, TRAY_2, TRAY_3,
    PROCESS_1, PROCESS_2, PROCESS_3,
    STORE_1, STORE_2, STORE_3,
    STACK_1, STACK_2, STACK_3,
    POSE_COUNT
} PoseId;

/* 全部是 int32_t。参数表的字段路径同时用作串口键名和电脑档案键名。 */
typedef struct RaceConfig {
    int32_t zone, body_mm, margin_mm, yaw_limit, travel_rpm;
    int32_t diameter_um, track_um, base_um, ratio_milli, strafe_pct;
    int32_t motor_sign[4], kp100, kd100, arrival_mm, ramp, brake;
    FieldPoint dock[DOCK_COUNT];
    int32_t qr_search_mm;
    AxisLimit axis[ARM_AXES];
    int32_t safe_lift, folded_reach, folded_rotate, lift_sign, reach_sign, start_tolerance;
    int32_t guard_ms;            /* 手动速度模式，接近限位时预留的停车时间 */
    int32_t park_each;           /* 1 每件回行车角，0 同站省去中间回转 */
    ToolPose pose[POSE_COUNT];
    ServoLimit servo[SERVO_ROLES];
    int32_t open_us, closed_us, tray_us[3], scan_out_us, scan_in_us;
    int32_t stable_frames, age_ms, confidence, pixel_tol, adjust_limit, adjust_tries;
    int32_t rotate_x100, rotate_y100, reach_x100, reach_y100;
    int32_t imu_baud, pi_baud, scan_ms, seek_ms, vision_ms, round_ms;
    int32_t screen_port, screen_baud;  /* 4=U14，2=U12，0=委托树莓派 */
    int32_t tolerant_mode;             /* 1 比赛容错模式，0 严苛模式 */
    int32_t fault_screen;              /* 0 关 / 1 保码显错 / 2 强制大字 */
    int32_t endgame_ms;                /* 容错收尾保底回家余量，ms */
    int32_t chassis_only;              /* 1 纯底盘巡航联调（跳过臂与舵机） */
    int32_t key_input;                 /* 旧档保留字段，不参与启动 */
    int32_t ki100, turn_kp100, turn_ki100, turn_kd100;
    int32_t tray_depth; /* 0 沿用最浅槽深，正值从安全高度沿下降方向计 */
    int32_t emm_accel[7]; /* Emm 1..7 号，0 直达，1..255 递增 */
    int32_t axis_tol[3], reach_settle_ms, trim_accel[3], trim_span[3];
    int32_t finish_rpm[3]; /* 0 保持原速，否则长行程末段限速 */
    int32_t road_mode, boot_md, boot_rpm, encoder_sign, torque_mnm, kt[7];
    int32_t datum_md[ARM_AXES]; /* 持久化的 5、6、7 轴单圈基准，-1 为未采集 */
    int32_t boot_signs; /* -1 未核对，bit 0..2 表示对应轴的编码与脉冲反向 */
} RaceConfig;

typedef struct {
    const char *key;
    int32_t initial, min, max;
    unsigned offset;
} RaceField;

extern const RaceField race_fields[];
extern const unsigned race_field_count;
void RaceConfig_Default(RaceConfig *cfg);
const RaceField *RaceConfig_Find(const char *key);
bool RaceConfig_Set(RaceConfig *cfg, const RaceField *field, int32_t value);
int32_t RaceConfig_Get(const RaceConfig *cfg, const RaceField *field);
uint32_t RaceConfig_Hash(const RaceConfig *cfg);
uint32_t RaceConfig_HashField(uint32_t hash, const char *key, uint32_t value);
/* 成功返回 NULL，失败返回第一个有问题的项目。 */
const char *RaceConfig_CheckBench(const RaceConfig *cfg);
const char *RaceConfig_CheckRoute(const RaceConfig *cfg);
const char *RaceConfig_Check(const RaceConfig *cfg);
bool RaceConfig_InRange(const RaceConfig *cfg, ArmAxis axis, int32_t pulses);
bool RaceConfig_HasDatum(const RaceConfig *cfg);
/* 基于三轴当前真实脉冲 pos[ARM_AXES] 检查本次单轴目标是否满足防砸车/防低位横扫约束。 */
int32_t RaceConfig_TrayFloor(const RaceConfig *cfg);
bool RaceConfig_StationJog(const RaceConfig *cfg, int32_t rotate, int32_t reach);
int32_t RaceConfig_LiftFloor(const RaceConfig *cfg, int32_t rotate, int32_t reach);
bool RaceConfig_ArmSafeMove(const RaceConfig *cfg, ArmAxis axis, int32_t target,
                            const int32_t pos[ARM_AXES]);
#endif
