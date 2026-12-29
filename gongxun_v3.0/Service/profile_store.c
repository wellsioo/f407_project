/* 每个 1 KiB 槽只写一次，两个 128 KiB 扇区轮换。写完且回读正确才提交。
 * 参数按 race_fields.def 的线序序列化，避免结构体填充、成员顺序变化破坏档案。 */
#include "profile_store.h"
#include "flash_store.h"
#include <string.h>

#define SLOT_WORDS 256U
#define SLOT_COUNT (STORE_WORDS / SLOT_WORDS)
#define RECORD_TAG 0x32505847UL
#define FORMAT_VERSION 1U
#define MEASURED_HARDWARE 0x1FFFU
#define MEASURED_AXES (1U << 2)

enum { COMMIT, SEQUENCE, FORMAT, COUNT, HASH, MASK, MODE, PAYLOAD };
static SavedProfile saved;
static unsigned active_sector, next_slot;
static uint32_t data[SLOT_WORDS]; /* 静态工作区，避免压入 debug 任务栈 */

const SavedProfile *Profile_Saved(void) { return &saved; }
bool Profile_MatchesDatum(const RaceConfig *cfg)
{
    return saved.generation && !saved.recovered && RaceConfig_HasDatum(cfg) &&
           !memcmp(cfg->datum_md,saved.datum_md,sizeof(saved.datum_md));
}

static uint32_t checksum(const uint32_t *p, unsigned n)
{
    uint32_t crc = UINT32_MAX;
    unsigned bit;
    while (n--) {
        crc ^= *p++;
        for (bit = 0; bit < 32; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
    }
    return ~crc;
}

static bool permitted(const RaceConfig *c, unsigned mask, BootMode mode)
{
    if (mask > 0x3FFFU || (unsigned)mode > BOOT_TEACH_MARKS) return false;
    if (mode == BOOT_MATCH)
        return (mask & MEASURED_HARDWARE) == MEASURED_HARDWARE && !c->chassis_only;
    if (mode==BOOT_TEACH_MARKS && c->road_mode) return true;
    return mode == BOOT_MANUAL || (mask & MEASURED_AXES) != 0;
}

/* 旧版中间 14 项只参与原校验，X 的 RPM/s 不转换成 Emm 档位。 */
#define GX_LEGACY_LAYOUT
#define FIELD(member, initial, lo, hi) #member,
#define LEGACY FIELD
static const char *const legacy_keys[] = {
#include "race_fields.def"
};
#undef LEGACY
#undef FIELD
#undef GX_LEGACY_LAYOUT

static bool decode(const volatile uint32_t *src, RaceConfig *candidate, bool *review)
{
    unsigned i, count = src[COUNT], tail = PAYLOAD + count;
    /* 兼容未带 PID 或车槽独立限深的旧版，先按原来的长度校验，再用默认值补齐。 */
    if (src[COMMIT] != RECORD_TAG || src[FORMAT] != FORMAT_VERSION ||
        (count != race_field_count && count != 167U && count != 166U && count != 163U && count != 151U && count != 134U &&
         count != 133U && count != 129U) || tail >= SLOT_WORDS) return false;
    for (i = SEQUENCE; i <= tail; ++i) data[i] = src[i];
    if (data[MODE] > BOOT_TEACH_MARKS || checksum(data+SEQUENCE, tail-SEQUENCE) != data[tail])
        return false;
    RaceConfig_Default(candidate);
    uint32_t hash=2166136261U;
    if (count!=race_field_count && count>sizeof(legacy_keys)/sizeof(legacy_keys[0])) return false;
    for (i=0; i<count; ++i) {
        const RaceField *f = count==race_field_count ? &race_fields[i] : RaceConfig_Find(legacy_keys[i]);
        const char *key = f ? f->key : legacy_keys[i];
        hash=RaceConfig_HashField(hash,key,data[PAYLOAD+i]);
        if (f && !RaceConfig_Set(candidate,f,(int32_t)data[PAYLOAD+i])) return false;
        if (!f && strncmp(key,"drive_x[",8) && strncmp(key,"x_ramp[",7)) return false;
    }
    if (hash != data[HASH] ||
        !permitted(candidate, data[MASK], (BootMode)data[MODE])) return false;
    if (count != race_field_count) data[HASH] = RaceConfig_Hash(candidate);
    if (data[MODE] == BOOT_TEACH_MARKS) return !RaceConfig_CheckBench(candidate);
    /* 旧版 5 号屏口已交给树莓派。仅为读回保留原字段，禁止旧接线上电待赛。 */
    if (candidate->screen_port == 5) {
        const char *error;
        candidate->screen_port = 4;
        error = RaceConfig_Check(candidate);
        candidate->screen_port = 5;
        return !error;
    }
    const char *issue = RaceConfig_Check(candidate);
    /* 旧记录的 CRC 及原表哈希都已通过。新限深规则不通过时仅供读回与示教，
     * 不回落到更早的整表，更不能用旧待赛模式自动认标。 */
    if (count != race_field_count && issue &&
        (!strcmp(issue,"tray_depth") || !strcmp(issue,"arm_clearance"))) {
        data[MODE] = BOOT_TEACH_MARKS;
        *review = true;
        return true;
    }
    return !issue;
}

static void remember(unsigned sector, unsigned index, const RaceConfig *cfg)
{
    active_sector = sector;
    next_slot = index + 1U;
    saved.generation = data[SEQUENCE];
    saved.hash = data[HASH];
    saved.measured = data[MASK];
    saved.mode = (BootMode)data[MODE];
    saved.recovered = false;
    memcpy(saved.datum_md,cfg->datum_md,sizeof(saved.datum_md));
}

bool Profile_Load(RaceConfig *cfg)
{
    RaceConfig candidate;
    unsigned sector, slot, end[2] = {0, 0};
    unsigned valid[2] = {0, 0}, a, b;
    memset(&saved, 0, sizeof(saved));
    bool legacy_review = false;
    active_sector = PROFILE_SECTOR_A;
    next_slot = 0;
    /* 从两区尾端寻找有效记录。遇到中断的写入，保留前一份且禁止自动待赛。 */
    for (sector = PROFILE_SECTOR_A; sector <= PROFILE_SECTOR_B; ++sector) {
        const volatile uint32_t *base = FlashStore_Data(sector);
        for (slot = SLOT_COUNT; slot > 0; --slot) {
            const volatile uint32_t *src = base + (slot-1U)*SLOT_WORDS;
            bool review = false;
            uint32_t n = src[SEQUENCE];
            if (n == UINT32_MAX && src[COMMIT] == UINT32_MAX) continue;
            if (!end[sector-PROFILE_SECTOR_A]) end[sector-PROFILE_SECTOR_A] = slot;
            if (!n || n == UINT32_MAX || !decode(src, &candidate, &review)) continue;
            valid[sector-PROFILE_SECTOR_A] = slot;
            if (n > saved.generation) {
                *cfg = candidate;
                remember(sector, slot-1U, &candidate);
                legacy_review = review;
            }
            break;
        }
    }
    /* 损坏的序号也可能比旧序号小。按槽的物理顺序检测尾部损坏。
     * 当前区写满后，另一区尾部若有破损也按切区时断电保守处理。 */
    a = active_sector - PROFILE_SECTOR_A;
    b = 1U - a;
    next_slot = end[a];
    saved.recovered = end[a] != valid[a] ||
                      ((!saved.generation || next_slot == SLOT_COUNT) && end[b] != valid[b]);
    saved.recovered |= legacy_review;
    return saved.generation != 0;
}

const char *Profile_Save(const RaceConfig *cfg, unsigned measured, BootMode mode)
{
    unsigned sector = active_sector, slot = next_slot;
    unsigned i, offset, tail = PAYLOAD + race_field_count;
    uint32_t hash = RaceConfig_Hash(cfg);
    const char *error = mode == BOOT_TEACH_MARKS ? RaceConfig_CheckBench(cfg) : RaceConfig_Check(cfg);
    if (tail >= SLOT_WORDS || error) return "profile_invalid";
    if (!permitted(cfg, measured, mode)) return "profile_unmeasured";
    if (!saved.recovered && saved.generation && saved.hash == hash &&
        saved.measured == measured && saved.mode == mode) return NULL;
    if (saved.generation >= UINT32_MAX-1U) return "profile_full";
    if (slot >= SLOT_COUNT) {
        /* 只有切区时才擦除另一扇区。当前有效记录始终保留。 */
        sector = sector == PROFILE_SECTOR_A ? PROFILE_SECTOR_B : PROFILE_SECTOR_A;
        if (!FlashStore_Erase(sector)) return "profile_erase";
        slot = 0;
    }
    data[COMMIT] = RECORD_TAG;
    data[SEQUENCE] = saved.generation + 1U;
    data[FORMAT] = FORMAT_VERSION;
    data[COUNT] = race_field_count;
    data[HASH] = hash;
    data[MASK] = measured;
    data[MODE] = mode;
    for (i = 0; i < race_field_count; ++i)
        data[PAYLOAD+i] = (uint32_t)RaceConfig_Get(cfg, &race_fields[i]);
    data[tail] = checksum(data+SEQUENCE, tail-SEQUENCE);
    offset = slot*SLOT_WORDS;
    if (!FlashStore_Program(sector, offset+SEQUENCE, data+SEQUENCE, tail-SEQUENCE+1U) ||
        !FlashStore_Program(sector, offset+COMMIT, data+COMMIT, 1)) {
        if (sector == active_sector) ++next_slot;
        saved.recovered = true;
        return "profile_write";
    }
    remember(sector, slot, cfg);
    return NULL;
}
