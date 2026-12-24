#ifndef GX_PROFILE_STORE_H
#define GX_PROFILE_STORE_H

#include "race_config.h"

typedef enum { BOOT_MANUAL, BOOT_MARKS, BOOT_MATCH, BOOT_TEACH_MARKS } BootMode;
typedef struct {
    uint32_t generation, hash;
    unsigned measured;
    BootMode mode;
    bool recovered;
} SavedProfile;

/* 仅 debug 任务访问。measured 的位序与 race_fields.def 各组首次出现顺序相同。 */
bool Profile_Load(RaceConfig *cfg);
const SavedProfile *Profile_Saved(void);
const char *Profile_Save(const RaceConfig *cfg, unsigned measured, BootMode mode);
#endif
