#include "mock_flash.h"
#include "profile_store.h"
#include <stdio.h>
#include <string.h>
#include <assert.h>

static void check_legacy_pid(unsigned count, bool uneven)
{
    uint32_t words[256] = {0x32505847UL,7,1,count,0,0,0};
    uint32_t crc=UINT32_MAX;
    unsigned i, bit;
    RaceConfig c,restored;
    MockFlash_Reset();
    RaceConfig_Default(&c);
    c.strafe_pct=110;
    c.kp100=2000;
    if (uneven) {
        c.pose[TRAY_2].lift=-1050;
        words[5]=8191;
        words[6]=BOOT_MATCH;
    }
    words[4]=RaceConfig_HashPrefix(&c,count);
    for (i=0;i<count;i++) words[7+i]=(uint32_t)RaceConfig_Get(&c,&race_fields[i]);
    for (i=1;i<count+7;i++) {
        crc^=words[i];
        for (bit=0;bit<32;bit++) crc=(crc>>1)^((crc&1)?0xEDB88320UL:0);
    }
    words[count+7]=~crc;
    assert(FlashStore_Program(PROFILE_SECTOR_A,0,words,count+8));
    assert(Profile_Load(&restored) && !memcmp(&restored,&c,sizeof(c)));
    assert(Profile_Saved()->hash==RaceConfig_Hash(&c) && !restored.ki100 && !restored.turn_ki100);
    assert(restored.tray_depth==0);
    if (uneven) assert(Profile_Saved()->recovered && Profile_Saved()->mode==BOOT_TEACH_MARKS);
    restored.tray_depth=1300;
    restored.ki100=15;
    restored.turn_ki100=5;
    assert(!Profile_Save(&restored,0,BOOT_MANUAL));
    assert(Profile_Load(&c) && !memcmp(&restored,&c,sizeof(c)));
    printf("PASS legacy Flash %u fields and independent depth round trip\n",count);
}

static void check_power_cuts(void)
{
    RaceConfig first, second, restored;
    int n, size;
    RaceConfig_Default(&first);
    second = first;
    second.zone = 2;
    MockFlash_Reset();
    assert(!Profile_Load(&restored));
    assert(!Profile_Save(&first, 8191, BOOT_MATCH));
    size = (int)MockFlash_Writes();
    /* 在每一个写字边界切断，包括提交标志前后的两个边界。 */
    for (n = 0; n <= size; ++n) {
        MockFlash_Reset();
        assert(!Profile_Load(&restored));
        assert(!Profile_Save(&first, 8191, BOOT_MATCH));
        MockFlash_CutAfter(n);
        assert((Profile_Save(&second, 4, BOOT_MARKS) == NULL) == (n == size));
        assert(Profile_Load(&restored));
        if (n < size) {
            assert(!memcmp(&restored, &first, sizeof(first)));
            assert(n == 0 || Profile_Saved()->recovered);
        } else assert(!memcmp(&restored, &second, sizeof(second)));
        MockFlash_CutAfter(-1);
        assert(!Profile_Save(&second, 0, BOOT_MANUAL));
        assert(Profile_Load(&restored) && restored.zone == 2 && !Profile_Saved()->recovered);
    }
    printf("PASS Flash power cuts at %d boundaries, no hybrid profiles\n", size+1);
}

static void check_rollover(void)
{
    RaceConfig c, restored;
    unsigned i, before;
    MockFlash_Reset();
    RaceConfig_Default(&c);
    assert(!Profile_Load(&restored));
    assert(Profile_Save(&c, 0, BOOT_MATCH) && Profile_Save(&c, 0, BOOT_MARKS));
    c.chassis_only = 1;
    assert(Profile_Save(&c, 8191, BOOT_MATCH));
    c.chassis_only = 0;
    for (i = 1; i <= 385; ++i) {
        c.diameter_um = (int32_t)(76000+i);
        if (i == 129 || i == 257) {
            MockFlash_EraseFailure(true);
            assert(Profile_Save(&c, 8191, BOOT_MATCH));
            assert(Profile_Load(&restored) && restored.diameter_um == c.diameter_um-1);
            MockFlash_EraseFailure(false);
        }
        assert(!Profile_Save(&c, 8191, BOOT_MATCH));
        before = MockFlash_Writes();
        assert(!Profile_Save(&c, 8191, BOOT_MATCH) && MockFlash_Writes() == before);
        assert(Profile_Load(&restored) && !memcmp(&restored, &c, sizeof(c)));
        assert(Profile_Saved()->generation == i && !Profile_Saved()->recovered);
    }
    assert(MockFlash_Erases() == 3);
    MockFlash_Flip(PROFILE_SECTOR_B, 1); /* 385 -> 384，不能只比较损坏的序号 */
    assert(Profile_Load(&restored) && restored.diameter_um == 76384);
    assert(Profile_Saved()->recovered);
    MockFlash_Flip(PROFILE_SECTOR_B, 1);
    MockFlash_Flip(PROFILE_SECTOR_B, 15);
    assert(Profile_Load(&restored) && restored.diameter_um == 76384);
    assert(Profile_Saved()->recovered);
    assert(!Profile_Save(&restored, 4, BOOT_MARKS));
    assert(Profile_Load(&restored) && !Profile_Saved()->recovered && Profile_Saved()->mode == BOOT_MARKS);
    puts("PASS Flash boundaries, wrong modes, duplicate, three sector changes, erase failure, CRC fallback");
}

int main(void)
{
    check_power_cuts();
    check_legacy_pid(129,false);
    check_legacy_pid(133,false);
    check_legacy_pid(134,false);
    check_legacy_pid(151,false);
    check_legacy_pid(133,true);
    check_rollover();
    return 0;
}
