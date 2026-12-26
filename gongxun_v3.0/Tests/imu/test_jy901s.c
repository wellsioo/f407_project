#include "jy901s.h"

#include <assert.h>
#include <stdio.h>

/* Fixed wire examples using signed little-endian counts. */
static const uint8_t accel[] =
    {0x55,0x51, 0x00,0x08, 0x00,0xf8, 0x00,0x80, 0x00,0x00, 0x26};
static const uint8_t gyro[] =
    {0x55,0x52, 0x00,0x40, 0x00,0xc0, 0x00,0x00, 0x00,0x00, 0xa7};
static const uint8_t angle[] =
    {0x55,0x53, 0x00,0x40, 0x00,0xe0, 0x00,0x7f, 0x55,0x00, 0x9c};
static const uint8_t negative[] =
    {0x55,0x53, 0x00,0x00, 0x00,0x00, 0x00,0x81, 0x00,0x00, 0x29};

static uint8_t packet(JY901S *imu, const uint8_t *data, uint32_t ms)
{
    unsigned i;
    for (i = 0U; i < 10U; ++i) {
        assert(JY901S_Feed(imu, data[i], ms) == 0U);
    }
    return JY901S_Feed(imu, data[10], ms);
}

static void check_units_and_age(void)
{
    JY901S imu;
    JY901S_Init(&imu);
    assert(!JY901S_AngleFresh(&imu, 0U, 500U));
    assert(packet(&imu, accel, 0U) == 0x51U);
    assert(imu.accel_g[0] == 1.0f && imu.accel_g[1] == -1.0f);
    assert(imu.accel_g[2] == -16.0f);
    assert(packet(&imu, gyro, 1U) == 0x52U);
    assert(imu.gyro_dps[0] == 1000.0f && imu.gyro_dps[1] == -1000.0f);
    assert(!JY901S_AngleFresh(&imu, 1U, 500U));
    assert(packet(&imu, angle, 2U) == 0x53U);
    assert(imu.angle_deg[0] == 90.0f && imu.angle_deg[1] == -45.0f);
    assert(imu.angle_deg[2] == 178.59375f);
    assert(packet(&imu, gyro, 503U) == 0x52U);
    assert(!JY901S_AngleFresh(&imu, 503U, 500U));
    assert(imu.angle_frames == 1U && imu.valid_frames == 4U);
}

static void check_wrap_and_reconnect(void)
{
    JY901S imu;
    JY901S_Init(&imu);
    packet(&imu, angle, UINT32_MAX - 9U);
    assert(JY901S_AngleFresh(&imu, 0U, 10U));
    assert(!JY901S_AngleFresh(&imu, 0U, 9U));
    packet(&imu, negative, 1U);
    assert(imu.yaw_epoch == 1U && imu.yaw_unwrapped_deg == 181.40625f);
    packet(&imu, angle, 20U);
    assert(imu.yaw_unwrapped_deg == 178.59375f);
    packet(&imu, negative, 521U);
    assert(imu.yaw_epoch == 2U && imu.yaw_unwrapped_deg == -178.59375f);
}

static void check_resync(void)
{
    JY901S imu;
    unsigned i;
    JY901S_Init(&imu);
    JY901S_Feed(&imu, 0xfeU, 0U);
    /* Lost checksum and embedded 0x55, followed immediately by a valid frame. */
    for (i = 0U; i < 10U; ++i) {
        JY901S_Feed(&imu, angle[i], 0U);
    }
    assert(packet(&imu, negative, 1U) == 0x53U);
    assert(imu.checksum_errors > 0U && imu.angle_frames == 1U);
    /* Bad checksum must not publish a new sample. */
    for (i = 0U; i < 10U; ++i) {
        JY901S_Feed(&imu, negative[i], 10U);
    }
    JY901S_Feed(&imu, 0xffU, 10U);
    assert(imu.angle_ms == 1U && imu.valid_frames == 1U);
    /* Do not assemble a packet across a long pause. */
    for (i = 0U; i < 11U; ++i) {
        JY901S_Feed(&imu, gyro[i], i < 8U ? 20U : 320U);
    }
    assert(imu.gyro_frames == 0U);
    assert(packet(&imu, gyro, 321U) == 0x52U);
}

int main(void)
{
    check_units_and_age();
    check_wrap_and_reconnect();
    check_resync();
    puts("JY901S tests passed");
    return 0;
}
