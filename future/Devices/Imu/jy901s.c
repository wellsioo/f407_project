#include "jy901s.h"

#include <string.h>

/* Host-side policies for the bench, not properties of the WIT protocol. */
#define BYTE_GAP_MS  100U
#define YAW_GAP_MS   500U

void JY901S_Init(JY901S *imu)
{
    memset(imu, 0, sizeof(*imu));
}

bool JY901S_AngleFresh(const JY901S *imu, uint32_t now_ms, uint32_t max_age_ms)
{
    return imu->yaw_epoch != 0U && (uint32_t)(now_ms - imu->angle_ms) <= max_age_ms;
}

static void decode_axes(const uint8_t *data, float scale, float axes[3])
{
    unsigned i;
    for (i = 0U; i < 3U; ++i) {
        int32_t raw = data[0] | ((int32_t)data[1] << 8);
        if (raw >= 32768) {
            raw -= 65536;
        }
        axes[i] = (float)raw * scale;
        data += 2;
    }
}

static void decode_angles(JY901S *imu, uint32_t now_ms)
{
    float previous = imu->angle_deg[2];
    decode_axes(&imu->frame[2], 180.0f / 32768.0f, imu->angle_deg);
    if (JY901S_AngleFresh(imu, now_ms, YAW_GAP_MS)) {
        float delta = imu->angle_deg[2] - previous;
        if (delta > 180.0f) {
            delta -= 360.0f;
        } else if (delta < -180.0f) {
            delta += 360.0f;
        }
        imu->yaw_unwrapped_deg += delta;
    } else {
        /* A gap makes the turn count ambiguous. Start a new segment. */
        imu->yaw_unwrapped_deg = imu->angle_deg[2];
        imu->yaw_epoch++;
    }
    imu->angle_ms = now_ms;
    imu->angle_frames++;
}

uint8_t JY901S_Feed(JY901S *imu, uint8_t byte, uint32_t now_ms)
{
    unsigned i;
    uint8_t sum = 0U;
    if ((uint32_t)(now_ms - imu->last_byte_ms) > BYTE_GAP_MS) {
        imu->used = 0U;
    }
    imu->last_byte_ms = now_ms;
    if (imu->used == 0U && byte != 0x55U) {
        return 0U;
    }
    imu->frame[imu->used++] = byte;
    if (imu->used < sizeof(imu->frame)) {
        return 0U;
    }
    for (i = 0U; i < 10U; ++i) {
        sum = (uint8_t)(sum + imu->frame[i]);
    }
    imu->used = 0U;
    if (sum != imu->frame[10]) {
        /* The next header may already be in this packet after a dropped byte. */
        imu->checksum_errors++;
        for (i = 1U; i < sizeof(imu->frame); ++i) {
            if (imu->frame[i] == 0x55U) {
                imu->used = (uint8_t)(sizeof(imu->frame) - i);
                memmove(imu->frame, &imu->frame[i], imu->used);
                break;
            }
        }
        return 0U;
    }

    switch (imu->frame[1]) {
    /* 加速度. */
    case 0x51U:
        decode_axes(&imu->frame[2], 16.0f / 32768.0f, imu->accel_g);
        imu->accel_ms = now_ms;
        imu->accel_frames++;
        break;
    /* 角速度. */
    case 0x52U:
        decode_axes(&imu->frame[2], 2000.0f / 32768.0f, imu->gyro_dps);
        imu->gyro_ms = now_ms;
        imu->gyro_frames++;
        break;
    /* 角度. */
    case 0x53U:
        decode_angles(imu, now_ms);
        break;
    default:
        return 0U;
    }
    imu->valid_frames++;
    return imu->frame[1];
}
