#ifndef GONGXUN_JY901S_H
#define GONGXUN_JY901S_H

#include <stdbool.h>
#include <stdint.h>

/* Passive WIT standard UART receiver. Feed and read in the same context. */
typedef struct {
    float accel_g[3];       /* Sensor X, Y, Z. */
    float gyro_dps[3];      /* Sensor X, Y, Z. */
    float angle_deg[3];     /* Roll, pitch, yaw. */
    float yaw_unwrapped_deg;
    uint32_t accel_ms;
    uint32_t gyro_ms;
    uint32_t angle_ms;
    uint32_t accel_frames;
    uint32_t gyro_frames;
    uint32_t angle_frames;
    uint32_t valid_frames;  /* Decoded 0x51, 0x52 and 0x53 frames. */
    uint32_t checksum_errors;
    uint32_t yaw_epoch;     /* Changes on first angle after a long gap. */

    /* Internal stream state. */
    uint32_t last_byte_ms;
    uint8_t frame[11];
    uint8_t used;
} JY901S;

void JY901S_Init(JY901S *imu);
/* Returns 0x51, 0x52 or 0x53 for a complete new sample, otherwise zero. */
uint8_t JY901S_Feed(JY901S *imu, uint8_t byte, uint32_t now_ms);
/* Timestamp is the reception of the last byte of a valid angle packet. */
bool JY901S_AngleFresh(const JY901S *imu, uint32_t now_ms, uint32_t max_age_ms);

#endif
