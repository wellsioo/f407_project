#ifndef GX_HEADING_H
#define GX_HEADING_H
#include <stdbool.h>
#include <stdint.h>

#define IMU_CONTROL_AGE_MS 150U

typedef struct {
    float yaw, phase, rate;
    uint32_t angle_ms, gyro_ms, generation;
    bool has_angle, has_gyro;
} HeadingSample;

typedef struct {
    float kp, ki, kd;
} HeadingGains;

typedef struct {
    float rpm;
    uint32_t sample_ms;
} HeadingIntegral;

/* 返回未限幅的航向修正量，调用方保留各模式原有的限速和制动规则。 */
float Heading_PID(HeadingIntegral *i, HeadingGains gains, float error, float rate,
                  uint32_t sample_ms, float limit);

typedef struct {
    float target, error, output, best_error;
    int16_t relative_deg;
    uint32_t start_ms, progress_ms, stable_ms, stable_angle_ms, stable_gyro_ms;
    bool stabilizing, done;
    uint32_t generation;
    HeadingGains gains;
    HeadingIntegral integral;
} HeadingControl;

bool Heading_Fresh(const HeadingSample *s, uint32_t now);
bool Heading_Start(HeadingControl *c, const HeadingSample *s, uint32_t now,
                   HeadingGains gains, int16_t relative_deg);
typedef enum {
    HEADING_OK, HEADING_STALE, HEADING_DEVIATION, TURN_TIMEOUT,
    TURN_REVERSED, TURN_STALLED
} HeadingStatus;

HeadingStatus Heading_Update(HeadingControl *c, const HeadingSample *s, uint32_t now,
                           unsigned rpm);
#endif
