
/**
 * @file
 * @brief F407 位姿上报、航点接收和惯导解码。
 */
#pragma once
#include <stdint.h>
#include <string.h>

/* Single foreground owner. Use an RX ring between ISR and foreground. */

/// @brief 由前台独占的 14 字节航点解析状态。
typedef struct {
    uint8_t buf[14], used, valid, seen;
    uint16_t seq, x, y;
    uint32_t last_ms, bad;
} FieldLink;

/**
 * @brief 计算 FP 校验值。
 *
 * @param[in]  p  输入字节
 * @param[in]  n  字节数
 *
 * @return 16 位 CRC
 */
static inline uint16_t fp_crc(const uint8_t *p, unsigned n) {
    uint16_t c = 65535;
    while (n--) {
        c ^= (uint16_t)*p++ << 8;
        for (int i = 0; i < 8; i++)
            c = (uint16_t)((c << 1) ^ ((c & 32768) ? 0x1021 : 0));
    }
    return c;
}

/**
 * @brief 读取小端整数。
 *
 * @param[in]  p  两字节输入
 *
 * @return 无符号值
 */
static inline uint16_t fp_get(const uint8_t *p) {
    return p[0] | ((uint16_t)p[1] << 8);
}

/**
 * @brief 写入小端整数。
 *
 * @param[out]  p  两字节输出
 * @param[in]   v  待写值
 */
static inline void fp_put(uint8_t *p, uint16_t v) {
    p[0] = v;
    p[1] = v >> 8;
}

/**
 * @brief 编码位姿，坐标或航向越界时清除有效标志。
 *
 * @param[out]  p      14 字节输出
 * @param[in]   seq    帧序号
 * @param[in]   x      场地 X，mm
 * @param[in]   y      场地 Y，mm
 * @param[in]   angle  顺时针航向，百分之一度
 * @param[in]   fixed  定位有效标志
 */
static inline void fp_pose(uint8_t *p, uint16_t seq, int16_t x, int16_t y, uint16_t angle,
                           uint8_t fixed) {
    p[0] = 'F';
    p[1] = 'P';
    p[2] = 1;
    fp_put(p + 3, seq);
    fp_put(p + 5, x);
    fp_put(p + 7, y);
    fp_put(p + 9, angle);
    p[11] = fixed && angle < 36000 && x >= 0 && y >= 0 && x <= 2400 && y <= 2400;
    fp_put(p + 12, fp_crc(p, 12));
}

/**
 * @brief 按字节解析航点，坏帧移位重同步，重复帧不刷新时间。
 *
 * @param[in,out]  f   解析器
 * @param[in]      b   输入字节
 * @param[in]      ms  当前毫秒
 */
static inline void fp_feed(FieldLink *f, uint8_t b, uint32_t ms) {
    uint8_t *p = f->buf;
    p[f->used++] = b;
    if (f->used < 14)
        return;
    if (p[0] != 'F' || p[1] != 'P' || p[2] != 2 || fp_crc(p, 12) != fp_get(p + 12)) {
        f->valid = 0;
        f->bad++;
        memmove(p, p + 1, 13);
        f->used = 13;
        return;
    }
    f->used = 0;
    uint16_t seq = fp_get(p + 3);
    if (f->seen && f->seq == seq)
        return;
    f->seen = 1;
    f->seq = seq;
    f->last_ms = ms;
    f->x = fp_get(p + 5);
    f->y = fp_get(p + 7);
    f->valid = (p[11] == 1 && f->x <= 2400 && f->y <= 2400);
}

/**
 * @brief 检查航点时效。
 *
 * @param[in]  f   接收状态
 * @param[in]  ms  当前毫秒
 *
 * @return 有效且不足 300 ms 时为真
 */
static inline int fp_ready(const FieldLink *f, uint32_t ms) {
    return f->valid && (uint32_t)(ms - f->last_ms) < 300;
}

/* Optional JY901S UART angle frame 0x55 0x53, yaw in centidegrees.
   Apply mounting sign and zero before calling fp_pose. */

/**
 * @brief 校验 JY901S 角度帧。
 *
 * @param[in]   b    11 字节输入
 * @param[out]  yaw  原始偏航，百分之一度
 *
 * @return 成功返回 1
 */
static inline int fp_yaw(const uint8_t b[11], int32_t *yaw) {
    uint8_t sum = 0;
    for (int i = 0; i < 10; i++)
        sum += b[i];
    if (sum != b[10] || b[0] != 0x55 || b[1] != 0x53)
        return 0;
    *yaw = (int16_t)fp_get(b + 6) * 18000L / 32768L;
    return 1;
}
