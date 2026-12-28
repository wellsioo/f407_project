#ifndef ZDT_XS_H
#define ZDT_XS_H

#include <stdbool.h>
#include <stdint.h>

/* ZDT_X42S V1.1.0, native serial protocol, fixed 0x6B trailer only.
 * One instance per physical bus. Call from a single execution context. */
typedef enum {
    ZDT_HEARTBEAT  = 0x16, /* X42S/Y42, protection timeout in ms, 0 = off */
    ZDT_OPTIONS    = 0x1A, /* X42S/Y42, bit1: 0 X, 1 Emm. Version alone is insufficient. */
    ZDT_VERSION    = 0x1F,
    ZDT_VOLTAGE    = 0x24,
    ZDT_PHASE_MA   = 0x27,
    ZDT_ENCODER    = 0x31,
    ZDT_SPEED      = 0x35,
    ZDT_POSITION   = 0x36,
    ZDT_FLAGS      = 0x3A,
    ZDT_HOME_FLAGS = 0x3B,
    ZDT_BOTH_FLAGS = 0x3C  /* X42S, home flags [15:8], motor flags [7:0] */
} ZdtQuery;

typedef enum {
    ZDT_IDLE, ZDT_WAITING, ZDT_READY, ZDT_TIMEOUT, ZDT_REJECTED
} ZdtState;

typedef struct {
    uint8_t address;
    uint8_t command;
    bool negative;
    /* Raw big-endian magnitude. For 1F: FW[31:16], HW[15:0].
     * Position and speed scales depend on the actual firmware mode. */
    uint32_t magnitude;
} ZdtReply;

typedef struct {
    ZdtState state;
    ZdtReply reply;                /* Valid measurement only in ZDT_READY. */
    uint32_t started_ms, last_byte_ms;
    uint32_t timeout_ms;
    uint8_t rx[8];
    uint8_t expected;
    uint8_t used;
} ZdtBus;

void zdt_init(ZdtBus *bus);
/* On success the caller sends exactly 3 bytes. Cancel if TX fails.
 * Rejects broadcasts, non-read commands, and concurrent transactions. */
bool zdt_begin(ZdtBus *bus, uint8_t address, uint8_t command,
               uint32_t now_ms, uint32_t timeout_ms, uint8_t tx[3]);
void zdt_feed(ZdtBus *bus, uint8_t byte, uint32_t now_ms);
void zdt_poll(ZdtBus *bus, uint32_t now_ms);
void zdt_cancel(ZdtBus *bus);

typedef struct {
    uint16_t microsteps;  /* 1..256, raw 00 means 256 */
    uint8_t response;     /* 0 None, 1 Receive, 2 Reached, 3 Both, 4 Other */
} ZdtEmmConfig;

/* ID 42 6C 6B uses a separate 33-byte reply, not the short query buffer.
 * The caller must match data[0] against the requested address. */
bool zdt_parse_emm_config(const uint8_t *data, uint8_t length, ZdtEmmConfig *out);

/* Unicast frames. No I/O and no implicit arming.
 * Defaults assumed: Emm S_Vel_IS off, X S_PosTDP off. */
typedef struct {
    uint8_t data[16];
    uint8_t length;                /* Zero on invalid input. */
} ZdtFrame;

/* Up to seven FD frames and two homogeneous AA envelopes. */
typedef struct {
    uint8_t data[119];
    uint8_t length;                /* Zero on invalid input. */
} ZdtBatch;

typedef enum {
    ZDT_RELATIVE_TO_TARGET = 0,
    ZDT_ABSOLUTE = 1,
    ZDT_RELATIVE_TO_CURRENT = 2
} ZdtPositionMode;

/* X 角度单位 0.1°，主控统一为每圈 65536 计数。 */
bool zdt_parse_x_config(const uint8_t *data, uint8_t length, ZdtEmmConfig *out);
bool zdt_normalize_x(ZdtReply *reply);
uint32_t zdt_x_angle(uint32_t pulses, uint32_t ppr);

bool zdt_pack_enable(ZdtFrame *frame, uint8_t address, bool enable);
bool zdt_pack_stop(ZdtFrame *frame, uint8_t address);
bool zdt_pack_emm_speed(ZdtFrame *frame, uint8_t address, bool ccw,
                        uint16_t rpm, uint8_t accel_level);
bool zdt_pack_x_speed(ZdtFrame *frame, uint8_t address, bool ccw,
                      uint16_t deci_rpm, uint16_t accel_rpm_s);
bool zdt_pack_emm_position(ZdtFrame *frame, uint8_t address, bool ccw,
                           uint16_t rpm, uint8_t accel_level, uint32_t pulses,
                           ZdtPositionMode mode);
bool zdt_pack_x_position(ZdtFrame *frame, uint8_t address, bool ccw,
                         uint16_t deci_rpm, uint16_t accel_rpm_s,
                         uint16_t decel_rpm_s, uint32_t deci_degrees,
                         ZdtPositionMode mode);

/* Native AA batches on supported X42S/Y42 boards. Select the builder by
 * firmware: Emm F6/FD are 8/13 bytes, X F6/FD are 9/16. FE is shared.
 * Include each address once. FD sync must be zero to suppress unsolicited
 * arrival replies. A batch receipt ACK cannot confirm individual axes. */
bool zdt_pack_emm_batch(ZdtBatch *out, const ZdtFrame *frames, uint8_t count);
bool zdt_pack_x_batch(ZdtBatch *out, const ZdtFrame *frames, uint8_t count);

#endif
