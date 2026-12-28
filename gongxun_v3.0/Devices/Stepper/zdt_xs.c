#include "zdt_xs.h"

#include <string.h>

#define ZDT_TRAILER 0x6BU

/* X42S manual, sections 5.4.4, 5.5.2-16, 5.6.4 and 5.6.24. A data byte may
 * equal 0x6B, so frame boundaries are derived from the expected reply. */
static uint8_t reply_size(uint8_t command)
{
    switch (command) {
    case ZDT_HEARTBEAT:
    case ZDT_VERSION:    return 7U;
    case ZDT_BOTH_FLAGS:
    case ZDT_VOLTAGE:
    case ZDT_PHASE_MA:
    case ZDT_ENCODER:    return 5U;
    case ZDT_SPEED:      return 6U;
    case ZDT_POSITION:   return 8U;
    case ZDT_OPTIONS:
    case ZDT_FLAGS:
    case ZDT_HOME_FLAGS: return 4U;
    default:             return 0U;
    }
}

void zdt_init(ZdtBus *bus)
{
    memset(bus, 0, sizeof(*bus));
}

bool zdt_begin(ZdtBus *bus, uint8_t address, uint8_t command,
               uint32_t now_ms, uint32_t timeout_ms, uint8_t tx[3])
{
    uint8_t expected = reply_size(command);
    if (bus->state == ZDT_WAITING || address == 0U || expected == 0U ||
        timeout_ms == 0U || tx == NULL) {
        return false;
    }
    bus->reply.address = address;
    bus->reply.command = command;
    bus->reply.negative = false;
    bus->reply.magnitude = 0U;
    bus->started_ms = now_ms;
    bus->timeout_ms = timeout_ms;
    bus->expected = expected;
    bus->used = 0U;
    bus->state = ZDT_WAITING;
    tx[0] = address;
    tx[1] = command;
    tx[2] = ZDT_TRAILER;
    return true;
}

void zdt_cancel(ZdtBus *bus)
{
    bus->state = ZDT_IDLE;
    bus->used = 0U;
}

static bool is_error_code(uint8_t byte)
{
    return byte == 0xE2U || byte == 0xEEU;
}

static void parse_reply(ZdtBus *bus)
{
    uint8_t i;
    const bool signed_reply = bus->reply.command == ZDT_SPEED ||
                              bus->reply.command == ZDT_POSITION;
    const uint8_t end = bus->used - 1U;
    uint32_t value = 0U;
    if (bus->rx[end] != ZDT_TRAILER || (signed_reply && bus->rx[2] > 1U) ||
        (bus->used == 4U && is_error_code(bus->rx[2]))) {
        bus->state = ZDT_REJECTED;
        return;
    }
    for (i = signed_reply ? 3U : 2U; i < end; ++i)
        value = (value << 8) | bus->rx[i];
    bus->reply.magnitude = value;
    bus->reply.negative = signed_reply && bus->rx[2] == 1U;
    bus->state = ZDT_READY;
}

void zdt_poll(ZdtBus *bus, uint32_t now_ms)
{
    if (bus->state != ZDT_WAITING) return;
    /* Section 5.6.4 lists one payload byte in the table and bits 8-9
     * in the description. Allow time for a second payload byte. */
    if (bus->reply.command == ZDT_OPTIONS && bus->used == 4U &&
        (uint32_t)(now_ms - bus->last_byte_ms) >= 2U) {
        parse_reply(bus);
    } else if ((uint32_t)(now_ms - bus->started_ms) >= bus->timeout_ms) {
        bus->state = (bus->used == 4U && is_error_code(bus->rx[2]) &&
                      bus->rx[3] == ZDT_TRAILER) ? ZDT_REJECTED : ZDT_TIMEOUT;
    }
}

void zdt_feed(ZdtBus *bus, uint8_t byte, uint32_t now_ms)
{
    uint8_t at = bus->used;
    if (bus->state == ZDT_WAITING &&
        (uint32_t)(now_ms - bus->started_ms) >= bus->timeout_ms)
        zdt_poll(bus, now_ms);
    if (bus->state == ZDT_IDLE || bus->state == ZDT_TIMEOUT) return;

    /* Keep the leading bytes even when rejecting a mismatched frame. */
    if (at < sizeof(bus->rx)) bus->rx[bus->used++] = byte;
    if (bus->state == ZDT_READY) bus->state = ZDT_REJECTED;
    if (bus->state != ZDT_WAITING) return;
    bus->last_byte_ms = now_ms;
    if ((at == 0U && byte != bus->reply.address) ||
        (at == 1U && byte != bus->reply.command)) {
        bus->state = ZDT_REJECTED;
        return;
    }
    if (bus->reply.command == ZDT_OPTIONS) {
        if (bus->used == 5U) parse_reply(bus);
    } else if (bus->used == bus->expected) parse_reply(bus);
}

bool zdt_parse_emm_config(const uint8_t *data, uint8_t length, ZdtEmmConfig *out)
{
    /* Sections 5.8.5-6. X firmware uses a different 37-byte layout.
     * Reject inconsistent address, motor type and non-6B checksums. */
    if (data == NULL || out == NULL || length != 33U ||
        data[0] == 0U || data[1] != 0x42U || data[2] != length || data[3] != 0x15U ||
        (data[4] != 0x19U && data[4] != 0x32U) || data[20] != data[0] ||
        data[21] != 0U || data[22] > 4U || data[32] != ZDT_TRAILER) {
        return false;
    }
    out->microsteps = data[9] == 0U ? 256U : data[9];
    out->response = data[22];
    return true;
}

/* 5.8.3: X 配置无内嵌地址/步距角，地址在首字节，步距角取 1A。
 * 固定校验、闭环、关闭角度缩放，不能将 Emm 的偏移套到 X。 */
bool zdt_parse_x_config(const uint8_t *d, uint8_t n, ZdtEmmConfig *out)
{
    if (!d || !out || n!=37U || !d[0] || d[1]!=0x42U || d[2]!=37U || d[3]!=24U ||
        d[5]!=1U || d[6]>5U || d[24]!=0U || d[25]>4U || d[26]!=0U || d[36]!=0x6BU)
        return false;
    out->microsteps = d[10] ? d[10] : 256U;
    out->response = d[25];
    return true;
}

bool zdt_normalize_x(ZdtReply *r)
{
    if (!r) return false;
    if (r->command == ZDT_SPEED) {
        if (r->magnitude>30000U) return false;
        /* 0.1 RPM 不能被截断成停稳。 */
        r->magnitude = (r->magnitude+9U)/10U;
    } else if (r->command == ZDT_POSITION) {
        uint64_t v = ((uint64_t)r->magnitude*65536U+1800U)/3600U;
        if (v>INT32_MAX) return false;
        r->magnitude = (uint32_t)v;
    }
    return true;
}

uint32_t zdt_x_angle(uint32_t pulses, uint32_t ppr)
{
    if (ppr!=3200U && ppr!=6400U) return 0;
    uint64_t v = ((uint64_t)pulses*3600U + ppr/2U)/ppr;
    return v>UINT32_MAX ? 0 : (uint32_t)v;
}

/* Sections 5.3.2, 5.3.5, 5.3.7, 5.3.10, 5.3.12, 5.3.15.
 * The last two bytes of all these commands are sync=0 and trailer. */
static bool frame_start(ZdtFrame *frame, uint8_t address, uint8_t command,
                        uint8_t length, bool valid)
{
    if (frame == NULL) {
        return false;
    }
    frame->length = 0U;
    if (!valid || address == 0U) {
        return false;
    }
    frame->data[0] = address;
    frame->data[1] = command;
    frame->data[length - 2U] = 0U;
    frame->data[length - 1U] = ZDT_TRAILER;
    frame->length = length;
    return true;
}

static void put_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)value;
}

static void put_u32(uint8_t *data, uint32_t value)
{
    put_u16(data, (uint16_t)(value >> 16));
    put_u16(data + 2, (uint16_t)value);
}

bool zdt_pack_enable(ZdtFrame *frame, uint8_t address, bool enable)
{
    if (!frame_start(frame, address, 0xF3U, 6U, true)) {
        return false;
    }
    frame->data[2] = 0xABU;
    frame->data[3] = (uint8_t)enable;
    return true;
}

bool zdt_pack_stop(ZdtFrame *frame, uint8_t address)
{
    if (!frame_start(frame, address, 0xFEU, 5U, true)) {
        return false;
    }
    frame->data[2] = 0x98U;
    return true;
}

bool zdt_pack_emm_speed(ZdtFrame *frame, uint8_t address, bool ccw,
                        uint16_t rpm, uint8_t accel_level)
{
    if (!frame_start(frame, address, 0xF6U, 8U, rpm <= 3000U)) {
        return false;
    }
    frame->data[2] = (uint8_t)ccw;
    put_u16(frame->data + 3, rpm);
    frame->data[5] = accel_level;
    return true;
}

bool zdt_pack_x_speed(ZdtFrame *frame, uint8_t address, bool ccw,
                      uint16_t deci_rpm, uint16_t accel_rpm_s)
{
    if (!frame_start(frame, address, 0xF6U, 9U, deci_rpm <= 30000U)) {
        return false;
    }
    frame->data[2] = (uint8_t)ccw;
    put_u16(frame->data + 3, accel_rpm_s);
    put_u16(frame->data + 5, deci_rpm);
    return true;
}

bool zdt_pack_emm_position(ZdtFrame *frame, uint8_t address, bool ccw,
                           uint16_t rpm, uint8_t accel_level, uint32_t pulses,
                           ZdtPositionMode mode)
{
    if (!frame_start(frame, address, 0xFDU, 13U,
                     rpm <= 3000U && (unsigned)mode <= 2U)) {
        return false;
    }
    frame->data[2] = (uint8_t)ccw;
    put_u16(frame->data + 3, rpm);
    frame->data[5] = accel_level;
    put_u32(frame->data + 6, pulses);
    frame->data[10] = (uint8_t)mode;
    return true;
}

bool zdt_pack_x_position(ZdtFrame *frame, uint8_t address, bool ccw,
                         uint16_t deci_rpm, uint16_t accel_rpm_s,
                         uint16_t decel_rpm_s, uint32_t deci_degrees,
                         ZdtPositionMode mode)
{
    if (!frame_start(frame, address, 0xFDU, 16U,
                     deci_rpm <= 30000U && (unsigned)mode <= 2U)) {
        return false;
    }
    frame->data[2] = (uint8_t)ccw;
    put_u16(frame->data + 3, accel_rpm_s);
    put_u16(frame->data + 5, decel_rpm_s);
    put_u16(frame->data + 7, deci_rpm);
    put_u32(frame->data + 9, deci_degrees);
    frame->data[13] = (uint8_t)mode;
    return true;
}

static bool valid_subframe(const ZdtFrame *frame, bool emm)
{
    const uint8_t *data = frame->data;
    uint8_t n = frame->length;
    uint8_t speed_at;
    if (n < 5U || n > sizeof(frame->data) || data[0] == 0U ||
        data[n - 2U] != 0U || data[n - 1U] != ZDT_TRAILER) {
        return false;
    }
    switch (data[1]) {
    case 0xFEU:
        return n == 5U && data[2] == 0x98U;
    case 0xF6U:
        if (n != (emm ? 8U : 9U)) return false;
        speed_at = emm ? 3U : 5U;
        break;
    case 0xFDU:
        if (n != (emm ? 13U : 16U) || data[n - 3U] > ZDT_RELATIVE_TO_CURRENT) return false;
        speed_at = emm ? 3U : 7U;
        break;
    default:
        return false;
    }
    return data[2] <= 1U &&
           (((uint32_t)data[speed_at] << 8) | data[speed_at + 1U]) <=
               (emm ? 3000U : 30000U);
}

static bool pack_batch(ZdtBatch *out, const ZdtFrame *frames, uint8_t count, bool emm)
{
    uint8_t i, j;
    uint16_t total = 5U;
    if (out == NULL) return false;
    out->length = 0U;
    if (frames == NULL || count == 0U || count > 7U) return false;
    for (i = 0U; i < count; ++i) {
        if (!valid_subframe(&frames[i], emm)) return false;
        for (j = 0U; j < i; ++j) {
            if (frames[j].data[0] == frames[i].data[0]) return false;
        }
        total += frames[i].length;
    }
    if (total > sizeof(out->data)) return false;
    /* Section 5.3.1: the big-endian length counts the entire outer frame. */
    out->data[0] = 0U;
    out->data[1] = 0xAAU;
    put_u16(out->data + 2, total);
    j = 4U;
    for (i = 0U; i < count; ++i) {
        memcpy(out->data + j, frames[i].data, frames[i].length);
        j += frames[i].length;
    }
    out->data[j] = ZDT_TRAILER;
    out->length = (uint8_t)total;
    return true;
}

bool zdt_pack_emm_batch(ZdtBatch *out, const ZdtFrame *frames, uint8_t count)
{
    return pack_batch(out, frames, count, true);
}

bool zdt_pack_x_batch(ZdtBatch *out, const ZdtFrame *frames, uint8_t count)
{
    return pack_batch(out, frames, count, false);
}
