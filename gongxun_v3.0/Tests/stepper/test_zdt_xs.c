#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "zdt_xs.h"

static void feed(ZdtBus *bus, const uint8_t *data, size_t count, uint32_t now_ms)
{
    size_t i;
    for (i = 0U; i < count; i++) {
        zdt_feed(bus, data[i], now_ms);
    }
}

static void test_queries(void)
{
    ZdtBus bus;
    uint8_t tx[3];
    static const uint8_t flags[] = {0x01, 0x3A, 0x83, 0x6B}; /* Manual p75 */
    static const uint8_t home[] = {0x01, 0x3B, 0x03, 0x6B};  /* Manual p64 */
    static const uint8_t version[] = {1, 0x1F, 0x00, 0xC8, 0x03, 0x14, 0x6B};
    static const uint8_t voltage[] = {2, 0x24, 0x2E, 0xE0, 0x6B};
    static const uint8_t speed[] = {1, 0x35, 1, 0x01, 0xF4, 0x6B};
    static const uint8_t position[] = {7, 0x36, 1, 0xFF, 0x6B, 0x00, 0x09, 0x6B};
    static const uint8_t encoder[] = {255, 0x31, 0xE2, 0x6B, 0x6B};
    static const uint8_t options[] = {2, 0x1A, 0x06, 0x6B};
    static const uint8_t heartbeat[] = {3, 0x16, 0, 0, 1, 0xF4, 0x6B};
    static const uint8_t both[] = {1, 0x3C, 0x03, 0x83, 0x6B};
    zdt_init(&bus);
    assert(bus.state == ZDT_IDLE);
    assert(!zdt_begin(&bus, 0, ZDT_VERSION, 1, 50, tx));
    assert(!zdt_begin(&bus, 1, 0xF3, 1, 50, tx));
    assert(!zdt_begin(&bus, 1, 0xFD, 1, 50, tx));
    assert(!zdt_begin(&bus, 1, ZDT_VERSION, 1, 0, tx));
    assert(zdt_begin(&bus, 1, ZDT_FLAGS, 1, 50, tx));
    assert(!zdt_begin(&bus, 2, ZDT_VERSION, 2, 50, tx));
    assert(tx[0] == 1 && tx[1] == 0x3A && tx[2] == 0x6B);
    feed(&bus, flags, sizeof(flags), 4);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 0x83);
    assert(zdt_begin(&bus, 1, ZDT_HOME_FLAGS, 5, 50, tx));
    feed(&bus, home, sizeof(home), 6);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 3);
    assert(zdt_begin(&bus, 1, ZDT_VERSION, 7, 50, tx));
    feed(&bus, version, sizeof(version), 8);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 0x00C80314UL);
    assert(zdt_begin(&bus, 2, ZDT_VOLTAGE, 9, 50, tx));
    feed(&bus, voltage, sizeof(voltage), 10);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 12000);
    assert(zdt_begin(&bus, 1, ZDT_SPEED, 11, 50, tx));
    feed(&bus, speed, sizeof(speed), 12);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 500 && bus.reply.negative);
    assert(zdt_begin(&bus, 7, ZDT_POSITION, 13, 50, tx));
    feed(&bus, position, 5, 14);
    assert(bus.state == ZDT_WAITING); /* 0x6B inside a measurement */
    feed(&bus, position + 5, 3, 15);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 0xFF6B0009UL);
    assert(bus.reply.negative && bus.reply.address == 7);
    assert(zdt_begin(&bus, 255, ZDT_ENCODER, 16, 50, tx));
    feed(&bus, encoder, 4, 17);
    assert(bus.state == ZDT_WAITING); /* Looks like a short error reply */
    zdt_feed(&bus, encoder[4], 18);
    assert(bus.state == ZDT_READY && !bus.reply.negative && bus.reply.magnitude == 0xE26BU);
    assert(zdt_begin(&bus, 2, ZDT_OPTIONS, 19, 50, tx));
    assert(!memcmp(tx, options, 2) && tx[2] == 0x6B);
    feed(&bus, options, sizeof(options), 20);
    assert(bus.state == ZDT_WAITING);
    zdt_poll(&bus, 22);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 0x06U);
    assert(zdt_begin(&bus, 2, ZDT_OPTIONS, 23, 50, tx));
    feed(&bus, (const uint8_t[]){2,0x1a,0x01,0x06}, 4, 24);
    assert(bus.state == ZDT_WAITING);
    zdt_feed(&bus, 0x6b, 25);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 0x0106U);
    assert(zdt_begin(&bus, 5, ZDT_OPTIONS, 26, 50, tx));
    feed(&bus, (const uint8_t[]){5,0x1a,0x04,0x06,0x6b}, 5, 27);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 0x0406U);
    assert(zdt_begin(&bus, 3, ZDT_HEARTBEAT, 21, 50, tx));
    assert(!memcmp(tx, heartbeat, 2) && tx[2] == 0x6B);
    feed(&bus, heartbeat, sizeof(heartbeat), 22);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 500U);
    assert(zdt_begin(&bus, 1, ZDT_BOTH_FLAGS, 23, 50, tx));
    assert(!memcmp(tx, both, 2) && tx[2] == 0x6B);
    feed(&bus, both, sizeof(both), 24);
    assert(bus.state == ZDT_READY && bus.reply.magnitude == 0x0383U);
}

static void test_faults(void)
{
    ZdtBus bus;
    uint8_t tx[3];
    static const uint8_t bad_addr[] = {0x02, 0x3A, 1, 0x6B};
    static const uint8_t bad_cmd[] = {0x01, 0x3B, 1, 0x6B};
    static const uint8_t bad_sign[] = {1, 0x35, 2, 0, 0, 0x6B};
    static const uint8_t bad_tail[] = {1, 0x24, 0, 0, 0};
    static const uint8_t error[] = {1, 0x24, 0xEE, 0x6B};
    static const uint8_t short_error[] = {1, 0x3A, 0xE2, 0x6B};
    static const uint8_t late[] = {1, 0x24, 0x2E, 0xE0, 0x6B};
    zdt_init(&bus);
    assert(zdt_begin(&bus, 1, ZDT_FLAGS, 0, 50, tx));
    feed(&bus, bad_addr, sizeof(bad_addr), 5);
    assert(bus.state == ZDT_REJECTED);
    assert(zdt_begin(&bus, 1, ZDT_FLAGS, 6, 50, tx));
    feed(&bus, bad_cmd, sizeof(bad_cmd), 7);
    assert(bus.state == ZDT_REJECTED);
    assert(zdt_begin(&bus, 1, ZDT_SPEED, 8, 50, tx));
    feed(&bus, bad_sign, sizeof(bad_sign), 9);
    assert(bus.state == ZDT_REJECTED);
    assert(zdt_begin(&bus, 1, ZDT_VOLTAGE, 10, 50, tx));
    feed(&bus, bad_tail, sizeof(bad_tail), 11);
    assert(bus.state == ZDT_REJECTED);
    assert(zdt_begin(&bus, 1, ZDT_VOLTAGE, 12, 50, tx));
    feed(&bus, error, sizeof(error), 13);
    zdt_poll(&bus, 62);
    assert(bus.state == ZDT_REJECTED);
    assert(zdt_begin(&bus, 1, ZDT_FLAGS, 63, 50, tx));
    feed(&bus, short_error, sizeof(short_error), 64);
    assert(bus.state == ZDT_REJECTED);
    assert(zdt_begin(&bus, 1, ZDT_VOLTAGE, 0xFFFFFFF0U, 20, tx));
    feed(&bus, late, 4, 3);
    assert(bus.state == ZDT_WAITING);
    zdt_feed(&bus, late[4], 4);
    assert(bus.state == ZDT_TIMEOUT);
    assert(zdt_begin(&bus, 1, ZDT_VOLTAGE, 5, 20, tx));
    zdt_cancel(&bus);
    feed(&bus, late, sizeof(late), 6);
    assert(bus.state == ZDT_IDLE);
}

static void test_emm_config(void)
{
    /* X42S manual p109, 01 42 6C 6B response. */
    uint8_t data[] = {
        0x01,0x42,0x21,0x15,0x19,0x02,0x02,0x02,0x00,0x10,0x01,
        0x00,0x04,0xB0,0x0B,0x80,0x0F,0xA0,0x05,0x07,0x01,0x00,
        0x01,0x01,0x00,0x08,0x08,0x98,0x07,0xD0,0x00,0x08,0x6B
    };
    static const uint8_t invalid[][2] = {
        {0,0}, {1,0x43}, {2,0x25}, {3,0x18}, {4,0}, {20,2},
        {21,1}, {22,5}, {32,0}
    };
    ZdtEmmConfig config;
    size_t i;
    assert(zdt_parse_emm_config(data, sizeof(data), &config));
    assert(config.microsteps == 16 && config.response == 1);
    assert(!zdt_parse_emm_config(NULL, sizeof(data), &config));
    assert(!zdt_parse_emm_config(data, sizeof(data), NULL));
    assert(!zdt_parse_emm_config(data, 32, &config));
    assert(!zdt_parse_emm_config(data, 37, &config));
    for (i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        uint8_t index = invalid[i][0];
        uint8_t saved = data[index];
        data[index] = invalid[i][1];
        assert(!zdt_parse_emm_config(data, sizeof(data), &config));
        assert(config.microsteps == 16 && config.response == 1);
        data[index] = saved;
    }
    data[4] = 0x32;
    data[9] = 0;
    data[22] = 4;
    assert(zdt_parse_emm_config(data, sizeof(data), &config));
    assert(config.microsteps == 256 && config.response == 4);
    data[9] = 255;
    data[22] = 0;
    assert(zdt_parse_emm_config(data, sizeof(data), &config));
    assert(config.microsteps == 255 && config.response == 0);
}

static void test_builders(void)
{
    ZdtFrame f;
    /* Explicit example frames from manual pp. 51, 54, 58 and 61. */
    static const uint8_t en[] = {1, 0xF3, 0xAB, 1, 0, 0x6B};
    static const uint8_t stop[] = {1, 0xFE, 0x98, 0, 0x6B};
    static const uint8_t emm_vel[] = {1, 0xF6, 1, 5, 0xDC, 10, 0, 0x6B};
    static const uint8_t emm_pos[] = {1, 0xFD, 1, 5, 0xDC, 0, 0, 0, 0x7D, 0, 0, 0, 0x6B};
    /* X mode vectors use sections 5.3.5 and 5.3.10 field layouts. */
    static const uint8_t x_vel[] = {1, 0xF6, 1, 3, 0xE8, 0x4E, 0x20, 0, 0x6B};
    static const uint8_t x_pos[] = {1, 0xFD, 1, 1, 0xFF, 1, 0xFA, 0x27, 0x10,
                                    0, 0, 0x8C, 0xA0, 2, 0, 0x6B};
    assert(zdt_pack_enable(&f, 1, true));
    assert(f.length == sizeof(en) && !memcmp(f.data, en, sizeof(en)));
    assert(zdt_pack_stop(&f, 1));
    assert(f.length == sizeof(stop) && !memcmp(f.data, stop, sizeof(stop)));
    assert(zdt_pack_emm_speed(&f, 1, true, 1500, 10));
    assert(f.length == sizeof(emm_vel) && !memcmp(f.data, emm_vel, sizeof(emm_vel)));
    assert(zdt_pack_emm_position(&f, 1, true, 1500, 0, 32000, ZDT_RELATIVE_TO_TARGET));
    assert(f.length == sizeof(emm_pos) && !memcmp(f.data, emm_pos, sizeof(emm_pos)));
    assert(zdt_pack_x_speed(&f, 1, true, 20000, 1000));
    assert(f.length == sizeof(x_vel) && !memcmp(f.data, x_vel, sizeof(x_vel)));
    assert(zdt_pack_x_position(&f, 1, true, 10000, 511, 506, 36000, ZDT_RELATIVE_TO_CURRENT));
    assert(f.length == sizeof(x_pos) && !memcmp(f.data, x_pos, sizeof(x_pos)));
    assert(!zdt_pack_enable(&f, 0, true) && f.length == 0);
    assert(!zdt_pack_emm_speed(&f, 1, false, 3001, 1));
    assert(!zdt_pack_x_speed(&f, 1, false, 30001, 1));
    assert(!zdt_pack_x_position(&f, 1, false, 0, 0, 0, 0, (ZdtPositionMode)3));
}

static void test_batch_vectors(void)
{
    ZdtBatch batch;
    ZdtFrame frames[7];
    uint8_t i;
    static const uint8_t mixed[] = {
        0, 0xAA, 0, 0x59,
        1, 0xF6, 0, 0, 100, 0, 250, 0, 0x6B,
        2, 0xF6, 1, 0, 100, 0, 250, 0, 0x6B,
        3, 0xF6, 0, 0, 100, 0, 250, 0, 0x6B,
        4, 0xF6, 1, 0, 100, 0, 250, 0, 0x6B,
        5, 0xFD, 0, 0, 100, 0, 200, 0, 250, 0, 0, 3, 0x84, 1, 0, 0x6B,
        6, 0xFD, 0, 0, 100, 0, 200, 0, 250, 0, 0, 3, 0x84, 1, 0, 0x6B,
        7, 0xFD, 0, 0, 100, 0, 200, 0, 250, 0, 0, 3, 0x84, 1, 0, 0x6B,
        0x6B
    };
    static const uint8_t stop[] = {
        0, 0xAA, 0, 0x19, 1, 0xFE, 0x98, 0, 0x6B, 2, 0xFE, 0x98, 0, 0x6B,
        3, 0xFE, 0x98, 0, 0x6B, 4, 0xFE, 0x98, 0, 0x6B, 0x6B
    };
    for (i = 0U; i < 4U; ++i) {
        assert(zdt_pack_x_speed(&frames[i], i + 1U, (i & 1U) != 0U, 250, 100));
    }
    assert(zdt_pack_x_batch(&batch, frames, 4));
    assert(batch.length == 41 && batch.data[3] == 41 && batch.data[40] == 0x6B);
    assert(!memcmp(batch.data, mixed, 3) && !memcmp(batch.data + 4, mixed + 4, 36));
    for (i = 4U; i < 7U; ++i) {
        assert(zdt_pack_x_position(&frames[i], i + 1U, false, 250, 100, 200,
                                   900, ZDT_ABSOLUTE));
    }
    assert(zdt_pack_x_batch(&batch, frames, 7));
    assert(batch.length == sizeof(mixed) && !memcmp(batch.data, mixed, sizeof(mixed)));
    for (i = 0U; i < 4U; ++i) assert(zdt_pack_stop(&frames[i], i + 1U));
    assert(zdt_pack_x_batch(&batch, frames, 4));
    assert(batch.length == sizeof(stop) && !memcmp(batch.data, stop, sizeof(stop)));
    for (i = 0U; i < 7U; ++i) {
        assert(zdt_pack_x_position(&frames[i], 255U - i, true, 30000, 65535, 65535,
                                   0x6B6B6B6BUL, ZDT_RELATIVE_TO_CURRENT));
    }
    assert(zdt_pack_x_batch(&batch, frames, 7));
    assert(batch.length == 117 && batch.data[3] == 117 && sizeof(batch.data) == 119);
    assert(batch.data[116] == 0x6B);
}

static void test_emm_batch(void)
{
    /* Emm_V5_MMCL_Vel_Control and Emm_V5_MMCL_Pos_Control (HAL examples). */
    static const uint8_t mixed[] = {
        0, 0xAA, 0, 0x4C,
        1, 0xF6, 0, 0, 25, 100, 0, 0x6B,
        2, 0xF6, 1, 0, 25, 100, 0, 0x6B,
        3, 0xF6, 0, 0, 25, 100, 0, 0x6B,
        4, 0xF6, 1, 0, 25, 100, 0, 0x6B,
        5, 0xFD, 0, 3, 0xE8, 200, 0, 0, 0x0C, 0x80, 1, 0, 0x6B,
        6, 0xFD, 0, 3, 0xE8, 200, 0, 0, 0x0C, 0x80, 1, 0, 0x6B,
        7, 0xFD, 0, 3, 0xE8, 200, 0, 0, 0x0C, 0x80, 1, 0, 0x6B,
        0x6B
    };
    ZdtFrame f[7];
    ZdtBatch batch;
    uint8_t i;
    for (i = 0U; i < 4U; ++i) {
        assert(zdt_pack_emm_speed(&f[i], i + 1U, (i & 1U) != 0U, 25, 100));
    }
    assert(zdt_pack_emm_batch(&batch, f, 4));
    assert(batch.length == 37 && batch.data[3] == 37 && batch.data[36] == 0x6B);
    assert(!memcmp(batch.data, mixed, 3) && !memcmp(batch.data + 4, mixed + 4, 32));
    for (i = 4U; i < 7U; ++i) {
        assert(zdt_pack_emm_position(&f[i], i + 1U, false, 1000, 200, 3200, ZDT_ABSOLUTE));
    }
    assert(zdt_pack_emm_batch(&batch, f, 7));
    assert(batch.length == 76 && sizeof(mixed) == 76 && !memcmp(batch.data, mixed, 76));
    f[6].data[10] = 3;
    assert(!zdt_pack_emm_batch(&batch, f, 7) && !batch.length);
    f[6].data[10] = 2;
    f[6].data[11] = 1;
    assert(!zdt_pack_emm_batch(&batch, f, 7));
    assert(zdt_pack_stop(&f[6], 7));
    assert(zdt_pack_emm_batch(&batch, f, 7) && batch.length == 68);
    assert(zdt_pack_x_position(&f[6], 7, true, 500, 100, 100, 900, ZDT_ABSOLUTE));
    assert(!zdt_pack_emm_batch(&batch, f, 7));
    assert(zdt_pack_x_speed(&f[6], 7, true, 25, 100));
    assert(!zdt_pack_emm_batch(&batch, f, 7));
    assert(zdt_pack_emm_speed(&f[6], 7, true, 3000, 255));
    assert(zdt_pack_emm_batch(&batch, f, 7));
    f[6].data[4]++;
    assert(!zdt_pack_emm_batch(&batch, f, 7));
    assert(zdt_pack_stop(&f[6], 1));
    assert(!zdt_pack_emm_batch(&batch, f, 7) && !batch.length);
}

static void test_bad_batch(void)
{
    ZdtBatch batch;
    ZdtFrame f[2];
    assert(zdt_pack_stop(&f[0], 1));
    assert(zdt_pack_x_batch(&batch, f, 1) && batch.length == 10);
    assert(!zdt_pack_x_batch(NULL, f, 1));
    assert(!zdt_pack_x_batch(&batch, NULL, 1) && batch.length == 0);
    assert(!zdt_pack_x_batch(&batch, f, 0));
    assert(!zdt_pack_x_batch(&batch, f, 8));
    f[1] = f[0];
    assert(!zdt_pack_x_batch(&batch, f, 2));
    f[0].data[0] = 0;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    f[0].data[0] = 1;
    f[0].data[2] = 0;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    f[0].length = 255;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    f[0].length = 0;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    assert(zdt_pack_enable(&f[0], 1, true));
    assert(!zdt_pack_x_batch(&batch, f, 1));
    assert(zdt_pack_emm_speed(&f[0], 1, true, 30, 2));
    assert(!zdt_pack_x_batch(&batch, f, 1));
    assert(zdt_pack_emm_position(&f[0], 1, true, 30, 2, 10, ZDT_ABSOLUTE));
    assert(!zdt_pack_x_batch(&batch, f, 1));
    assert(zdt_pack_x_speed(&f[0], 1, false, 30000, 5));
    f[0].data[6]++;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    assert(zdt_pack_x_position(&f[0], 1, true, 30000, 10, 10, 50, ZDT_ABSOLUTE));
    f[0].data[8]++;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    f[0].data[8]--;
    f[0].data[2] = 2;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    f[0].data[2] = 0;
    f[0].data[13] = 3;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    f[0].data[13] = 0;
    f[0].data[14] = 1;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    f[0].data[14] = 0;
    f[0].data[15] = 0;
    assert(!zdt_pack_x_batch(&batch, f, 1));
    assert(batch.length == 0);
}

static void test_x_units(void)
{
    /* 厂商第 105 页 37 字节样例 */
    uint8_t raw[]={1,0x42,0x25,0x18,0,1,1,2,2,0,0x10,1,0,0,4,0xb0,0xb,0x80,0xb,
        0xb8,3,0xe8,5,7,0,1,0,1,0,8,8,0x98,7,0xd0,0,8,0x6b};
    ZdtEmmConfig c;
    assert(zdt_parse_x_config(raw,sizeof(raw),&c) && c.microsteps==16 && c.response==1);
    assert(!zdt_parse_emm_config(raw,sizeof(raw),&c) && !zdt_parse_x_config(raw,33,&c));
    raw[26]=1;
    assert(!zdt_parse_x_config(raw,sizeof(raw),&c));
    ZdtReply r={.command=ZDT_SPEED,.magnitude=1,.negative=true};
    assert(zdt_normalize_x(&r) && r.magnitude==1 && r.negative);
    r.command=ZDT_POSITION; r.magnitude=3600;
    assert(zdt_normalize_x(&r) && r.magnitude==65536 && r.negative);
    r.magnitude=UINT32_MAX;
    assert(!zdt_normalize_x(&r));
    assert(zdt_x_angle(3200,3200)==3600 && zdt_x_angle(3200,6400)==1800);
    puts("PASS X config, malformed replies, signed position, nonzero speed and scale");
}

int main(void)
{
    test_x_units();
    test_queries();
    test_faults();
    test_emm_config();
    test_builders();
    test_batch_vectors();
    test_emm_batch();
    test_bad_batch();
    puts("ZDT XS protocol tests passed");
    return 0;
}
