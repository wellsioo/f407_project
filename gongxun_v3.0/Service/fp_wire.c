#include "fp_wire.h"
#include <string.h>

/* CRC-16/CCITT-FALSE，覆盖 FP 两字节、帧类型、四个 16 位字段和标志。 */
uint16_t FpWire_Crc(const uint8_t *p, unsigned length)
{
    uint16_t crc = 0xFFFFU;
    while (length--) {
        unsigned bit;
        crc ^= (uint16_t)((uint16_t)*p++ << 8);
        for (bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    return crc;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

void FpWire_Encode(const FpFrame *f, uint8_t out[FP_WIRE_SIZE])
{
    out[0] = 'F';
    out[1] = 'P';
    out[2] = f->type;
    put16(out + 3, f->seq);
    put16(out + 5, f->a);
    put16(out + 7, f->b);
    put16(out + 9, f->c);
    out[11] = f->flags;
    put16(out + 12, FpWire_Crc(out, 12));
}

bool FpWire_Feed(FpParser *p, uint8_t byte, FpFrame *out)
{
    uint8_t *b = p->bytes;
    b[p->used++] = byte;
    if (p->used < FP_WIRE_SIZE) return false;
    if (b[0] != 'F' || b[1] != 'P' || b[2] < 1U || b[2] > 5U ||
        get16(b + 12) != FpWire_Crc(b, 12)) {
        /* 噪声、少字节或插入字节时保留所有潜在的下一帧起点。 */
        memmove(b, b + 1, FP_WIRE_SIZE - 1U);
        --p->used;
        return false;
    }
    p->used = 0;
    out->type = b[2];
    out->seq = get16(b + 3);
    out->a = get16(b + 5);
    out->b = get16(b + 7);
    out->c = get16(b + 9);
    out->flags = b[11];
    return true;
}
