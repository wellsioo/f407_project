#ifndef GX_FP_WIRE_H
#define GX_FP_WIRE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FP_WIRE_SIZE 14U

/* 对应 gx_control/src/core.hpp 与 executor.hpp。结构体只存字段，不能直接发送。 */
typedef struct {
    uint16_t seq, a, b, c;
    uint8_t type, flags;
} FpFrame;

/* 每个串口各用一份，首次使用和串口重开时清零。 */
typedef struct {
    uint8_t bytes[FP_WIRE_SIZE];
    uint8_t used;
} FpParser;

uint16_t FpWire_Crc(const uint8_t *p, unsigned length);
void FpWire_Encode(const FpFrame *f, uint8_t out[FP_WIRE_SIZE]);
/* 仅完整且有效时写入 out。序号和动作去重交给会话处理。 */
bool FpWire_Feed(FpParser *p, uint8_t byte, FpFrame *out);

#ifdef __cplusplus
}
#endif

#endif
