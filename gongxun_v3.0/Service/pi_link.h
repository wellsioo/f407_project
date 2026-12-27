#ifndef GX_PI_LINK_H
#define GX_PI_LINK_H
#include "race.h"

/* UART5 / U10，只传结果，不转发终端指令。线格式见 Docs/树莓派联调.md。 */
#define PI_LINE_SIZE 320U
uint16_t PiLink_Crc(const char *text);
bool PiLink_Open(uint32_t baud, uint32_t now);
/* 仅限单件加工调试。与 U10 互斥，复用 WATCH 的校验和帧龄检查。 */
void PiLink_OpenPc(void);
void PiLink_PcLine(const char *line, uint32_t now);
void PiLink_Poll(uint32_t now);
bool PiLink_Alive(uint32_t now);
bool PiLink_Request(const Race *r, uint32_t now);
bool PiLink_Probe(const RaceOrder *order, int32_t zone, uint32_t now);
void PiLink_SendFault(const Race *r, uint8_t fault_id);
bool PiLink_Reply(RaceReply *out);
void PiLink_Cancel(void);
#endif
