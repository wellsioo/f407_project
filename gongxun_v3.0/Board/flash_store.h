#ifndef GX_FLASH_STORE_H
#define GX_FLASH_STORE_H
#include <stdint.h>
#include <stdbool.h>

/* F407VE 512 KiB，应用链接到前 128 KiB。此接口绝不访问应用所在扇区。 */
enum { PROFILE_SECTOR_A = 5, PROFILE_SECTOR_B = 6, LOG_SECTOR = 7 };
#define STORE_WORDS 32768U

const volatile uint32_t *FlashStore_Data(unsigned sector);
bool FlashStore_Program(unsigned sector, unsigned offset, const uint32_t *data, unsigned count);
bool FlashStore_Erase(unsigned sector);
#endif
