#ifndef GX_BOARD_H
#define GX_BOARD_H
#include <stdbool.h>
#include <stdint.h>

#define DEBUG_BAUD  115200U
#define IMU_BAUD    9600U   /* initial trial only */
#define ZDT_BAUD    115200U /* check drive configuration */

#define BOARD_CORE_HZ  168000000U
#define BOARD_PCLK1_HZ (BOARD_CORE_HZ / 4U)
#define BOARD_PCLK2_HZ (BOARD_CORE_HZ / 2U)

void Board_Init(void);
uint32_t Board_Millis(void);
uint32_t Board_ResetFlags(void);
void Board_ToggleLed(void);
void Board_SetLed(bool on);
/* Dual power-loss fault persistence: RTC backup registers + Flash Sector 7. */
void Board_FaultSave(const uint32_t words[4]);
bool Board_FaultLoad(uint32_t words[4]);
void Board_FaultClear(void);
/* Bit 0 = CN4 (PC13), bit 1 = CN5 (PD13), set when shorted to GND. */
uint8_t Board_ReadKeys(void);
#endif
