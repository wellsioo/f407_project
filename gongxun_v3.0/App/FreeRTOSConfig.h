#ifndef GX_FREERTOS_CONFIG_H
#define GX_FREERTOS_CONFIG_H
#include <stdint.h>
extern uint32_t SystemCoreClock;
void Kernel_Fatal(const char *file, uint32_t line);

#define configCPU_CLOCK_HZ                      SystemCoreClock
#define configTICK_RATE_HZ                      1000U
#define configUSE_PREEMPTION                    1
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_TICKLESS_IDLE                 0
#define configMAX_PRIORITIES                    7
#define configMINIMAL_STACK_SIZE                160U
#define configMAX_TASK_NAME_LEN                 12
#define configUSE_16_BIT_TICKS                  0
#define configUSE_TIMERS                        0
#define configUSE_CO_ROUTINES                   0
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        0
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configPRIO_BITS                         4
#define configKERNEL_INTERRUPT_PRIORITY         (15 << 4)
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    (5 << 4)
#define INCLUDE_vTaskSuspend                    1
#define configUSE_TASK_NOTIFICATIONS            1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define configASSERT(x) do { if (!(x)) Kernel_Fatal(__FILE__, __LINE__); } while (0)
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
#define xPortSysTickHandler                     SysTick_Handler
#endif
