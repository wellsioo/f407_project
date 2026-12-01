#ifndef CY61E_H
#define CY61E_H

#include "CY61E_driver.h"
#include "CY61E_port.h"
#include <stdio.h>

extern CY61E_Handle g_cy61e;

/** 功能：初始化驱动并启动接收；先初始化模块串口和调试串口。不会发送配置命令。 */
CY61E_Return CY61E_Init(void);
/** 功能：接收解析、串口恢复和操作超时检查；主循环必须持续调用。 */
void CY61E_Process(void);
/** 功能：自动处理接收并复制最新完整新帧；有新数据返回 1，无新数据返回 0。 */
uint8_t CY61E_GetTelemetry(CY61E_Telemetry *out);
/** 功能：是否曾经收到过有效数据；不代表数据仍然新鲜。 */
uint8_t CY61E_HasTelemetry(void);
/** 功能：是否在指定毫秒内收到过有效数据，0 表示未收到或数据已过期。 */
uint8_t CY61E_IsDataFresh(uint32_t maximum_age_ms);
/** 功能：获取主机毫秒计数；仅用于时间间隔，不是绝对时刻。 */
uint32_t CY61E_Millis(void);
/** 功能：延时并持续处理接收，单位 ms；启动等待及标准库主循环可直接使用。 */
void CY61E_Delay(uint32_t milliseconds);
/* 以下命令均在内部等待应答/超时，可以直接按顺序调用；只在主循环线程使用。
 * CY61E_OK：配置命令收到匹配应答，其他命令明确成功。
 * CY61E_TIMEOUT：超时；CY61E_OPERATION_FAILED：校准失败；其他返回值见驱动头。
 * 不自动重试。需要异步操作时使用底层 CY61E_DriverStart + CY61E_Process。
 */
/** 功能：清零模块 Yaw，等待明确成功应答。 */
CY61E_Return CY61E_ZeroYaw(void);
/** 功能：设置上电自动校准；enable 仅允许 0/1，保存需另外调用。 */
CY61E_Return CY61E_SetPowerOnCalibration(uint8_t enable);
/** 功能：安装方向设为 auto（参数 6），保存需另外调用。 */
CY61E_Return CY61E_SetAutoAxis(void);
/** 功能：快速静态零偏校准，内部持续接收直至成功/失败/超时；执行时保持静止。 */
CY61E_Return CY61E_StartQuickCalibration(void);
/** 功能：保存模块设置到 Flash；只执行一次保存命令，不自动重启或重试。 */
CY61E_Return CY61E_SaveSettings(void);
/** 功能：复制操作类型、等待/确认/超时状态及原始应答；同一主循环调用。 */
void CY61E_GetOperationStatus(CY61E_OperationStatus *out);
/** 功能：设置应答/校准超时，单位 ms；空闲时调用，参数范围 1..0x7FFFFFFF。 */
CY61E_Return CY61E_SetTimeouts(uint32_t ack_ms, uint32_t calibration_ms);
/** 功能：输出一帧全部物理量；建议最多 10 Hz 调用，不在中断中打印。 */
void CY61E_PrintTelemetry(const CY61E_Telemetry *data);

#if CY61E_USE_SPL
void CY61E_Tick(void); /* 从标准库 SysTick_Handler 调用，每毫秒一次 */
void CY61E_UART_RxByteCallback(USART_TypeDef *uart, uint8_t byte);
void CY61E_UART_ErrorCallback(USART_TypeDef *uart);
#else
void CY61E_UART_RxCpltCallback(UART_HandleTypeDef *uart);
void CY61E_UART_ErrorCallback(UART_HandleTypeDef *uart);
#endif

#endif
