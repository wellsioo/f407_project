#include "CY61E.h"

CY61E_Handle g_cy61e;
#if CY61E_USE_SPL
static volatile uint32_t milliseconds;
#else
static uint8_t rx_byte;
static volatile uint8_t restart_receive;
#endif

static uint32_t port_lock(void *context)
{
    uint32_t key = __get_PRIMASK();
    (void)context;
    __disable_irq();
    __DMB();
    return key;
}

static void port_unlock(void *context, uint32_t key)
{
    (void)context;
    __DMB();
    __set_PRIMASK(key);
}

uint32_t CY61E_Millis(void)
{
#if CY61E_USE_SPL
    return milliseconds;
#else
    return HAL_GetTick();
#endif
}

static uint8_t port_send(void *context, const uint8_t *bytes, uint16_t length)
{
#if CY61E_USE_SPL
    uint16_t i;
    uint32_t start = CY61E_Millis();
    (void)context;
    for (i = 0U; i < length; ++i) {
        while (USART_GetFlagStatus(CY61E_MODULE_USART, USART_FLAG_TXE) == RESET) {
            if ((uint32_t)(CY61E_Millis() - start) >= 20U) return 0U;
        }
        USART_SendData(CY61E_MODULE_USART, bytes[i]);
    }
    while (USART_GetFlagStatus(CY61E_MODULE_USART, USART_FLAG_TC) == RESET) {
        if ((uint32_t)(CY61E_Millis() - start) >= 20U) return 0U;
    }
    return 1U;
#else
    (void)context;
    return (uint8_t)(HAL_UART_Transmit(CY61E_MODULE_UART, (uint8_t *)bytes, length, 20U) == HAL_OK);
#endif
}

CY61E_Return CY61E_Init(void)
{
    CY61E_Port port;
    uint32_t key;
    port.send = port_send;
    port.lock = port_lock;
    port.unlock = port_unlock;
    port.context = 0;
#if CY61E_USE_SPL
    /* 标准库示例使用真正的 1 ms 时基；不要再调用会占用 SysTick 的 delay_init。 */
    SystemCoreClockUpdate();
    milliseconds = 0U;
    if (SysTick_Config(SystemCoreClock / 1000U) != 0U) return CY61E_TRANSPORT_ERROR;
#endif
    key = port_lock(0);
    (void)CY61E_DriverInit(&g_cy61e, &port);
#if !CY61E_USE_SPL
    restart_receive = 0U;
    if (HAL_UART_Receive_IT(CY61E_MODULE_UART, &rx_byte, 1U) != HAL_OK) {
        restart_receive = 1U;
        port_unlock(0, key);
        return CY61E_TRANSPORT_ERROR;
    }
#endif
    port_unlock(0, key);
    return CY61E_OK;
}

void CY61E_Process(void)
{
#if !CY61E_USE_SPL
    if (restart_receive) {
        uint32_t key = port_lock(0);
        /* 恢复放在主循环；ISR 只记录错误，防止中断中等待或解析。 */
        (void)HAL_UART_AbortReceive(CY61E_MODULE_UART);
        restart_receive = (uint8_t)(HAL_UART_Receive_IT(CY61E_MODULE_UART, &rx_byte, 1U) != HAL_OK);
        port_unlock(0, key);
    }
#endif
    CY61E_DriverProcess(&g_cy61e, CY61E_Millis());
}

uint8_t CY61E_GetTelemetry(CY61E_Telemetry *out)
{
    CY61E_Process();
    return CY61E_DriverGetTelemetry(&g_cy61e, out);
}

uint8_t CY61E_HasTelemetry(void)
{
    return g_cy61e.has_telemetry;
}

uint8_t CY61E_IsDataFresh(uint32_t maximum_age_ms)
{
    return (uint8_t)(g_cy61e.has_telemetry &&
        (uint32_t)(CY61E_Millis() - g_cy61e.latest_telemetry.received_ms) <= maximum_age_ms);
}

void CY61E_Delay(uint32_t delay_ms)
{
    uint32_t start = CY61E_Millis();
    while ((uint32_t)(CY61E_Millis() - start) < delay_ms) CY61E_Process();
}

/* 把命令等待封装在模块内部，main.c 无需管理状态机或再次调用等待函数。 */
static CY61E_Return execute_and_wait(CY61E_Operation operation, uint8_t parameter)
{
    CY61E_Return result = CY61E_DriverStart(&g_cy61e, operation, parameter, CY61E_Millis());
    if (result != CY61E_OK) return result;
    while (g_cy61e.operation.result == CY61E_RESULT_WAITING) CY61E_Process();
    switch (g_cy61e.operation.result) {
        case CY61E_RESULT_CONFIRMED:
        case CY61E_RESULT_RESPONSE_RECEIVED: return CY61E_OK;
        case CY61E_RESULT_TIMEOUT: return CY61E_TIMEOUT;
        case CY61E_RESULT_RX_ERROR:
        case CY61E_RESULT_TX_ERROR: return CY61E_TRANSPORT_ERROR;
        default: return CY61E_OPERATION_FAILED;
    }
}

CY61E_Return CY61E_ZeroYaw(void)
{
    return execute_and_wait(CY61E_OP_ZERO_YAW, 0U);
}

CY61E_Return CY61E_SetPowerOnCalibration(uint8_t enable)
{
    return execute_and_wait(CY61E_OP_POWER_ON_CALIBRATION, enable);
}

CY61E_Return CY61E_SetAutoAxis(void)
{
    return execute_and_wait(CY61E_OP_AUTO_AXIS, 6U);
}

CY61E_Return CY61E_StartQuickCalibration(void)
{
    return execute_and_wait(CY61E_OP_QUICK_CALIBRATION, 0U);
}

CY61E_Return CY61E_SaveSettings(void)
{
    return execute_and_wait(CY61E_OP_SAVE_SETTINGS, 0U);
}

void CY61E_GetOperationStatus(CY61E_OperationStatus *out)
{
    if (out != 0) *out = g_cy61e.operation;
}

CY61E_Return CY61E_SetTimeouts(uint32_t ack_ms, uint32_t calibration_ms)
{
    if (ack_ms == 0U || calibration_ms == 0U || ack_ms > 0x7FFFFFFFUL ||
        calibration_ms > 0x7FFFFFFFUL) return CY61E_ARGUMENT_ERROR;
    if (g_cy61e.operation.result == CY61E_RESULT_WAITING) return CY61E_BUSY;
    g_cy61e.ack_timeout_ms = ack_ms;
    g_cy61e.calibration_timeout_ms = calibration_ms;
    return CY61E_OK;
}

void CY61E_PrintTelemetry(const CY61E_Telemetry *data)
{
    printf("CY61E n=%u status=%04X G=%.3f,%.3f,%.3f A=%.3f,%.3f,%.3f E=%.2f,%.2f,%.2f T=%.2f",
        (unsigned)data->counter, (unsigned)data->status,
        data->gyro_dps[0], data->gyro_dps[1], data->gyro_dps[2],
        data->acceleration_mps2[0], data->acceleration_mps2[1], data->acceleration_mps2[2],
        data->euler_deg[0], data->euler_deg[1], data->euler_deg[2], data->temperature_c);
    if (data->quaternion_valid) {
        printf(" Q=%.4f,%.4f,%.4f,%.4f", data->quaternion_wxyz[0],
            data->quaternion_wxyz[1], data->quaternion_wxyz[2], data->quaternion_wxyz[3]);
    } else printf(" Q=NA");
    printf("\r\n");
}

#if CY61E_USE_SPL
void CY61E_Tick(void) { milliseconds++; }

void CY61E_UART_RxByteCallback(USART_TypeDef *uart, uint8_t byte)
{
    if (uart == CY61E_MODULE_USART) CY61E_DriverRxByte(&g_cy61e, byte);
}

void CY61E_UART_ErrorCallback(USART_TypeDef *uart)
{
    if (uart == CY61E_MODULE_USART) CY61E_DriverRxError(&g_cy61e);
}
#else
void CY61E_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != CY61E_MODULE_UART) return;
    CY61E_DriverRxByte(&g_cy61e, rx_byte);
    if (HAL_UART_Receive_IT(uart, &rx_byte, 1U) != HAL_OK) {
        restart_receive = 1U;
        CY61E_DriverRxError(&g_cy61e);
    }
}

void CY61E_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != CY61E_MODULE_UART) return;
    CY61E_DriverRxError(&g_cy61e);
    restart_receive = 1U;
}

int fputc(int ch, FILE *stream)
{
    uint8_t byte = (uint8_t)ch;
    (void)stream;
    return HAL_UART_Transmit(CY61E_PRINTF_UART, &byte, 1U, 20U) == HAL_OK ? ch : EOF;
}
#endif
