#ifndef CY61E_DRIVER_H
#define CY61E_DRIVER_H

#include "CY61E_protocol.h"

#ifndef CY61E_RX_CAPACITY
#define CY61E_RX_CAPACITY 2048U
#endif
#ifndef CY61E_ACK_TIMEOUT_MS
#define CY61E_ACK_TIMEOUT_MS 1000UL
#endif
#ifndef CY61E_CAL_TIMEOUT_MS
#define CY61E_CAL_TIMEOUT_MS 10000UL
#endif
#ifndef CY61E_STREAM_IDLE_MS
#define CY61E_STREAM_IDLE_MS 100UL
#endif
#ifndef CY61E_DATA_TIMEOUT_MS
#define CY61E_DATA_TIMEOUT_MS 1000UL
#endif

typedef enum {
    CY61E_OK = 0, CY61E_BUSY, CY61E_ARGUMENT_ERROR, CY61E_TRANSPORT_ERROR,
    CY61E_TIMEOUT, CY61E_OPERATION_FAILED
} CY61E_Return;

typedef enum {
    CY61E_OP_NONE = 0, CY61E_OP_ZERO_YAW, CY61E_OP_POWER_ON_CALIBRATION,
    CY61E_OP_AUTO_AXIS, CY61E_OP_QUICK_CALIBRATION, CY61E_OP_SAVE_SETTINGS
} CY61E_Operation;

typedef enum {
    CY61E_RESULT_IDLE = 0,
    CY61E_RESULT_WAITING,          /* 已发送，仍等待结果 */
    CY61E_RESULT_CONFIRMED,        /* 明确成功应答或本次校准状态变化 */
    CY61E_RESULT_RESPONSE_RECEIVED,/* 配置命令仅确认收到 CRC 有效的同命令应答 */
    CY61E_RESULT_CALIBRATION_FAILED,
    CY61E_RESULT_TIMEOUT,
    CY61E_RESULT_TX_ERROR,
    CY61E_RESULT_RX_ERROR
} CY61E_Result;

typedef struct {
    CY61E_Operation operation;
    CY61E_Result result;
    uint8_t command;
    uint8_t parameter;
    uint8_t response_valid;
    uint8_t response[8];
    uint8_t saw_calibrating;
    uint32_t started_ms;
    uint32_t timeout_ms;
} CY61E_OperationStatus;

/* 临界区回调保存/恢复 PRIMASK，不可无条件重新打开中断。 */
typedef uint32_t (*CY61E_LockFn)(void *context);
typedef void (*CY61E_UnlockFn)(void *context, uint32_t key);
typedef uint8_t (*CY61E_SendFn)(void *context, const uint8_t *bytes, uint16_t length);

typedef struct {
    CY61E_SendFn send;
    CY61E_LockFn lock;
    CY61E_UnlockFn unlock;
    void *context;
} CY61E_Port;

typedef struct {
    CY61E_Port port;
    CY61E_Stream parser;
    volatile uint8_t rx[CY61E_RX_CAPACITY];
    volatile uint16_t rx_head;
    volatile uint16_t rx_tail;
    volatile uint8_t rx_gap;
    volatile uint32_t rx_overflows;
    volatile uint32_t uart_errors;
    CY61E_Telemetry latest_telemetry;
    CY61E_OperationStatus operation;
    uint32_t telemetry_frame_count;
    uint32_t control_frame_count;
    uint32_t last_byte_ms;
    uint32_t ack_timeout_ms;
    uint32_t calibration_timeout_ms;
    uint8_t latest_control[8];
    uint8_t has_telemetry;
    uint8_t new_telemetry;
    uint8_t initialized;
} CY61E_Handle;

CY61E_Return CY61E_DriverInit(CY61E_Handle *device, const CY61E_Port *port);
/* 以下两个入口只从接收中断调用，不解析、不打印、不发送命令。 */
void CY61E_DriverRxByte(CY61E_Handle *device, uint8_t byte);
void CY61E_DriverRxError(CY61E_Handle *device);
/* 主循环频繁调用；同一设备所有非 ISR 接口必须在同一线程调用。 */
void CY61E_DriverProcess(CY61E_Handle *device, uint32_t now_ms);
uint8_t CY61E_DriverGetTelemetry(CY61E_Handle *device, CY61E_Telemetry *out);
CY61E_Return CY61E_DriverStart(CY61E_Handle *device, CY61E_Operation operation,
                              uint8_t parameter, uint32_t now_ms);

#endif
