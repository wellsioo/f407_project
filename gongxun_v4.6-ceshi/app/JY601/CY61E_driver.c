#include "CY61E_driver.h"
#include <string.h>

CY61E_Return CY61E_DriverInit(CY61E_Handle *device, const CY61E_Port *port)
{
    if (device == 0 || port == 0 || port->send == 0 ||
        port->lock == 0 || port->unlock == 0) return CY61E_ARGUMENT_ERROR;
    memset(device, 0, sizeof(*device));
    device->port = *port;
    device->ack_timeout_ms = CY61E_ACK_TIMEOUT_MS;
    device->calibration_timeout_ms = CY61E_CAL_TIMEOUT_MS;
    device->initialized = 1U;
    return CY61E_OK;
}

void CY61E_DriverRxByte(CY61E_Handle *device, uint8_t byte)
{
    uint16_t next;
    if (!device->initialized) return;
    next = (uint16_t)((device->rx_head + 1U) % CY61E_RX_CAPACITY);
    if (next == device->rx_tail) {
        device->rx_overflows++;
        device->rx_gap = 1U;
        return;
    }
    device->rx[device->rx_head] = byte;
    device->rx_head = next;
}

void CY61E_DriverRxError(CY61E_Handle *device)
{
    if (!device->initialized) return;
    device->uart_errors++;
    device->rx_gap = 1U;
}

static void handle_frame(CY61E_Handle *device, const CY61E_Frame *frame,
                         uint32_t now_ms)
{
    CY61E_OperationStatus *op = &device->operation;
    if (frame->type == CY61E_FRAME_TELEMETRY) {
        uint16_t state;
        if (!CY61E_DecodeTelemetry(frame->bytes, frame->length, &device->latest_telemetry)) return;
        device->latest_telemetry.received_ms = now_ms;
        device->telemetry_frame_count++;
        device->has_telemetry = 1U;
        device->new_telemetry = 1U;
        if (op->operation != CY61E_OP_QUICK_CALIBRATION ||
            op->result != CY61E_RESULT_WAITING) return;
        state = (uint16_t)(device->latest_telemetry.status & 0x000FU);
        if (state == 7U) op->saw_calibrating = 1U;
        /* 必须观察到本次进入校准；旧 0x000B、刚发命令后的 0x0003 均不作结果。 */
        if (op->saw_calibrating && state == 11U) op->result = CY61E_RESULT_CONFIRMED;
        if (op->saw_calibrating && state == 3U) op->result = CY61E_RESULT_CALIBRATION_FAILED;
    } else if (frame->type == CY61E_FRAME_CONTROL) {
        device->control_frame_count++;
        memcpy(device->latest_control, frame->bytes, 8U);
        if (op->result != CY61E_RESULT_WAITING || frame->bytes[1] != op->command) return;
        /* 串口回显请求不能视作设备应答。 */
        {
            uint8_t request[8];
            uint8_t params[4] = {0U, 0U, 0U, 0U};
            params[0] = op->parameter;
            CY61E_BuildCommand(op->command, params, request);
            if (memcmp(request, frame->bytes, 8U) == 0) return;
        }
        memcpy(op->response, frame->bytes, 8U);
        op->response_valid = 1U;
        if (op->operation == CY61E_OP_POWER_ON_CALIBRATION ||
            op->operation == CY61E_OP_AUTO_AXIS) {
            op->result = CY61E_RESULT_RESPONSE_RECEIVED;
        } else if (frame->bytes[2] == 0U && frame->bytes[3] == 2U &&
                   frame->bytes[4] == 0U && frame->bytes[5] == 0U) {
            /* CRC 已校验；仅匹配文档明确的 1B/1C/1E 固定成功应答。 */
            op->result = CY61E_RESULT_CONFIRMED;
        }
    }
}

void CY61E_DriverProcess(CY61E_Handle *device, uint32_t now_ms)
{
    uint16_t budget = CY61E_RX_CAPACITY;
    CY61E_Frame frame;
    uint32_t key;
    uint8_t byte, present, gap;
    if (!device->initialized) return;
    /* 超时基于经过时间，支持毫秒计数器回绕，不依赖收到多少帧。 */
    if (device->operation.result == CY61E_RESULT_WAITING &&
        (uint32_t)(now_ms - device->operation.started_ms) >= device->operation.timeout_ms) {
        device->operation.result = CY61E_RESULT_TIMEOUT;
    }
    while (budget-- != 0U) {
        key = device->port.lock(device->port.context);
        gap = device->rx_gap;
        if (gap) {
            device->rx_tail = device->rx_head;
            device->rx_gap = 0U;
        }
        present = (uint8_t)(device->rx_tail != device->rx_head);
        byte = 0U;
        if (present) {
            byte = device->rx[device->rx_tail];
            device->rx_tail = (uint16_t)((device->rx_tail + 1U) % CY61E_RX_CAPACITY);
        }
        device->port.unlock(device->port.context, key);
        if (gap) {
            device->parser.used = 0U;
            if (device->operation.result == CY61E_RESULT_WAITING)
                device->operation.result = CY61E_RESULT_RX_ERROR;
        }
        if (!present) break;
        device->last_byte_ms = now_ms;
        CY61E_StreamPush(&device->parser, byte);
        while (CY61E_StreamNext(&device->parser, &frame, 0U)) handle_frame(device, &frame, now_ms);
    }
    if ((uint32_t)(now_ms - device->last_byte_ms) >= CY61E_STREAM_IDLE_MS) {
        while (CY61E_StreamNext(&device->parser, &frame, 1U)) handle_frame(device, &frame, now_ms);
    }
}

uint8_t CY61E_DriverGetTelemetry(CY61E_Handle *device, CY61E_Telemetry *out)
{
    if (out == 0 || !device->new_telemetry) return 0U;
    /* 解析和读取均在主循环，中断仅写环形缓冲，结构体复制不会被半帧更新打断。 */
    *out = device->latest_telemetry;
    device->new_telemetry = 0U;
    return 1U;
}

CY61E_Return CY61E_DriverStart(CY61E_Handle *device, CY61E_Operation operation,
                              uint8_t parameter, uint32_t now_ms)
{
    uint8_t command, params[4] = {0U, 0U, 0U, 0U}, frame[8];
    uint32_t key;
    if (!device->initialized) return CY61E_ARGUMENT_ERROR;
    if (device->operation.result == CY61E_RESULT_WAITING) return CY61E_BUSY;
    switch (operation) {
        case CY61E_OP_ZERO_YAW: command = 0x1EU; parameter = 0U; break;
        case CY61E_OP_POWER_ON_CALIBRATION:
            if (parameter > 1U) return CY61E_ARGUMENT_ERROR;
            command = 0x23U; break;
        case CY61E_OP_AUTO_AXIS: command = 0x20U; parameter = 6U; break;
        case CY61E_OP_QUICK_CALIBRATION: command = 0x1CU; parameter = 0U; break;
        case CY61E_OP_SAVE_SETTINGS: command = 0x1BU; parameter = 0U; break;
        default: return CY61E_ARGUMENT_ERROR;
    }
    /* 丢弃请求前积压字节及半帧，防止其应答/校准状态被关联到新操作。 */
    key = device->port.lock(device->port.context);
    device->rx_tail = device->rx_head;
    device->rx_gap = 0U;
    device->port.unlock(device->port.context, key);
    device->parser.used = 0U;
    memset(&device->operation, 0, sizeof(device->operation));
    device->operation.operation = operation;
    device->operation.command = command;
    device->operation.parameter = parameter;
    device->operation.started_ms = now_ms;
    device->operation.timeout_ms = (operation == CY61E_OP_QUICK_CALIBRATION) ?
        device->calibration_timeout_ms : device->ack_timeout_ms;
    device->operation.result = CY61E_RESULT_WAITING;
    params[0] = parameter;
    CY61E_BuildCommand(command, params, frame);
    if (!device->port.send(device->port.context, frame, 8U)) {
        device->operation.result = CY61E_RESULT_TX_ERROR;
        return CY61E_TRANSPORT_ERROR;
    }
    return CY61E_OK;
}
