/**
 * @file gx_motor.c
 * @brief USART3 单一发送者。四轮逐台应答，速度批次之间保留位置轮询窗口。
 */
#include "chassis_hal.h"
#include "gx_control.h"
#include "gx_task.h"
extern UART_HandleTypeDef huart3;
static uint8_t tx[9], reply[4], used, wheel, wait_ack, stopping, moving;
static uint32_t sent, last_batch;
static float speeds[4];
static uint8_t stop_failed;

int gx_motor_busy(void) { return wheel != 0; }

static void stop_all(void) {
    wheel = GX_FRONT_LEFT;
    stopping = 1;
    wait_ack = used = stop_failed = 0;
}

static void finish_wheel(int ok) {
    wait_ack = used = 0;
    if (!ok) {
        gx_trip();
        if (!stopping) { stop_all(); return; }
        stop_failed = 1;
    }
    if (++wheel > GX_REAR_RIGHT) {
        if (stopping && stop_failed) { stop_all(); return; }
        if (stopping) moving = 0;
        wheel = stopping = 0;
        last_batch = HAL_GetTick();
    }
}

/// @brief 只接受当前地址、当前功能码的 ACK。
void gx_motor_byte(uint8_t b) {
    if (!wait_ack) return;
    reply[used++] = b;
    if (used < 4) return;
    if (reply[0] == wheel && reply[1] == tx[1] && reply[3] == 0x6b)
        finish_wheel(reply[2] == 2);
    else { memmove(reply, reply+1, 3); used = 3; }
}

/// @brief 主循环持续调用，发送缓冲区在 TX 完成前不复用。
void gx_motor_poll(uint32_t now, int bus_free) {
    int enabled = gx_task_can_drive(&gx_task) && gx_drive_enable && gx_arm_enable && gx_recipes_ready() && !gx_fault && gx_arm_state!=1 && chassis.ready && chassis.baseline &&
                  fp_ready(&field_link,now) && field_link.type == 3;
    if (moving && !enabled && !stopping) {
        if (!field_link.seen || now-field_link.last_ms >= 300 || !chassis.ready ||
            field_link.bad != 0 || field_link.link_error) gx_trip();
        stop_all();
    }
    if (wait_ack && now-sent >= 12) finish_wheel(0);
    if (!bus_free || wait_ack || huart3.gState != HAL_UART_STATE_READY) return;
    if (!wheel && enabled && now-last_batch >= 40) {
        int result = gx_velocity(&chassis,&field_link,speeds);
        if (result < 0) gx_trip();
        if (result > 0) { wheel = GX_FRONT_LEFT; moving = 1; }
        else if (moving) stop_all();
    }
    if (!wheel) return;
    if (stopping) {
        uint8_t stop[] = {wheel,0xfe,0x98,0,0x6b};
        memcpy(tx,stop,sizeof stop);
    } else {
        if (!ch_speed(wheel,speeds[wheel-GX_FRONT_LEFT],100,tx)) { gx_trip(); stop_all(); return; }
        tx[7] = 0;  /* 独立生效，避免广播触发总线上其他设备。 */
    }
    if (HAL_UART_Transmit_IT(&huart3,tx,stopping ? 5 : 9) != HAL_OK) {
        finish_wheel(0);
        return;
    }
    sent = now;
    wait_ack = 1;
}
