
/**
 * @file
 * @brief 经 UART3 轮询电机位置，经 UART4 接收 JY901S 航向。
 */
/* Receive IT on USART3 / UART4. USART2 belongs to field_hal.c */
#include "chassis_hal.h"
#include "field_link.h"
#include <string.h>
#include <math.h>

extern UART_HandleTypeDef huart3, huart4;
void Field_Poll(int16_t, int16_t, uint16_t, uint8_t);
Chassis chassis;
uint32_t missing[4];

/// @brief 中断写入、前台读取的字节环形队列。
typedef struct {
    uint8_t data[256], byte;
    volatile uint8_t in, out, fault;
} Rx;

static Rx motor, imu;
static uint8_t pos[8], jy[11], np, nj, id = 1, waiting, mask, started, req[3];
static uint32_t sent, slot;

/**
 * @brief 选择接收队列。
 *
 * @param[in]  h  串口句柄
 *
 * @return 不支持的句柄返回空指针
 */
static Rx *which(UART_HandleTypeDef *h) {
    return h == &huart3 ? &motor : h == &huart4 ? &imu : NULL;
}

/**
 * @brief 记录故障供前台恢复。
 *
 * @param[in]  h  出错串口
 */
void Drive_Error(UART_HandleTypeDef *h) {
    Rx *q = which(h);
    if (q)
        q->fault = 1;
}

/**
 * @brief 启动单字节中断接收。
 *
 * @param[in]      h  串口
 * @param[in,out]  q  接收队列
 */
static void listen(UART_HandleTypeDef *h, Rx *q) {
    if (HAL_UART_Receive_IT(h, &q->byte, 1) != HAL_OK)
        q->fault = 1;
}

/**
 * @brief 将接收到的字节入队并继续监听。
 *
 * @param[in]  h  串口句柄
 */
void Drive_Rx(UART_HandleTypeDef *h) {
    Rx *q = which(h);
    if (!q)
        return;
    uint8_t next = q->in + 1;
    if (next == q->out)
        q->fault = 1;
    else {
        q->data[q->in] = q->byte;
        __DMB();
        q->in = next;
    }
    listen(h, q);
}

/**
 * @brief 弹出一个字节。
 *
 * @param[in,out]  q  接收队列
 * @param[out]     b  输出字节
 *
 * @return 有数据返回非零
 */
static int take(Rx *q, uint8_t *b) {
    if (q->out == q->in)
        return 0;
    __DMB();
    *b = q->data[q->out];
    q->out++;
    return 1;
}

/**
 * @brief 恢复故障串口。
 *
 * @param[in]      h  串口
 * @param[in,out]  q  接收队列
 */
static void recover(UART_HandleTypeDef *h, Rx *q) {
    HAL_UART_AbortReceive(h);
    q->out = q->in;
    q->fault = 0;
    listen(h, q);
}

/**
 * @brief 设置初始定位。
 *
 * @param[in]  g        机械参数
 * @param[in]  x        场地 X，mm
 * @param[in]  y        场地 Y，mm
 * @param[in]  heading  航向，度
 *
 * @return 成功返回 1
 */
int Drive_Home(Geometry g, float x, float y, float heading) {
    mask = waiting = np = nj = 0;
    id = 1;
    motor.out = motor.in;
    imu.out = imu.in;
    return ch_home(&chassis, g, x, y, heading);
}

/**
 * @brief 切换轮询地址。
 *
 * @param[in]  t     当前毫秒
 * @param[in]  good  本次应答有效标志
 */
static void advance(uint32_t t, int good) {
    if (good)
        mask |= 1u << (id - 1);
    else
        missing[id - 1]++;
    if (id == 4) {
        if (mask == 15)
            ch_step(&chassis, t);
        mask = 0;
        id = 1;
    } else
        id++;
    np = waiting = 0;
    slot = t + 2;
}

/// @brief 前台处理电机和陀螺仪反馈，更新定位状态。
void Drive_Poll(void) {
    uint32_t t = HAL_GetTick();
    uint8_t b;
    if (!started) {
        listen(&huart3, &motor);
        listen(&huart4, &imu);
        started = 1;
        slot = t;
    }
    if (motor.fault || imu.fault) {
        chassis.ready = 0;
        chassis.errors++;
        np = nj = mask = waiting = 0;
        id = 1;
        slot = t + 30;
        if (motor.fault)
            recover(&huart3, &motor);
        if (imu.fault)
            recover(&huart4, &imu);
    }
    ch_valid(&chassis, t);
    while (take(&imu, &b)) {
        jy[nj++] = b;
        if (nj == 11) {
            int32_t angle;
            if (fp_yaw(jy, &angle)) {
                ch_imu(&chassis, angle, t);
                nj = 0;
            } else {
                memmove(jy, jy + 1, 10);
                nj = 10;
            }
        }
    }
    if (waiting && t - sent >= 15)
        advance(t, 0);
    while (take(&motor, &b)) {
        if (!waiting)
            continue;
        pos[np++] = b;
        if (np == 8) {
            if (ch_position(pos, id, &chassis.raw[id - 1]))
                advance(t, 1);
            else {
                memmove(pos, pos + 1, 7);
                np = 7;
            }
        }
    }
    if (!waiting && (int32_t)(t - slot) >= 0 && huart3.gState == HAL_UART_STATE_READY) {
        req[0] = id;
        req[1] = 0x36;
        req[2] = 0x6b;
        if (HAL_UART_Transmit_IT(&huart3, req, 3) == HAL_OK) {
            sent = t;
            waiting = 1;
        }
    }
    int h = (int)lroundf(chassis.heading * 100);
    Field_Poll((int16_t)lroundf(chassis.x), (int16_t)lroundf(chassis.y),
               (uint16_t)((h + 36000) % 36000), ch_valid(&chassis, t));
}
