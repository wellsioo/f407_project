
/**
 * @file
 * @brief 模拟串口接收、掉线及重新定位，不访问真实电机。
 */
extern "C" {

#include "chassis_hal.h"
#include <assert.h>
#include <stdio.h>
UART_HandleTypeDef huart3, huart4;
static uint32_t tick;
static uint8_t valid, id, skip;

/**
 * @brief 读取模拟时钟。
 *
 * @return 毫秒计数
 */
uint32_t HAL_GetTick(void) {
    return tick;
}

/**
 * @brief 登记接收地址。
 *
 * @param[in,out]  h  模拟串口
 * @param[in]      p  接收缓冲
 * @param[in]      n  模拟长度
 *
 * @return 固定成功
 */
int HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, int n) {
    h->rx = p;
    return 0;
}

/**
 * @brief 模拟取消接收。
 *
 * @param[in]  h  模拟串口
 *
 * @return 固定成功
 */
int HAL_UART_AbortReceive(UART_HandleTypeDef *h) {
    return 0;
}

/**
 * @brief 断言只发送四个地址的位置查询。
 *
 * @param[in]  h  模拟串口
 * @param[in]  b  请求字节
 * @param[in]  n  长度
 *
 * @return 校验通过时返回零
 */
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h, uint8_t *b, int n) {
    assert(h == &huart3 && n == 3 && b[1] == 0x36 && b[2] == 0x6b && b[0] >= 1 && b[0] <= 4);
    id = b[0];
    return 0;
}

/**
 * @brief 记录定位状态。
 *
 * @param[in]  x  横坐标
 * @param[in]  y  纵坐标
 * @param[in]  a  航向
 * @param[in]  v  有效位
 */
void Field_Poll(int16_t x, int16_t y, uint16_t a, uint8_t v) {
    valid = v;
}

/**
 * @brief 模拟逐字节接收中断。
 *
 * @param[in,out]  h  串口
 * @param[in]      b  输入数据
 * @param[in]      n  长度
 */
static void feed(UART_HandleTypeDef *h, uint8_t *b, int n) {
    for (int i = 0; i < n; i++) {
        *h->rx = b[i];
        Drive_Rx(h);
    }
}

/**
 * @brief 注入模拟陀螺仪和电机反馈。
 *
 * @param[in]  count  模拟毫秒数
 */
static void run(int count) {
    while (count--) {
        if (tick % 10 == 1) {
            uint8_t b[11] = {0x55, 0x53, 0, 0, 0, 0, 0, 0, 0, 0, 0xa8};
            feed(&huart4, b, 11);
        }
        if (id && id != skip) {
            uint8_t b[] = {0xaa, id, 0x36, 0, 0, 0, 0, 0, 0x6b};
            feed(&huart3, b, 9);
            id = 0;
        }
        Drive_Poll();
        tick++;
    }
}
}

/**
 * @brief 验证三号电机掉线后必须重新定位。
 *
 * @return 成功返回零
 */
int main() {
    Geometry g = BENCH_GEOMETRY;
    run(40);
    assert(!valid);
    Drive_Home(g, 600, 600, 0);
    run(60);
    assert(valid);
    skip = 3;
    run(250);
    assert(!valid && missing[2]);
    skip = 0;
    run(100);
    assert(!valid);
    Drive_Home(g, 600, 600, 0);
    run(60);
    assert(valid);
    Drive_Error(&huart3);
    run(2);
    assert(!valid);
    puts("PASS: 4 IDs, read-only TX, noisy RX, missing ID3, relocalization, UART fault");
}
