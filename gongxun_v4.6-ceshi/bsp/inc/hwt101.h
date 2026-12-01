#ifndef __HWT101_H__
#define __HWT101_H__

#include "stm32f4xx_hal.h"
#include "app_config.h"

typedef struct {
	float yaw_deg;
	uint32_t frame_count;
	uint32_t last_update_ms;
} HWT101_Snapshot_t;

extern volatile float yaw;    //陀螺仪的角度
float imu_pid(float hope);
void PID_Init(void);
void IMU_Start(void); /* 启动USART6 DMA，CY61E先快速校准，再按型号清零航向。 */
void USART6_IRQHandler_uaer(uint16_t size);
void IMU_OnUartError(void);
#if APP_IMU_MODEL == APP_IMU_HWT101
void Hwt101_Yaw_Res(void);
void hwt101_JiaoZun(void);
void hwt101_Get(void);
#endif
/* 保留原接口名，航向来自当前选择的模块。 */
void HWT101_GetSnapshot(HWT101_Snapshot_t *snapshot);
uint8_t HWT101_IsOnline(uint32_t timeout_ms);
#endif
