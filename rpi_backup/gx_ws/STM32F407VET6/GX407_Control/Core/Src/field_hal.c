/** @file
 * @brief U12 上位机链路。PD5 发送，PD6 接收。该接口使用 FP 帧，禁止混入调试文本。
 */
/* USART2 on PD5/PD6. CubeMX circular RX DMA required. Call in foreground every 1-5 ms. */
#include "main.h"
#include "gx_control.h"
static uint8_t feedback[14], report;
extern UART_HandleTypeDef huart2;
static uint8_t rx[512],tx[14];
static uint16_t cursor,seq;
static uint32_t next_try,last_tx,last_poll;
static uint8_t started;
static volatile uint8_t fault;
FieldLink field_link;
/**
 * @brief 仅标记 USART2 故障，DMA 恢复留给主循环。
 * @param[in] h 触发错误中断的串口
 */
void Field_Error(UART_HandleTypeDef *h){if(h==&huart2)fault=1;}
/**
 * @brief 从循环 DMA 消费航点，发送当前位姿。由 Drive_Poll 调用，主循环无需重复调用。
 * @param[in] x 场地 X 坐标，mm
 * @param[in] y 场地 Y 坐标，mm
 * @param[in] heading 顺时针航向，百分之一度，范围 0 至 35999
 * @param[in] localized 非零表示当前定位可用
 */
void Field_Poll(int16_t x,int16_t y,uint16_t heading,uint8_t localized){
 UART_HandleTypeDef *h=&huart2;
 uint32_t t=HAL_GetTick();
 if(!h->hdmarx || h->hdmarx->Init.Mode!=DMA_CIRCULAR){field_link.valid=0;return;}
 /* 115200 8N1 下 512 字节约 44 ms 填满。轮询超过 35 ms 时放弃旧帧并重新同步。 */
 if(fault || (started && (t-last_poll>35 || !(h->Instance->CR3 & USART_CR3_DMAR) ||
       !(h->hdmarx->Instance->CR & DMA_SxCR_EN)))){
   field_link.link_error=1;field_link.valid=0;field_link.used=0;started=0;fault=0;
   HAL_UART_AbortReceive(h);next_try=t+100;
 }
 last_poll=t;
 if(!started){
   if((int32_t)(t-next_try)<0)return;
   cursor=0;next_try=t+100;
   if(HAL_UART_Receive_DMA(h,rx,sizeof rx)!=HAL_OK){fault=1;return;}
   started=1;
 }
 uint16_t head=(sizeof rx-__HAL_DMA_GET_COUNTER(h->hdmarx))%sizeof rx;
 while(cursor!=head){fp_feed(&field_link,rx[cursor],t);cursor=(cursor+1)%sizeof rx;}
 if(!localized || !fp_ready(&field_link,t))field_link.valid=0;
 if(report && h->gState==HAL_UART_STATE_READY){
   fp_pose(feedback,seq,gx_arm_step,gx_arm_state,0,0);
   feedback[2]=5;
   feedback[11]=(gx_drive_enable?1:0)|(gx_arm_enable && gx_recipes_ready()?2:0)|(gx_fault?4:0)|
                (gx_motor_busy()?8:0);
   fp_put(feedback+12,fp_crc(feedback,12));
   if(HAL_UART_Transmit_IT(h,feedback,14)==HAL_OK)report=0;
 }
 if(t-last_tx>=50 && h->gState==HAL_UART_STATE_READY){
   fp_pose(tx,seq,x,y,heading,localized);
   if(HAL_UART_Transmit_IT(h,tx,sizeof tx)==HAL_OK){seq++;last_tx=t;report=1;}
 }
}
