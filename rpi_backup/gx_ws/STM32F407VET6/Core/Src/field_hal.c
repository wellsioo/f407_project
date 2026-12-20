/* USART2 on PD5/PD6. CubeMX circular RX DMA required. Call in foreground every 1-5 ms. */
#include "main.h"
#include "field_link.h"
extern UART_HandleTypeDef huart2;
static uint8_t rx[512],tx[14];
static uint16_t cursor,seq;
static uint32_t next_try,last_tx,last_poll;
static uint8_t started;
static volatile uint8_t fault;
FieldLink field_link;
void Field_Error(UART_HandleTypeDef *h){if(h==&huart2)fault=1;}
void Field_Poll(int16_t x,int16_t y,uint16_t heading,uint8_t localized){
 UART_HandleTypeDef *h=&huart2;
 uint32_t t=HAL_GetTick();
 if(!h->hdmarx || h->hdmarx->Init.Mode!=DMA_CIRCULAR){field_link.valid=0;return;}
 if(fault || (started && (t-last_poll>35 || !(h->Instance->CR3 & USART_CR3_DMAR) ||
       !(h->hdmarx->Instance->CR & DMA_SxCR_EN)))){
   field_link.valid=0;field_link.used=0;started=0;fault=0;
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
 if(t-last_tx>=50 && h->gState==HAL_UART_STATE_READY){
   fp_pose(tx,seq,x,y,heading,localized);
   if(HAL_UART_Transmit_IT(h,tx,sizeof tx)==HAL_OK){seq++;last_tx=t;}
 }
}
