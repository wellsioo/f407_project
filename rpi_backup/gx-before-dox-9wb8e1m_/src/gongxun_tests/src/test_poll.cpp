extern "C" {

#include "chassis_hal.h"
#include <assert.h>
#include <stdio.h>
UART_HandleTypeDef huart3,huart4;
static uint32_t tick;
static uint8_t valid,id,skip;
uint32_t HAL_GetTick(void){return tick;}
int HAL_UART_Receive_IT(UART_HandleTypeDef*h,uint8_t*p,int n){h->rx=p;return 0;}
int HAL_UART_AbortReceive(UART_HandleTypeDef*h){return 0;}
int HAL_UART_Transmit_IT(UART_HandleTypeDef*h,uint8_t*b,int n){
 assert(h==&huart3 && n==3 && b[1]==0x36 && b[2]==0x6b && b[0]>=1 && b[0]<=4);
 id=b[0];return 0;
}
void Field_Poll(int16_t x,int16_t y,uint16_t a,uint8_t v){valid=v;}
static void feed(UART_HandleTypeDef*h,uint8_t*b,int n){
 for(int i=0;i<n;i++){*h->rx=b[i];Drive_Rx(h);}
}
static void run(int count){
 while(count--){
  if(tick%10==1){uint8_t b[11]={0x55,0x53,0,0,0,0,0,0,0,0,0xa8};feed(&huart4,b,11);}
  if(id && id!=skip){uint8_t b[]={0xaa,id,0x36,0,0,0,0,0,0x6b};feed(&huart3,b,9);id=0;}
  Drive_Poll();tick++;
 }
}
}
int main(){
 Geometry g=BENCH_GEOMETRY;
 run(40);assert(!valid);
 Drive_Home(g,600,600,0);run(60);assert(valid);
 skip=3;run(250);assert(!valid && missing[2]);
 skip=0;run(100);assert(!valid);
 Drive_Home(g,600,600,0);run(60);assert(valid);
 Drive_Error(&huart3);run(2);assert(!valid);
 puts("PASS: 4 IDs, read-only TX, noisy RX, missing ID3, relocalization, UART fault");
}
