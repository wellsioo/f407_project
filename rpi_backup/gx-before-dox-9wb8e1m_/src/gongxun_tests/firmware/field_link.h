#pragma once
#include <stdint.h>
#include <string.h>
/* Single foreground owner. Use an RX ring between ISR and foreground. */
typedef struct {
 uint8_t buf[14],used,valid,seen;
 uint16_t seq,x,y;
 uint32_t last_ms,bad;
} FieldLink;
static inline uint16_t fp_crc(const uint8_t *p,unsigned n){
 uint16_t c=65535;
 while(n--){c^=(uint16_t)*p++<<8;
  for(int i=0;i<8;i++) c=(uint16_t)((c<<1)^((c&32768)?0x1021:0));
 }return c;
}
static inline uint16_t fp_get(const uint8_t*p){return p[0]|((uint16_t)p[1]<<8);}
static inline void fp_put(uint8_t*p,uint16_t v){p[0]=v;p[1]=v>>8;}
static inline void fp_pose(uint8_t *p,uint16_t seq,int16_t x,int16_t y,uint16_t angle,uint8_t fixed){
 p[0]='F';p[1]='P';p[2]=1;fp_put(p+3,seq);fp_put(p+5,x);fp_put(p+7,y);fp_put(p+9,angle);
 p[11]=fixed&&angle<36000&&x>=0&&y>=0&&x<=2400&&y<=2400;
 fp_put(p+12,fp_crc(p,12));
}
static inline void fp_feed(FieldLink *f,uint8_t b,uint32_t ms){
 uint8_t *p=f->buf;p[f->used++]=b;
 if(f->used<14)return;
 if(p[0]!='F'||p[1]!='P'||p[2]!=2||fp_crc(p,12)!=fp_get(p+12)){
  f->valid=0;f->bad++;memmove(p,p+1,13);f->used=13;return;
 }
 f->used=0;
 uint16_t seq=fp_get(p+3);
 if(f->seen && f->seq==seq)return;
 f->seen=1;f->seq=seq;f->last_ms=ms;f->x=fp_get(p+5);f->y=fp_get(p+7);
 f->valid=(p[11]==1 && f->x<=2400 && f->y<=2400);
}
static inline int fp_ready(const FieldLink *f,uint32_t ms){
 return f->valid && (uint32_t)(ms-f->last_ms)<300;
}
/* Optional JY901S UART angle frame 0x55 0x53, yaw in centidegrees.
   Apply mounting sign and zero before calling fp_pose. */
static inline int fp_yaw(const uint8_t b[11],int32_t *yaw){
 uint8_t sum=0;for(int i=0;i<10;i++)sum+=b[i];
 if(sum!=b[10]||b[0]!=0x55||b[1]!=0x53)return 0;
 *yaw=(int16_t)fp_get(b+6)*18000L/32768L;return 1;
}
