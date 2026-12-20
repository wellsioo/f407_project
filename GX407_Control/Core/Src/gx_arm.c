/**
 * @file gx_arm.c
 * @brief 单板机械臂。与底盘共用 USART3，仅在轮询间隙发送。
 */
#include "gx_control.h"
#include "gx_task.h"
#include "gx_robot.h"
#include "chassis_hal.h"
#include "gx_recipes.h"
#include <stdlib.h>

extern UART_HandleTypeDef huart3;
uint16_t gx_arm_step;
uint8_t gx_arm_state;  /* 0 空闲，1 执行中，2 完成，3 失败 */
volatile uint8_t gx_axis_homed;  /* 人工核实驱动坐标零点后按位标记 ID5 回转、ID6 升降、ID7 伸缩 */
static const GxRecipe *recipe;
static GxTask pending;
static uint8_t point, tx[12], rx[8], used, expected, stable, axis;
static uint32_t sent, started, delay_until, last_query;
typedef enum { IDLE, START, WAIT_MOVE, QUERY, WAIT_POS, DWELL, STOP, WAIT_STOP } ArmPhase;
static ArmPhase phase;

static int point_valid(const GxPoint *p) {
    GxRange r;
    if (p->kind==1) {
        if (p->channel<GX_ARM_YAW || p->channel>GX_ARM_REACH || !p->speed || p->speed>300 ||
            !(gx_axis_homed & (1u<<(p->channel-GX_ARM_YAW)))) return 0;
        r=axis_limits[p->channel-GX_ARM_YAW];
    } else if (p->kind==2) {
        if (p->channel == GX_RADAR_CHANNEL || !p->channel || p->channel>4 || p->target<500 || p->target>2500 ||
            p->dwell<100 || p->dwell>5000) return 0;
        r=pwm_limits[p->channel-1];
    } else return 0;
    return r.low<r.high && p->target>=r.low && p->target<=r.high;
}

/// @brief 确保两圈所有槽位、允许的环位组合均有且仅有一条轨迹。
int gx_recipes_ready(void) {
#if !GX_USE_CALIBRATION
    if (!gx_profile_ready) return 0;
#endif
    uint8_t covered[7][2][4][4]={0};
    for (unsigned i=0; i<sizeof recipes/sizeof recipes[0]; ++i) {
        const GxRecipe *r=&recipes[i];
        if (!r->op) continue;
        if (r->op>6 || !r->count || r->count>20 || r->lap<1 || r->lap>2 ||
            r->slot>3 || r->ring>3 || covered[r->op][r->lap-1][r->slot][r->ring]++) return 0;
        for (int j=0;j<r->count;++j) if (!point_valid(&r->points[j])) return 0;
    }
    for (int lap=0;lap<2;++lap) {
        if (!covered[6][lap][0][0]) return 0;
        for (int slot=1;slot<=3;++slot) {
            if (!covered[1][lap][slot][0]) return 0;
            for (int ring=1;ring<=3;++ring)
                if (!covered[2][lap][slot][ring] || !covered[3][lap][slot][ring] ||
                    !covered[4+lap][lap][slot][ring]) return 0;
        }
    }
    return 1;
}

static void fail(void) {
    gx_trip();
    gx_arm_state=3;
    phase=axis ? STOP : IDLE;
    expected=used=0;
}

static void next_point(void) {
    axis=0;
    if (++point==recipe->count) {
        phase=IDLE;
        gx_task = pending;
        gx_arm_state=2;
    } else phase=START;
}

int gx_arm_busy(void) { return expected || phase==STOP; }

/// @brief 位置命令被接受后，还要连续三次读到实际角度在目标附近。
void gx_arm_byte(uint8_t b) {
    if (!expected) return;
    rx[used++]=b;
    if (used<expected) return;
    if (rx[0]!=axis || rx[1]!=tx[1] || rx[expected-1]!=0x6b) {
        memmove(rx,rx+1,--used);
        return;
    }
    expected=used=0;
    if (phase==WAIT_STOP) {
        if (rx[2]==2) { axis=0; phase=IDLE; }
        else phase=STOP;
    } else if (phase==WAIT_MOVE) {
        if (rx[2]!=2) { fail(); return; }
        phase=QUERY;
        last_query=HAL_GetTick();
    } else if (phase==WAIT_POS) {
        int64_t actual;
        if (!ch_position(rx,axis,&actual)) { fail(); return; }
        stable=llabs(actual-recipe->points[point].target)<=5 ? stable+1 : 0;
        if (stable>=3) next_point();
        else phase=QUERY;
    }
}

static void send_frame(int len,int answer,ArmPhase state) {
    if (HAL_UART_Transmit_IT(&huart3,tx,len)!=HAL_OK) { fail(); return; }
    expected=answer;
    used=0;
    sent=HAL_GetTick();
    phase=state;
}

/// @brief 只在电机总线空闲时发送，动作失联时请求当前轴立即停止。
void gx_arm_poll(const FieldLink *f,int allowed,int free_bus) {
    uint32_t now=HAL_GetTick();
    if (expected && now-sent>=15) fail();
    if (gx_arm_state==1 && (!allowed || f->x!=gx_arm_step ||
        f->y!=(recipe->slot+256*recipe->ring) || f->angle!=(recipe->op+256*recipe->lap)
        || now-started>=20000)) fail();
    if (expected || !free_bus || huart3.gState!=HAL_UART_STATE_READY) return;
    if (phase==STOP) {
        uint8_t stop[]={axis,0xfe,0x98,0,0x6b};
        memcpy(tx,stop,5);
        send_frame(5,4,WAIT_STOP);
        return;
    }
    if (!allowed || gx_arm_state==3 || gx_fault) return;
    if (!gx_recipes_ready()) { fail(); return; }
    if (phase==IDLE) {
        if (f->x<=gx_arm_step) return;
        if (!gx_task_preview(&gx_task, f->x, f->y, f->angle, &pending)) {
            fail();
            return;
        }
        gx_arm_step=f->x;
        recipe=NULL;
        for (unsigned i=0;i<sizeof recipes/sizeof recipes[0];++i) {
            const GxRecipe *r=&recipes[i];
            if (r->op && r->op+256*r->lap==f->angle && r->slot+256*r->ring==f->y) {
                if (recipe) { fail(); return; }
                recipe=r;
            }
        }
        if (!recipe || !recipe->count || recipe->count>20) { fail(); return; }
        for (int i=0;i<recipe->count;++i)
            if (!point_valid(&recipe->points[i])) { fail(); return; }
        gx_arm_state=1;
        started=now;
        point=0;
        phase=START;
    }
    const GxPoint *p=&recipe->points[point];
    if (!point_valid(p)) { fail(); return; }
    if (phase==DWELL) {
        if ((int32_t)(now-delay_until)>=0) next_point();
    } else if (phase==QUERY && now-last_query>=25) {
        tx[0]=axis; tx[1]=0x36; tx[2]=0x6b;
        last_query=now;
        send_frame(3,8,WAIT_POS);
    } else if (phase==START && p->kind==2) {
        if (!gx_pwm(p->channel,p->target)) { fail(); return; }
        phase=DWELL;
        delay_until=now+p->dwell;
    } else if (phase==START) {
        axis=p->channel;
        stable=0;
        uint32_t a=(uint32_t)llabs((long long)p->target);
        uint8_t move[]={axis,0xfb,p->target<0,p->speed>>8,p->speed,
                        a>>24,a>>16,a>>8,a,1,0,0x6b};
        memcpy(tx,move,12);
        send_frame(12,4,WAIT_MOVE);
    }
}
