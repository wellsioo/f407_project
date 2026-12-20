/** @file test_robot.c
 *  @brief 只供主机模拟。所有点位、速度、方向及地址均为虚构测试数据。
 */
#include <assert.h>
#include <stdio.h>
#include "chassis_hal.h"
#include "gx_control.h"
#include "gx_recipes.h"
#include "gx_robot.h"
#include "gx_task.h"

UART_HandleTypeDef huart3;
static uint32_t now;
static uint8_t frame[12], pos[9][5];
static int pulses, moves;
uint32_t HAL_GetTick(void) { return now; }
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h, uint8_t *b, uint16_t n) {
    assert(h == &huart3 && n <= 12 && !frame[0]);
    memcpy(frame,b,n);
    return HAL_OK;
}
int gx_pwm(uint8_t id, uint16_t us) {
    assert((id==1 || id==2) && us>=1000 && us<=2000);
    pulses++;
    return 1;
}
static void reply(void) {
    unsigned id=frame[0];
    if (!id) return;
    assert(id>=5 && id<=7);
    if (frame[1]==0xfb) {
        pos[id][0]=frame[2];
        memcpy(pos[id]+1,frame+5,4);
        gx_arm_byte(id); gx_arm_byte(0xfb); gx_arm_byte(2); gx_arm_byte(0x6b);
        moves++;
    } else {
        assert(frame[1]==0x36);
        gx_arm_byte(id); gx_arm_byte(0x36);
        for (int j=0;j<5;j++) gx_arm_byte(pos[id][j]);
        gx_arm_byte(0x6b);
    }
    frame[0]=0;
}

int main(void) {
    GxRobot m = {
        .verified=1, .lift={6,1,200,0,-50000,50000}, .yaw={5,-1,200,0,-6000,6000},
        .reach={7,1,200,0,0,6000}, .lift_mm_per_rev=10, .yaw_ratio=3, .reach_ratio=1,
        .clear_mm=100, .gripper={1,1000,2000,150}, .tray={2,1000,2000,150},
        .radar_channel=3, .open_us=1100, .close_us=1800, .slot_us={1100,1500,1900},
        .raw={25,30,10}
    };
    for(int i=0;i<3;i++) {
        m.slot[i]=(GxPose){35,0,0};
        m.process[i]=(GxPose){10,10*i,30};
        m.store[i]=(GxPose){10,10*i,40};
        m.stack[i]=(GxPose){70,10*i,40};
    }
    assert(gx_measured.yaw.id==5 && gx_measured.lift.id==6 && gx_measured.reach.id==7);
    assert(!gx_robot_init(&gx_measured) && !gx_recipes_ready());
    GxRobot bad=m; bad.reach.id=6; assert(!gx_robot_init(&bad));
    bad=m; bad.yaw.id=6; bad.lift.id=5; assert(!gx_robot_init(&bad));
    bad=m; bad.reach.id=8; assert(!gx_robot_init(&bad));
    bad=m; bad.radar_channel=2; assert(!gx_robot_init(&bad));
    bad=m; bad.raw.reach_mm=101; assert(!gx_robot_init(&bad));
    bad=m; bad.stack[1].lift_mm=5; assert(!gx_robot_init(&bad));
    assert(gx_robot_init(&m) && !gx_recipes_ready());
    gx_axis_homed=7;
    assert(gx_recipes_ready());
    assert(recipes[1].points[0].channel==6 && recipes[1].points[1].channel==7);
    assert(recipes[1].points[3].channel==5 && recipes[1].points[4].channel==7);
    assert(recipes[1].points[3].target==-900 && recipes[1].points[4].target==573);
    FieldLink f={0};
    unsigned id, location, op, count=0;
    while(scanf("%u %u %u",&id,&location,&op)==3) {
        GxTask rejected;
        assert(!gx_task_preview(&gx_task,id+1,location,op,&rejected));
        assert(!gx_task_preview(&gx_task,id,location,op^256,&rejected));
        if(id==10) assert(!gx_task_preview(&gx_task,id,location+256,op,&rejected));
        uint8_t b[14];
        fp_pose(b,id,id,location,op,1);
        b[2]=4; b[11]=1; fp_put(b+12,fp_crc(b,12));
        for(int j=0;j<14;j++) fp_feed(&f,b[j],now);
        assert(f.valid && f.type==4);
        do {
            gx_arm_poll(&f,1,1);
            reply(); now+=5;
            assert(!gx_fault);
        } while(gx_arm_state==1);
        assert(gx_arm_state==2 && gx_task.completed==id);
        assert(gx_task_can_drive(&gx_task)==((op&255)==6));
        count++;
    }
    assert(count==30 && gx_task.base==7 && gx_task.stack==7 && !gx_task.slots);
    printf("PASS 62 recipes, %u actions, %d axis moves, %d servo outputs (simulated)\n",count,moves,pulses);
}
