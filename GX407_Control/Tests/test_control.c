/** @file test_control.c
 * @brief 以模拟串口检查 MCU 端逻辑。所有点位只存在于测试可执行文件。
 */
#include <assert.h>
#include <stdio.h>
#include "chassis_hal.h"
#include "gx_control.h"
#include "gx_task.h"


Chassis chassis;
FieldLink field_link;
UART_HandleTypeDef huart3;
static uint8_t motor[12];
static unsigned n_motor,n_arm;
static uint32_t now;
uint32_t HAL_GetTick(void) { return now; }
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h,uint8_t *data,uint16_t n) {
    assert(h==&huart3 && n<=12);
    ++n_motor;
    memcpy(motor,data,n);
    return HAL_OK;
}
int gx_pwm(uint8_t channel,uint16_t us) {
    assert(channel==1 && us==1500);
    ++n_arm;
    return 1;
}
static void command(int type,int seq,int x,int y,int angle) {
    uint8_t b[14];
    fp_pose(b,seq,x,y,angle,1);
    b[2]=type; b[11]=1;
    fp_put(b+12,fp_crc(b,12));
    for(int i=0;i<14;++i) fp_feed(&field_link,b[i],now);
}

static void motor_ack(int code) {
    gx_motor_byte(motor[0]); gx_motor_byte(motor[1]);
    gx_motor_byte(code); gx_motor_byte(0x6b);
}

int main(void) {
    now=100;
    Geometry g=BENCH_GEOMETRY;
    assert(ch_home(&chassis,g,600,600,0));
    chassis.baseline=1;
    command(2,1,900,600,0);
    assert(!field_link.valid);
    command(3,2,900,600,0);
    command(3,1,300,600,0);
    assert(field_link.x==900);
    gx_motor_poll(now,1);
    assert(!n_motor);
    gx_axis_homed=3;
    assert(gx_recipes_ready());
    gx_drive_enable=gx_arm_enable=1;
    for(int i=1;i<=4;++i) {
        gx_motor_poll(now,1);
        assert(motor[0]==i && motor[1]==0xf6 && motor[2]==(i%2==0));
        assert(motor[7]==0 && motor[8]==0x6b);
        motor_ack(2);
    }
    now+=50;
    gx_motor_poll(now,1);
    assert(motor[1]==0xf6);
    now+=13;
    for(int i=1;i<=4;++i) {
        gx_motor_poll(now,1);
        assert(motor[1]==0xfe && motor[0]==i && motor[2]==0x98);
        motor_ack(2);
    }
    assert(gx_fault && !gx_drive_enable && !gx_motor_busy());
    gx_fault=0;
    command(4,3,2,1,257);
    gx_axis_homed=3;
    gx_arm_poll(&field_link,1,1);
    assert(motor[0]==5 && motor[1]==0xfb && motor[7]==3 && motor[8]==232 && motor[9]==1);
    for(int i=0;i<4;++i) gx_arm_byte((uint8_t[]){5,0xfb,2,0x6b}[i]);
    assert(gx_arm_state==1 && !n_arm);
    for(int i=0;i<4;++i) {
        now+=30;
        gx_arm_poll(&field_link,1,1);
        assert(motor[0]==5 && motor[1]==0x36 && gx_arm_busy());
        uint8_t pos[]={5,0x36,0,0,0,3,i?232:100,0x6b};
        for(int j=0;j<8;++j) gx_arm_byte(pos[j]);
    }
    gx_arm_poll(&field_link,1,1);
    assert(n_arm==1 && gx_arm_state==1);
    now+=155;
    gx_arm_poll(&field_link,1,1);
    gx_arm_poll(&field_link,1,1);
    assert(n_arm==1 && gx_arm_state==2);
    assert(gx_task.completed == 2 && gx_task.slots == 1 && !gx_task_can_drive(&gx_task));
    /* 独立注入第一轮加工放置第二槽之前的状态，测试总线失联。 */
    gx_task = (GxTask){.completed=7, .slots=6, .process=1, .ring_for={1,0,0}};
    command(4,4,8,514,258);
    gx_arm_poll(&field_link,1,1);
    assert(motor[0]==6 && motor[1]==0xfb && motor[2]==1);
    now+=16;
    gx_arm_poll(&field_link,1,1);
    assert(gx_fault && gx_arm_state==3 && motor[1]==0xfe && motor[0]==6);
    puts("PASS single PCB, FP replay, X42S ACK loss, arm position, PWM, no-repeat and stop");
}
