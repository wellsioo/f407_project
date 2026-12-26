#include "imu_xy.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static JY901S imu;
static ImuXY xy;

/* Synthetic acceleration in m/s^2. Simulate a level module with small bias. */
static void feed(float x, float y, unsigned count)
{
    while (count--) {
        imu.accel_ms += 10;
        imu.angle_ms = imu.gyro_ms = imu.accel_ms;
        ++imu.accel_frames;
        ++imu.gyro_frames;
        ++imu.angle_frames;
        imu.accel_g[0] = x / 9.80665f + 0.001f;
        imu.accel_g[1] = y / 9.80665f - 0.002f;
        imu.accel_g[2] = 1;
        ImuXY_Update(&xy, &imu);
    }
}

static void begin(void)
{
    memset(&xy, 0, sizeof(xy));
    memset(&imu, 0, sizeof(imu));
    imu.accel_ms = UINT32_MAX - 900U;
    feed(0,0,30);
    assert(!strcmp(ImuXY_Ready(&xy,imu.accel_ms),"rest"));
    feed(0,0,50);
    assert(!ImuXY_Ready(&xy,imu.accel_ms));
    ImuXY_Begin(&xy,XY_MOVE,imu.accel_ms);
}

static void rejected(const char *reason)
{
    XYResult r = ImuXY_End(&xy,XY_MOVE,imu.accel_ms);
    assert(!strcmp(r.status,reason));
}

int main(void)
{
    XYResult r;
    assert(!strcmp(ImuXY_Ready(&xy,0),"frames"));
    begin();
    ImuXY_Begin(&xy,XY_MANUAL,imu.accel_ms);
    feed(0,1,50);
    r=ImuXY_Peek(&xy,XY_MANUAL,imu.accel_ms);
    assert(!strcmp(r.status,"live") && r.vy==495 && r.raw_y==123 && !r.raw_x);
    feed(0,-1,50);
    feed(0,0,20);
    r=ImuXY_End(&xy,XY_MANUAL,imu.accel_ms);
    assert(!strcmp(r.status,"ok") && r.y==250);
    assert(ImuXY_End(&xy,XY_MOVE,imu.accel_ms).y==250);
    begin();
    feed(0,0,500);
    r = ImuXY_End(&xy,XY_MOVE,imu.accel_ms);
    assert(!strcmp(r.status,"ok") && r.ms==5000 && !r.x && !r.y && !r.raw_x && !r.raw_y);

    /* 0.5 s acceleration, 0.5 s cruise, 0.5 s braking, 0.2 s settling.
     * Add a constant bias starting at lift-off. End correction should remove it. */
    begin();
    feed(-0.09f,1.02f,50);
    feed(0.01f,0.02f,50);
    feed(0.11f,-0.98f,50);
    feed(0.01f,0.02f,20);
    r = ImuXY_End(&xy,XY_MOVE,imu.accel_ms);
    assert(!strcmp(r.status,"ok") && r.x==-50 && r.y==500);
    assert(r.raw_x==-36 && r.raw_y==529);

    begin();
    imu.yaw_unwrapped_deg = 5;
    feed(1,0,50);
    feed(-1,0,50);
    feed(0,0,20);
    r = ImuXY_End(&xy,XY_MOVE,imu.accel_ms);
    assert(!strcmp(r.status,"ok") && r.x==249 && r.y==22);

    begin();
    imu.angle_deg[1] = 5;
    for (unsigned i=0;i<100;i++) {
        imu.accel_g[0] = -sinf(0.08726646f) + 0.001f;
        imu.accel_g[2] = cosf(0.08726646f);
        imu.accel_ms += 10;
        imu.angle_ms = imu.gyro_ms = imu.accel_ms;
        ++imu.accel_frames;
        ImuXY_Update(&xy,&imu);
    }
    r = ImuXY_End(&xy,XY_MOVE,imu.accel_ms);
    assert(!strcmp(r.status,"ok") && !r.raw_x && !r.raw_y);
    begin(); imu.accel_ms += 31; feed(0,0,100); rejected("gap");
    begin(); ++imu.checksum_errors; feed(0,0,100); rejected("gap");
    begin(); imu.yaw_unwrapped_deg = -12; feed(0,0,20); rejected("turn");
    begin(); feed(0,0,801); rejected("long");
    begin(); feed(0,1,5); rejected("end");
    begin(); feed(0,1,50); feed(0,0,20); rejected("drift");
    begin(); imu.angle_deg[1] = 25; feed(0,0,20); rejected("mount");
    begin(); imu.accel_ms += 30; rejected("gap");
    /* 跨任务 1 ms 抢占回归：now 比 xy.last 落后 1 ms 不得触发无符号下溢误报 gap。 */
    begin();
    feed(0, 0, 10);
    assert(ImuXY_Ready(&xy, imu.accel_ms - 1U) == NULL);
    r = ImuXY_Peek(&xy, XY_MOVE, imu.accel_ms - 1U);
    assert(!strcmp(r.status, "live"));
    puts("PASS IMU XY: rest, signed translation, tilt, yaw, wrap, endpoint bias, fault rejection");
    return 0;
}
