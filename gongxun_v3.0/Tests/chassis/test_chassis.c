#include "chassis.h"
#include "heading.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

/* Synthetic geometry, not measured calibration. Two motor revolutions
 * advance 100*pi mm. Turning radius for pure spin is (160+240)/2 mm. */
static const ChassisGeometry rig = {100.0f, 160.0f, 240.0f, 2.0f};
static const float circumference = 314.15926536f;

static void close_to(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.001f);
}

static void wheels(Wheels w, float fl, float fr, float rl, float rr)
{
    close_to(w.rpm[FL], fl);
    close_to(w.rpm[FR], fr);
    close_to(w.rpm[RL], rl);
    close_to(w.rpm[RR], rr);
}

static void check_x_layout(void)
{
    Wheels w;
    assert(FL == 0 && FR == 1 && RL == 2 && RR == 3);
    assert(Chassis_Mix((ChassisVector){25,0,0}, 100, &w));
    wheels(w, 25,25,25,25);
    assert(Chassis_Mix((ChassisVector){0,25,0}, 100, &w));
    wheels(w, -25,25,25,-25);
    assert(Chassis_Mix((ChassisVector){0,0,25}, 100, &w));
    wheels(w, -25,25,-25,25);
    /* Saturation halves all four commands, including the reverse wheel. */
    assert(Chassis_Mix((ChassisVector){30,40,50}, 60, &w));
    wheels(w, -30,60,10,20);
    assert(Chassis_Mix((ChassisVector){0,0,0}, 60, &w));
    wheels(w, 0,0,0,0);
}

static void check_world_and_odometry(void)
{
    Wheels w;
    ChassisVector vx = {circumference,0,0}, pose = {10,-12,90};
    const float turn_ccw[4] = {-2,2,-2,2};
    /* Two turns of forward travel plus a CCW quarter-turn, in one sample. */
    const float arc[4] = {0,4,0,4};
    float turns[4];
    unsigned i;
    assert(Chassis_World(&rig, vx, 0, 300, &w));
    wheels(w, 120,120,120,120);
    assert(Chassis_World(&rig, (ChassisVector){0,0,90}, 0, 300, &w));
    wheels(w, -120,120,-120,120);
    /* At a +90 degree heading world +X is body right. */
    assert(Chassis_World(&rig, vx, 90, 300, &w));
    wheels(w, 120,-120,-120,120);
    for (i=0; i<WHEEL_COUNT; ++i) turns[i] = w.rpm[i] / 60.0f;
    assert(Chassis_Integrate(&rig, turns, NULL, &pose));
    close_to(pose.x, 10+circumference);
    close_to(pose.y, -12);
    close_to(pose.yaw, 90);
    assert(Chassis_Integrate(&rig, turn_ccw, NULL, &pose));
    close_to(pose.yaw, -180);
    close_to(pose.x, 10+circumference);
    close_to(pose.y, -12);
    pose = (ChassisVector){0,0,0};
    assert(Chassis_Integrate(&rig, arc, NULL, &pose));
    close_to(pose.x, circumference*0.70710678f);
    close_to(pose.y, circumference*0.70710678f);
    close_to(pose.yaw, 90);
}

static void check_heading(void)
{
    const float forward[4] = {2,2,2,2};
    ChassisVector p = {0,0,179};
    float imu = -179;
    close_to(Chassis_Wrap(180), -180);
    close_to(Chassis_Wrap(-180), -180);
    close_to(Chassis_Wrap(725), 5);
    close_to(Chassis_Wrap(-725), -5);
    close_to(Chassis_Hold(-179,179,3,10), 6);
    close_to(Chassis_Hold(179,-179,3,10), -6);
    close_to(Chassis_Hold(90,0,3,10), 10);
    close_to(Chassis_Hold(-90,0,3,10), -10);
    /* The midpoint of the shortest arc across the seam is 180, not 0. */
    assert(Chassis_Integrate(&rig,forward,&imu,&p));
    close_to(p.x,-circumference);
    close_to(p.y,0);
    close_to(p.yaw,-179);
    imu = 179;
    assert(Chassis_Integrate(&rig,forward,&imu,&p));
    close_to(p.x,-2*circumference);
    close_to(p.y,0);
    close_to(p.yaw,179);
}

static void check_ramp(void)
{
    Wheels w = {{20,-60,0,40}};
    const Wheels target = {{0,40,50,15}};
    unsigned i;
    assert(Chassis_Ramp(&w,&target,500,0.02f));
    wheels(w,18,-50,5,37.5f);
    /* The remaining 90 rpm requires eight 11 rpm steps and one 2 rpm step. */
    for (i=0; i<9; ++i) assert(Chassis_Ramp(&w,&target,550,0.02f));
    wheels(w,0,40,50,15);
    assert(Chassis_Ramp(&w,&target,500,0.02f));
    wheels(w,0,40,50,15);
}

static void check_invalid(void)
{
    const ChassisGeometry invalid[] = {
        {0,160,240,2}, {100,-1,240,2}, {100,160,0,2}, {100,160,240,0},
        {NAN,160,240,2}, {100,160,INFINITY,2}
    };
    ChassisVector p = {0,0,0};
    Wheels w = {{0,0,0,0}}, target = {{1,2,3,4}};
    float turns[4] = {0,0,0,0}, imu = NAN;
    unsigned i;
    for (i=0; i<sizeof(invalid)/sizeof(invalid[0]); ++i) {
        assert(!Chassis_World(&invalid[i],p,0,100,&w));
        assert(!Chassis_Integrate(&invalid[i],turns,NULL,&p));
    }
    assert(!Chassis_Mix(p,0,&w));
    assert(!Chassis_Mix((ChassisVector){0,NAN,0},100,&w));
    assert(!Chassis_World(&rig,p,INFINITY,100,&w));
    assert(!Chassis_Integrate(&rig,turns,&imu,&p));
    turns[RR] = -INFINITY;
    assert(!Chassis_Integrate(&rig,turns,NULL,&p));
    close_to(p.x,0);
    close_to(p.y,0);
    close_to(p.yaw,0);
    close_to(Chassis_Hold(NAN,0,3,10),0);
    assert(!Chassis_Ramp(&w,&target,500,0));
    assert(!Chassis_Ramp(&w,&target,-500,0.02f));
    target.rpm[RR] = NAN;
    assert(!Chassis_Ramp(&w,&target,500,0.02f));
    wheels(w,0,0,0,0);
}

static void check_pd_and_turn(void)
{
    HeadingSample s = { .has_angle = true, .has_gyro = true };
    HeadingControl c;
    HeadingGains gains = {1.6f,0.18f};
    unsigned i;
    s.phase = 179;
    assert(Heading_Start(&c,&s,0,gains,0));
    s.phase = 181;
    s.rate = 10;
    assert(!Heading_Update(&c,&s,1,30));
    close_to(c.output,-5);
    s.phase = 210;
    assert(Heading_Update(&c,&s,2,30));
    s.phase = 179;
    s.rate = 0;
    for (i=0;i<2;++i) {
        int direction = i ? -1 : 1;
        s.phase = direction*179.0f;
        s.angle_ms = s.gyro_ms = 0;
        assert(Heading_Start(&c,&s,0,gains,direction*180));
        assert(!Heading_Update(&c,&s,0,30));
        close_to(c.output,30.0f*direction);
        s.phase += direction*174.0f;
        s.angle_ms = s.gyro_ms = 100;
        assert(!Heading_Update(&c,&s,100,30));
        close_to(c.output,9.6f*direction);
        s.phase += direction*6.0f;
        s.rate = 10.0f;
        assert(!Heading_Update(&c,&s,101,30) && !c.stabilizing);
        s.rate = 0;
        s.angle_ms = s.gyro_ms = 200;
        assert(!Heading_Update(&c,&s,200,30) && !c.done);
        s.angle_ms = s.gyro_ms = 300;
        assert(!Heading_Update(&c,&s,300,30) && !c.done);
        s.angle_ms = s.gyro_ms = 400;
        assert(!Heading_Update(&c,&s,400,30) && c.done);
    }
    assert(Heading_Start(&c,&s,400,gains,45));
    s.phase -= 6;
    assert(Heading_Update(&c,&s,401,30));
    assert(Heading_Start(&c,&s,400,gains,45));
    s.angle_ms = s.gyro_ms = 2500;
    assert(Heading_Update(&c,&s,2500,30));
    assert(Heading_Start(&c,&s,2500,gains,45));
    ++s.generation;
    assert(Heading_Update(&c,&s,2501,30));
}

int main(void)
{
    check_x_layout();
    check_world_and_odometry();
    check_heading();
    check_pd_and_turn();
    check_ramp();
    check_invalid();
    puts("X-mecanum chassis tests passed");
    return 0;
}
