/* Host only. Fixed synthetic measurements, not field accuracy claims. */
#include "drive.h"
#include "pose_filter.h"
#include "robot_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void check_covariance(const PoseFilter *f)
{
    unsigned i,j;
    for (i=0;i<3;++i) {
        assert(isfinite(f->p[i][i]) && f->p[i][i]>=0);
        for (j=0;j<i;++j) {
            assert(f->p[i][j]==f->p[j][i]);
            assert(f->p[i][j]*f->p[i][j]<=f->p[i][i]*f->p[j][j]+1e-5f);
        }
    }
}

static void turn(int direction)
{
    PoseFilter f;
    ChassisVector start={0,0,179}, body={0,0,3.2f*direction};
    float raw_error=0, filtered_error=0;
    unsigned i;
    PoseFilter_Init(&f,start,0);
    for (i=1;i<=240;++i) {
        float truth=179+direction*3.0f*i;
        float imu=truth+(i%2 ? 0.3f : -0.3f);
        float error;
        assert(PoseFilter_Update(&f,body,imu,i*100,NULL,0,0));
        check_covariance(&f);
        error=f.pose.yaw-truth;
        filtered_error+=error*error;
        raw_error+=(imu-truth)*(imu-truth);
        assert(fabsf(error)<0.6f && f.yaw_gain>0 && f.yaw_gain<1);
        assert(fabsf(PoseFilter_Heading(&f,imu+0.5f)-f.pose.yaw-0.5f)<0.001f);
    }
    assert(filtered_error<raw_error && fabsf(f.wheel_yaw-f.pose.yaw)>45);
    printf("synthetic %+d deg yaw RMSE: IMU %.3f, EKF %.3f deg\n",
           720*direction,sqrt(raw_error/240),sqrt(filtered_error/240));
}

static void strafe(int sign)
{
    PoseFilter f;
    ChassisVector start={0,0,0}, body={0,26.0f*sign,0}, xy={0,0,0};
    unsigned i;
    PoseFilter_Init(&f,start,0);
    for (i=1;i<=20;++i) {
        xy.y=sign*(25.0f*i+0.5f*(i%3));
        assert(PoseFilter_Update(&f,body,0,i*100,&xy,i*100,i*100));
        check_covariance(&f);
    }
    printf("synthetic %+d mm lateral: wheels %+d, EKF %+.2f mm\n",
           sign*500,sign*520,f.pose.y);
    assert(f.xy_updates==20 && f.pose.y*sign>495 && f.pose.y*sign<514);
    assert(!PoseFilter_Update(&f,body,0,2000,&xy,2000,2000));
    assert(f.frames==20);
    body.y=0;
    assert(PoseFilter_Update(&f,body,0,2100,&xy,2000,2100));
    assert(f.xy_updates==20);
    xy.y=2000;
    assert(PoseFilter_Update(&f,body,0,2200,&xy,2200,2200));
    assert(f.xy_rejected==1 && fabsf(f.pose.y)<514);
    assert(!PoseFilter_Update(&f,body,NAN,2300,NULL,0,2300));
}

static void mounting(unsigned mount)
{
    const int x[]={5,90,-5,-90}, y[]={90,-5,-90,5};
    const int side[]={-1,1,1,-1};
    DriveSettings settings={.polarity={1,-1,1,-1},.lock=ROBOT_LOCK_GAINS};
    DriveGoal goal={.mode=DRIVE_MOVE,.direction=LEFT,.rpm=60,.distance_mm=500,
                    .lock=true,.line_xy=true,.source={LOC_FUSED,0}};
    DriveOutput out;
    DriveCycle c={0};
    unsigned w;
    goal.source.mount=(uint8_t)mount;
    assert(Drive_Prepare(&goal,&settings,&c.request));
    c.start=c.inertial_valid=c.sample.has_gyro=c.sample.has_angle=true;
    Drive_Update(&c,&out);
    assert(out.status==DRIVE_OK && out.report.kf_frames==0);
    c.start=false;
    c.now=c.sample.angle_ms=c.sample.gyro_ms=100;
    c.aligned.angle_ms=c.aligned.xy_ms=100;
    c.complete_frame=c.aligned.heading_valid=c.aligned.xy_valid=true;
    c.inertial_x=c.aligned.x=x[mount-1];
    c.inertial_y=c.aligned.y=y[mount-1];
    for (w=0;w<4;++w) {
        int p=side[w]*settings.polarity[w];
        c.encoder_delta[w]=p*(27448+1000*(int)w);
        c.ahead_counts[w]=(float)p*1000*w;
    }
    Drive_Update(&c,&out);
    assert(out.status==DRIVE_OK && out.report.kf_xy==1);
    assert(out.report.kf_y_mm==96 && out.report.kf_x_mm==0);
    assert(out.report.wheel_delta_mm==105 && out.report.delta_md==101);
    memset(c.encoder_delta,0,sizeof(c.encoder_delta));
    Drive_Update(&c,&out);
    assert(out.report.kf_frames==1 && out.report.delta_md==101);
    c.now=c.sample.angle_ms=c.sample.gyro_ms=200;
    c.aligned.angle_ms=200;
    memset(c.ahead_counts,0,sizeof(c.ahead_counts));
    Drive_Update(&c,&out);
    assert(out.report.kf_frames==2 && out.report.kf_xy==1);
    assert(out.report.kf_y_mm==101 && out.report.delta_md==101);
    c.sample.generation++;
    Drive_Update(&c,&out);
    assert(out.status==DRIVE_FAULT && out.fault==HEADING_STALE);
}

int main(void)
{
    unsigned i;
    PoseFilter f;
    ChassisVector d={10,0,0}, start={0,0,90};
    PoseFilter_Init(&f,start,UINT32_MAX-10);
    assert(PoseFilter_Update(&f,d,90,0,NULL,0,0));
    assert(fabsf(f.pose.x)<0.001f && fabsf(f.pose.y-10)<0.001f);
    for (i=1;i<=10000;i++) {
        d.yaw=0.5f;
        assert(PoseFilter_Update(&f,d,90+0.5f*i,i,NULL,0,0));
        check_covariance(&f);
    }
    turn(1); turn(-1);
    strafe(1); strafe(-1);
    for (i=1;i<=4;++i) mounting(i);
    puts("PASS EKF: wrap, turns, lateral slip, delayed counts, mounts, outliers, stale/duplicate frames");
    return 0;
}
