#include "pose_filter.h"
#include <math.h>
#include <string.h>

#define RAD_PER_DEG 0.01745329252f
/* Initial noise model for field calibration. Variances are in mm² or deg².
 * Roller slip is usually larger sideways. Never change the geometric scale here. */
#define IMU_YAW_STD_DEG 0.35f
#define IMU_XY_STD_MM 5.0f
#define ACC_BIAS_STD_MM_S2 10.0f

static float sq(float x) { return x*x; }

void PoseFilter_Init(PoseFilter *f, ChassisVector start, uint32_t angle_ms)
{
    memset(f, 0, sizeof(*f));
    f->pose = start;
    f->last_imu = f->wheel_yaw = start.yaw;
    f->last_angle_ms = angle_ms;
    f->p[2][2] = sq(IMU_YAW_STD_DEG);
}

float PoseFilter_Heading(const PoseFilter *f, float imu_yaw)
{
    return f->pose.yaw + (imu_yaw - f->last_imu);
}

/* Scalar observation of one coordinate. Joseph form, H = unit row(axis).
 * Cache the original column so in-place writes cannot change later gains. */
static float observe(PoseFilter *f, unsigned axis, float residual, float variance)
{
    float column[3], gain[3], innovation = f->p[axis][axis] + variance;
    unsigned i, j;
    for (i=0; i<3; ++i) {
        column[i] = f->p[i][axis];
        gain[i] = column[i] / innovation;
    }
    f->pose.x += gain[0] * residual;
    f->pose.y += gain[1] * residual;
    f->pose.yaw += gain[2] * residual;
    for (i=0; i<3; ++i) for (j=i; j<3; ++j) {
        float v = f->p[i][j] - gain[i]*column[j] - gain[j]*column[i]
                  + gain[i]*gain[j]*innovation;
        f->p[i][j] = f->p[j][i] = v;
    }
    return gain[axis];
}

static void predict(PoseFilter *f, ChassisVector d, float yaw_variance)
{
    float mid = (f->pose.yaw + 0.5f*d.yaw)*RAD_PER_DEG;
    float c = cosf(mid), s = sinf(mid);
    float dx = c*d.x - s*d.y, dy = s*d.x + c*d.y;
    float jx = -dy*RAD_PER_DEG, jy = dx*RAD_PER_DEG;
    float qx = 0.01f + 0.04f*fabsf(d.x) + 0.02f*fabsf(d.y);
    float qy = 0.01f + 0.20f*fabsf(d.y) + 0.02f*fabsf(d.x);
    float (*p)[3] = f->p;
    float a = p[0][2], b = p[1][2], v = p[2][2];
    /* F P F' + G Q G'. Heading noise acts at the midpoint of the step. */
    p[0][0] += 2*jx*a + jx*jx*(v+0.25f*yaw_variance) + c*c*qx + s*s*qy;
    p[1][1] += 2*jy*b + jy*jy*(v+0.25f*yaw_variance) + s*s*qx + c*c*qy;
    p[0][1] += jx*b + jy*a + jx*jy*(v+0.25f*yaw_variance) + c*s*(qx-qy);
    p[1][0] = p[0][1];
    p[2][0] = p[0][2] = a + jx*(v+0.5f*yaw_variance);
    p[2][1] = p[1][2] = b + jy*(v+0.5f*yaw_variance);
    p[2][2] += yaw_variance;
    f->pose.x += dx;
    f->pose.y += dy;
    f->pose.yaw += d.yaw;
    f->wheel_yaw += d.yaw;
}

bool PoseFilter_Update(PoseFilter *f, ChassisVector d, float imu_yaw,
                       uint32_t angle_ms, const ChassisVector *xy,
                       uint32_t xy_ms, uint32_t elapsed_ms)
{
    float diff, q;
    if (!isfinite(imu_yaw) || !isfinite(d.x) || !isfinite(d.y) || !isfinite(d.yaw) ||
        (xy && (!isfinite(xy->x) || !isfinite(xy->y)))) return false;
    /* A repeated IMU frame cannot anchor a new wheel interval. Caller
     * keeps the unconsumed counts until the next matched observation. */
    if (angle_ms == f->last_angle_ms) return false;
    diff = imu_yaw - f->last_imu - d.yaw;
    q = sq(0.08f) + 0.003f*fabsf(d.x) + 0.010f*fabsf(d.y) + sq(0.08f*d.yaw);
    /* Slip during turning: keep the established IMU reference authoritative.
     * The raw IMU age, generation and motion guards are enforced by the caller. */
    q += sq(fminf(30.0f, fabsf(diff)));
    predict(f,d,q);
    f->yaw_innovation = imu_yaw - f->pose.yaw;
    f->yaw_gain = observe(f,2,f->yaw_innovation,sq(IMU_YAW_STD_DEG));
    f->last_angle_ms = angle_ms;
    f->last_imu = imu_yaw;
    ++f->frames;
    if (xy && (!f->have_xy || f->last_xy_ms != xy_ms)) {
        float t = elapsed_ms*0.001f;
        float r = sq(IMU_XY_STD_MM) + sq(0.5f*ACC_BIAS_STD_MM_S2*t*t);
        float x = xy->x-f->pose.x, y = xy->y-f->pose.y;
        f->last_xy_ms = xy_ms;
        f->have_xy = true;
        if (sq(x)/(f->p[0][0]+r) + sq(y)/(f->p[1][1]+r) <= 16.0f) {
            observe(f,0,x,r);
            observe(f,1,xy->y-f->pose.y,r);
            ++f->xy_updates;
        } else ++f->xy_rejected;
    }
    return isfinite(f->pose.x) && isfinite(f->pose.y) && isfinite(f->pose.yaw);
}
