#include "control.h"
#include <math.h>
#include <stddef.h>

float dot(const float a[3], const float b[3])
{
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}

static float clamp(float x, float max)
{
    return fminf(max, fmaxf(-max, x));
}

float electrical(int i, float raw_rad, float zero)
{
    // A positive field sweep decreases M1 counts and increases M2 counts.
    return (i ? 7.0f : -7.0f)*raw_rad + zero;
}

static float tilt(const mounting_t *m, const float a[3])
{
    const float *u = m->up, *e = m->axis;
    const float cross[] = {a[1]*u[2]-a[2]*u[1], a[2]*u[0]-a[0]*u[2], a[0]*u[1]-a[1]*u[0]};
    return atan2f(dot(e,cross), dot(a,u)-dot(a,e)*dot(u,e));
}

bool balance_init(balance_t *b, const mounting_t *m, const float a[3])
{
    if (!(fabsf(dot(m->up,m->up)-1) < 0.01f && fabsf(dot(m->axis,m->axis)-1) < 0.01f &&
          fabsf(dot(m->axis,m->up)) < 0.15f && fabsf(m->zero[0]) <= 3.142f &&
          fabsf(m->zero[1]) <= 3.142f && fabsf(sqrtf(dot(a,a))-9.81f) < 0.6f &&
          fabsf(dot(a,m->axis)/9.81f-dot(m->up,m->axis)) < 0.05f)) return false;
    *b = (balance_t){.mount = *m, .pitch = tilt(m,a)};
    b->start_pitch = b->pitch;
    return fabsf(b->pitch) < 0.02618f; // within 1.5 degrees
}

const char *balance_step(balance_t *b, float dt, const float a[3], const float g[3],
                         float w1, float w2)
{
    if (!(dt > 0 && dt <= 0.012f)) return "dt";
    float norm = sqrtf(dot(a,a));
    if (!(norm > 3 && norm < 20 && dot(g,g) < 16 &&
          fabsf(dot(a,b->mount.axis)/norm-dot(b->mount.up,b->mount.axis)) < 0.40f))
        return "imu";
    b->rate = dot(g,b->mount.axis);
    b->pitch += dt*b->rate;
    // Gyro dominates during acceleration. Bound the correction from apparent gravity.
    if (fabsf(norm-9.81f) < 1.4f)
        b->pitch += dt/(0.65f+dt)*clamp(tilt(&b->mount,a)-b->pitch, 0.12f);
    if (!(fabsf(b->pitch) < 0.175f && fabsf(b->rate) < 2.5f)) return "fall";
    const float relative[] = {-w1,w2};
    for (int i=0; i<2; ++i) {
        if (!(fabsf(relative[i]) < 15)) return "encoder";
        b->speed[i] += dt/(0.025f+dt)*(relative[i]-b->speed[i]);
        b->travel[i] += dt*relative[i];
        if (fabsf(b->speed[i]) > 7 || fabsf(b->travel[i]) > 3.5f) return "travel";
    }
    if (fabsf(b->speed[0]-b->speed[1]) > 4 || fabsf(b->travel[0]-b->travel[1]) > 0.7f)
        return "mismatch";
    float speed = (b->speed[0]+b->speed[1])*0.5f;
    // The encoders measure rotation relative to the frame. Add its pitch change
    // to get rolling distance / wheel radius. A tilt in place is not travel.
    b->position = 0.5f*(b->travel[0]+b->travel[1])+b->pitch-b->start_pitch;
    float ground_speed = speed+b->rate;
    float catch = 3.6f*b->pitch + 0.115f*b->rate;
    // Forward displacement calls for a small *backward* lean. Positive q first
    // brings the axle ahead of the body. Fade this correction out while catching.
    float weight = fminf(1.0f,fmaxf(0.0f,(0.065f-fabsf(catch))/0.030f));
    float restore = clamp(0.012f*b->position+0.016f*ground_speed,0.028f);
    float common = catch + 0.005f*speed + 0.002f*ground_speed + weight*restore;
    float trim = clamp(0.002f*(b->speed[0]-b->speed[1]),0.008f);
    // Use the same torque headroom throughout a catch. Count actual clipping
    // only, independently of the sign of the tilt or the direction of motion.
    const float limit = 0.115f;
    b->saturated_s = fabsf(common)+fabsf(trim) >= limit ? b->saturated_s+dt : 0;
    if (b->saturated_s >= 0.250f) return "saturation";
    b->q[0] = clamp(common-trim,limit);
    b->q[1] = clamp(common+trim,limit);
    return NULL;
}
