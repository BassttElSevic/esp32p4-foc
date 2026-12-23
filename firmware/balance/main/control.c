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
    return fabsf(b->pitch) < 0.08727f;
}

static bool update_attitude(balance_t *b, float dt, const float a[3], const float g[3])
{
    const mounting_t *m = &b->mount;
    float norm = sqrtf(dot(a,a));
    if (!(norm > 3 && norm < 20 && dot(g,g) < 16 &&
          fabsf(dot(a,m->axis)/norm-dot(m->up,m->axis)) < 0.40f)) return false;

    b->rate = dot(g,m->axis);
    b->pitch += dt*b->rate;
    // Bound the influence of horizontal acceleration on the gravity estimate.
    if (fabsf(norm-9.81f) < 1.4f) {
        float error = clamp(tilt(m,a)-b->pitch,0.12f);
        b->pitch += dt/(0.65f+dt)*error;
    }
    return isfinite(b->pitch);
}

static void update_wheel(balance_t *b, int i, float dt, float speed)
{
    b->speed[i] += dt/(0.025f+dt)*(speed-b->speed[i]);
    b->travel[i] += dt*speed;
}

static void drive(balance_t *b)
{
    // Ground travel / wheel radius includes rotation of the frame.
    float wheel_speed = 0.5f*(b->speed[0]+b->speed[1]);
    float speed = wheel_speed+b->rate;
    b->position = 0.5f*(b->travel[0]+b->travel[1])+b->pitch-b->start_pitch;

    // Pitch zero is fixed at the measured balance point, even on the first
    // sample. Forward motion calls for a small backward lean to brake.
    float target = -clamp(0.00333f*b->position+0.005f*speed,0.009f);
    float effort = 3.6f*(b->pitch-target)+0.115f*b->rate+0.005f*wheel_speed;

    // Limit the common command before mixing so the faster wheel can still
    // back off when the other wheel is already at full output.
    const float limit = 0.115f;
    float common = clamp(effort,limit);
    float skew = b->travel[0]-b->travel[1];
    float yaw = 0.045f*skew + 0.009f*(b->speed[0]-b->speed[1]);
    float trim = clamp(yaw,0.030f);
    b->q[0] = clamp(common-trim,limit);
    b->q[1] = clamp(common+trim,limit);
}

const char *balance_step(balance_t *b, float dt, const float a[3], const float g[3],
                         float w1, float w2)
{
    if (!(dt > 0 && dt <= 0.012f)) return "dt";
    if (!update_attitude(b,dt,a,g)) return "imu";
    if (fabsf(b->pitch) >= 0.26f || fabsf(b->rate) >= 2.5f) return "fall";
    if (!(fabsf(w1) < 15 && fabsf(w2) < 15)) return "encoder";
    update_wheel(b,0,dt,-w1);
    update_wheel(b,1,dt,w2);
    if (fabsf(b->speed[0]) > 7 || fabsf(b->speed[1]) > 7) return "overspeed";
    drive(b);
    return NULL;
}
