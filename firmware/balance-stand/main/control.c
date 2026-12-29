#include "control.h"
#include <math.h>
#include <stddef.h>

// Speed PI (rad/s -> rad), then pitch PD (rad, rad/s -> q modulation).
enum { SPEED_DIVIDER = 4 };
static const float speed_kp = 0.005f, speed_ki = 0.00333f;
static const float pitch_kp = 3.6f, pitch_kd = 0.115f;
static const float target_limit = 0.009f, q_limit = 0.075f;
static const float bemf_gain = 0.005f;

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

static bool init_pose(balance_t *b, const mounting_t *m, const float a[3], bool assisted)
{
    if (!(fabsf(dot(m->up,m->up)-1) < 0.01f && fabsf(dot(m->axis,m->axis)-1) < 0.01f &&
          fabsf(dot(m->axis,m->up)) < 0.15f && fabsf(m->zero[0]) <= 3.142f &&
          fabsf(m->zero[1]) <= 3.142f && fabsf(sqrtf(dot(a,a))-9.81f) < (assisted ? 1.0f : 0.6f) &&
          fabsf(dot(a,m->axis)/9.81f-dot(m->up,m->axis)) < (assisted ? 0.10f : 0.05f))) return false;
    const float pitch = tilt(m,a);
    if (!(fabsf(pitch) < (assisted ? 0.10471976f : 0.02618f))) return false; // 6 or 1.5 deg
    *b = (balance_t){.mount=*m, .pitch=pitch, .capture_us=assisted ? 150000 : 0};
    return true;
}

bool balance_init(balance_t *b, const mounting_t *m, const float a[3])
{
    return init_pose(b,m,a,false);
}

bool balance_init_assisted(balance_t *b, const mounting_t *m, const float a[3])
{
    return init_pose(b,m,a,true);
}

static void speed_loop(balance_t *b, float dt, float pitch_effort, float trim)
{
    // Zero speed reference. Average the error over the actual four sample intervals.
    b->speed_error_area -= dt*b->ground_speed;
    b->outer_dt += dt;
    if (++b->outer_ticks < SPEED_DIVIDER) return;
    const float p = speed_kp*b->speed_error_area/b->outer_dt;
    const float di = speed_ki*b->speed_error_area;
    b->outer_ticks = 0;
    b->outer_dt = b->speed_error_area = 0;

    // The pitch reference enters q with a minus sign. Block only integration
    // that drives the pitch target or either wheel further into saturation.
    const float target = p+b->speed_integral+di;
    const float effort = pitch_effort-pitch_kp*clamp(target,target_limit);
    const bool pushes_target = fabsf(target)>target_limit && target*di>0;
    const bool pushes_wheel = fabsf(effort)+fabsf(trim)>q_limit && effort*di<0;
    if (!pushes_target && !pushes_wheel)
        b->speed_integral = clamp(b->speed_integral+di,target_limit);
    b->target_pitch = clamp(p+b->speed_integral,target_limit);
}

const char *balance_step(balance_t *b, float dt, const float a[3], const float g[3],
                         float w1, float w2)
{
    if (!(dt > 0 && dt <= 0.012f)) return "dt";
    float norm = sqrtf(dot(a,a));
    const float gyro_sq = dot(g,g);
    if (!(norm > 3 && norm < 20 && gyro_sq < 16)) return "imu";
    // Infer a resting, tipped chassis from gravity (cos 60 deg = 0.5).
    // A push, free rotation, or a return toward upright resets the dwell.
    const bool gravity = fabsf(norm-9.81f) < 1.4f;
    const bool down = gravity && gyro_sq < 0.25f && dot(a,b->mount.up) <= 0.5f*norm;
    b->down_us = down ? b->down_us+(unsigned)(dt*1e6f+0.5f) : 0;
    if (b->down_us >= 150000) return "fall";
    b->rate = dot(g,b->mount.axis);
    b->pitch += dt*b->rate;
    // Gyro dominates during acceleration. Bound the correction from apparent gravity.
    if (gravity && fabsf(dot(a,b->mount.axis)/norm-dot(b->mount.up,b->mount.axis)) < 0.40f)
        b->pitch += dt/(0.65f+dt)*clamp(tilt(&b->mount,a)-b->pitch, 0.12f);
    if (!isfinite(b->pitch)) return "imu";
    const float relative[] = {-w1,w2};
    const float alpha = dt/(0.025f+dt);
    for (int i=0; i<2; ++i) {
        if (!(fabsf(relative[i]) < 15)) return "encoder";
        b->speed[i] += alpha*(relative[i]-b->speed[i]);
        b->travel[i] += dt*relative[i];
        if (fabsf(b->speed[i]) > 7) return "overspeed";
    }
    // Correct frame rotation before filtering so both terms have the same delay.
    const float ground = 0.5f*(relative[0]+relative[1])+b->rate;
    b->ground_speed += alpha*(ground-b->ground_speed);
    const float speed = 0.5f*(b->speed[0]+b->speed[1]);
    const float trim = clamp(0.002f*(b->speed[0]-b->speed[1]),0.008f);
    // Differentiate the measured angle only, avoiding kicks at PI setpoint updates.
    const float pitch_effort = pitch_kp*b->pitch + pitch_kd*b->rate + bemf_gain*speed;
    // During a hand release the wheels must move to catch the chassis. Keep
    // estimating velocity, but don't integrate that movement as a speed error.
    if (b->capture_us) {
        const unsigned elapsed = (unsigned)(dt*1e6f+0.5f);
        b->capture_us = elapsed < b->capture_us ? b->capture_us-elapsed : 0;
    } else {
        speed_loop(b,dt,pitch_effort,trim);
    }
    const float common = clamp(pitch_effort-pitch_kp*b->target_pitch,q_limit);
    b->q[0] = clamp(common-trim,q_limit);
    b->q[1] = clamp(common+trim,q_limit);
    return NULL;
}
