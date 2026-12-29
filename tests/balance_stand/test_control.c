#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "control.h"

static const mounting_t mount = {.axis = {0,1,0}, .up = {1,0,0}};
static const float upright[] = {9.81f,0,0}, still[] = {0,0,0};

static void expect(const char *actual, const char *reason)
{
    assert(actual && !strcmp(actual, reason));
}

static void signs(void)
{
    for (int i=0; i<2; ++i) {
        float zero = i ? -0.3f : 0.4f, dir = i ? 1 : -1;
        assert(fabsf(electrical(i,0.1f,zero) - (zero + dir*0.7f)) < 1e-6f);
        const float tau = 6.28318530718f;
        assert(fabsf(remainderf(electrical(i,tau,zero)-zero,tau)) < 1e-5f);
    }
    for (int axis=-1; axis<=1; axis+=2) {
        mounting_t m = mount;
        m.axis[1] = axis;
        for (int s=-1; s<=1; s+=2) {
            // A positive rotation about +Y moves apparent gravity from +X towards +Z.
            const float p = s*0.01f;
            const float a[] = {9.81f*cosf(p),0,axis*9.81f*sinf(p)};
            const float g[] = {0,axis*s*0.1f,0};
            balance_t b;
            assert(balance_init(&b,&m,a) && fabsf(b.pitch-p) < 1e-6f);
            assert(!balance_step(&b,0.005f,a,still,0,0));
            assert(s*b.q[0] > 0 && b.q[0] == b.q[1]);
            assert(balance_init(&b,&m,upright));
            assert(!balance_step(&b,0.005f,upright,g,0,0));
            assert(s*b.rate > 0 && s*b.pitch > 0 && s*b.q[0] > 0 && b.q[0] == b.q[1]);
        }
    }
    // Remounting the IMU swaps +Y pitch for +Z and changes the accelerometer sign.
    mounting_t rotated = {.axis = {0,0,1}, .up = {1,0,0}};
    balance_t b;
    assert(balance_init(&b,&rotated,(float[]){9.81f,-0.1f,0}) && b.pitch > 0);
    assert(!balance_step(&b,0.005f,upright,(float[]){0,-0.1f,0.1f},0,0));
    assert(b.rate > 0 && b.q[0] > 0);
}

static void guards(void)
{
    balance_t b;
    mounting_t bad = mount;
    bad.axis[0] = 1;
    assert(!balance_init(&b,&bad,upright));
    bad = mount;
    bad.zero[1] = NAN;
    assert(!balance_init(&b,&bad,upright));
    assert(!balance_init(&b,&mount,still));
    assert(!balance_init(&b,&mount,(float[]){9.81f,0,0.27f}));
    assert(balance_init(&b,&mount,(float[]){9.81f,0,0.25f}));
    assert(balance_init(&b,&mount,upright));
    assert(!balance_step(&b,0.012f,upright,still,0,0));
    assert(b.q[0] == 0 && b.q[1] == 0);
    expect(balance_step(&b,0,upright,still,0,0),"dt");
    expect(balance_step(&b,0.012001f,upright,still,0,0),"dt");
    expect(balance_step(&b,NAN,upright,still,0,0),"dt");
    expect(balance_step(&b,0.005f,still,still,0,0),"imu");
    expect(balance_step(&b,0.005f,(float[]){21,0,0},still,0,0),"imu");
    expect(balance_step(&b,0.005f,upright,(float[]){NAN,0,0},0,0),"imu");
    expect(balance_step(&b,0.005f,upright,still,-15,0),"encoder");
    expect(balance_step(&b,0.005f,upright,still,0,NAN),"encoder");

    assert(balance_init(&b,&mount,upright));
    assert(!balance_step(&b,0.005f,upright,still,-2,2));
    assert(b.speed[0] > 0 && b.speed[0] == b.speed[1]);
    assert(b.travel[0] > 0 && b.travel[0] == b.travel[1]);
    b.travel[0] = 3.51f;
    assert(!balance_step(&b,0.005f,upright,still,0,0));
    const char *fault=NULL;
    for (int n=0; n<30 && !fault; ++n)
        fault=balance_step(&b,0.005f,upright,still,-9,9);
    expect(fault,"overspeed");
}

static void fall_and_clipping(void)
{
    for (int s=-1; s<=1; s+=2) {
        const float accel[] = {12,0,0}, down[] = {0,0,s*9.81f};
        balance_t b;
        assert(balance_init(&b,&mount,upright));
        b.pitch = s*0.55f;
        for (int n=0; n<100; ++n) {
            assert(!balance_step(&b,0.005f,accel,still,0,0));
            assert(b.q[0] == s*0.075f && b.q[1] == s*0.075f);
        }
        b.pitch = s*0.01f;
        assert(!balance_step(&b,0.005f,accel,still,0,0));
        assert(s*b.q[0] > 0 && s*b.q[0] < 0.075f && b.q[0] == b.q[1]);

        for (int n=0; n<29; ++n)
            assert(!balance_step(&b,0.005f,down,still,0,0));
        assert(!balance_step(&b,0.005f,down,(float[]){0,-s*2.6f,0},0,0));
        assert(b.down_us==0);
        for (int n=0; n<29; ++n)
            assert(!balance_step(&b,0.005f,down,still,0,0));
        expect(balance_step(&b,0.005f,down,still,0,0),"fall");
    }
}

static void speed_pi(void)
{
    for (int s=-1; s<=1; s+=2) {
        balance_t b;
        assert(balance_init(&b,&mount,upright));
        for (int n=0; n<3; ++n) {
            assert(!balance_step(&b,0.005f,upright,still,-s,s));
            assert(b.target_pitch==0);
        }
        assert(!balance_step(&b,0.005f,upright,still,-s,s));
        assert(s*b.target_pitch<0 && s*b.speed_integral<0);
        const float saved=b.speed_integral;
        b.pitch=s*0.2f;
        for (int n=0; n<100; ++n)
            assert(!balance_step(&b,0.005f,upright,still,-s,s));
        assert(b.speed_integral==saved);
        assert(balance_init(&b,&mount,upright));
        assert(b.target_pitch==0 && b.speed_integral==0 && b.outer_ticks==0);
        for (int n=0; n<4; ++n)
            assert(!balance_step(&b,0.005f,upright,(float[]){0,s*0.1f,0},s*0.1f,-s*0.1f));
        assert(b.ground_speed==0 && b.target_pitch==0);
    }
}

int main(void)
{
    signs();
    guards();
    fall_and_clipping();
    speed_pi();
    puts("Balance orientation, electrical angle, wheel signs and stop guards passed.");
    return 0;
}
