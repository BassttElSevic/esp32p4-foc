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
    expect(balance_step(&b,0.005f,(float[]){0,9.81f,0},still,0,0),"imu");
    expect(balance_step(&b,0.005f,upright,(float[]){NAN,0,0},0,0),"imu");
    expect(balance_step(&b,0.005f,upright,still,-15,0),"encoder");
    expect(balance_step(&b,0.005f,upright,still,0,NAN),"encoder");
    expect(balance_step(&b,0.005f,upright,(float[]){0,-2.5f,0},0,0),"fall");
    b.pitch = 0.18f;
    expect(balance_step(&b,0.005f,upright,still,0,0),"fall");

    assert(balance_init(&b,&mount,upright));
    assert(!balance_step(&b,0.005f,upright,still,-2,2));
    assert(b.speed[0] > 0 && b.speed[0] == b.speed[1]);
    assert(b.travel[0] > 0 && b.travel[0] == b.travel[1]);
    b.travel[0] = 0.72f;
    expect(balance_step(&b,0.005f,upright,still,0,0),"mismatch");
    b.travel[0] = b.travel[1] = 3.51f;
    expect(balance_step(&b,0.005f,upright,still,0,0),"travel");

    assert(balance_init(&b,&mount,upright));
    b.pitch = -0.15f;
    for (int n=0; n<24; ++n) {
        assert(!balance_step(&b,0.010f,upright,still,0,0));
        assert(b.q[0] == -0.115f && b.q[1] == -0.115f);
    }
    expect(balance_step(&b,0.010f,upright,still,0,0),"saturation");
}

static void recovery_window(int s)
{
    balance_t b;
    assert(balance_init(&b,&mount,upright));
    // Resembles the last 100 ms of the measured push: still leaning, but
    // outward angular rate drops markedly before crossing upright.
    b.pitch = s*0.015f;
    for (int n=0; n<22; ++n) {
        float rate=s*(n<12 ? 0.18f : 0.18f-0.02f*(n-11));
        const float a[]={9.81f,0,9.81f*b.pitch};
        assert(!balance_step(&b,0.005f,a,(float[]){0,rate,0},-s,s));
        assert(fabsf(b.q[0])<=0.115f);
    }
    assert(s*b.q[0]>0.075f);
    // Clipping is continuous across 5 degrees. Commands below the new
    // limit do not consume any of the saturation budget.
    assert(balance_init(&b,&mount,upright));
    for (int n=0; n<24; ++n) {
        b.pitch=s*(n<12 ? 0.08f : 0.10f);
        assert(!balance_step(&b,0.01f,upright,still,0,0));
        assert(s*b.q[0]==0.115f && s*b.q[1]==0.115f);
    }
    for (int n=0; n<40; ++n) {
        b.pitch=s*0.025f;
        assert(!balance_step(&b,0.01f,upright,still,0,0));
        assert(s*b.q[0]>0.075f && b.saturated_s==0);
    }
}

// Small-angle wheeled pendulum, no slip. These illustrative plant parameters
// test feedback signs and settling, not the disturbance limit on the real car.
static void impulse(float m, float v, float rate)
{
    const float h=0.065f, radius=0.04f, M=m+0.24f, mh=m*h;
    const float J=m*(h*h+0.05f*0.05f), determinant=M*J-mh*mh;
    const float dt=0.005f;
    float x=0, pitch=0, peak=0, peak_tilt=0, ax=0, alpha=0;
    float a[]={9.81f,0,0}, gyro[]={0,0,0};
    balance_t b;
    assert(balance_init(&b,&mount,a));
    for (int n=0;n<2400;++n) {
        float w=v/radius-rate;
        const char *fault=balance_step(&b,dt,a,gyro,-w,w);
        if (fault) printf("fault at %d: %s\n",n,fault);
        assert(!fault);
        // A one-sample IMU delay and an accelerometer above the axle.
        gyro[1]=rate;
        a[2]=9.81f*pitch-ax-0.07f*alpha;
        float torque=(0.09f/5.5f)*(12*(b.q[0]+b.q[1])-2*0.06f*w);
        float force=torque/radius, moment=mh*9.81f*pitch-torque;
        ax=(J*force-mh*moment)/determinant;
        alpha=(M*moment-mh*force)/determinant;
        x+=dt*(v+0.5f*dt*ax);
        pitch+=dt*(rate+0.5f*dt*alpha);
        v+=dt*ax;
        rate+=dt*alpha;
        peak=fmaxf(peak,fabsf(x));
        peak_tilt=fmaxf(peak_tilt,fabsf(pitch));
    }
    printf("m=%.2f x_peak=%.4f x_end=%.4f peak_rad=%.4f v_final=%.4f\n",m,peak,x,peak_tilt,v);
    fflush(stdout);
    assert(peak>0.001f && fabsf(x)<0.15f*peak && fabsf(v)<0.005f && fabsf(pitch)<0.002f);
}

int main(void)
{
    signs();
    guards();
    for (int s=-1; s<=1; s+=2) {
        recovery_window(s);
        impulse(0.75f,s*0.05f,0);
        impulse(1.5f,s*0.05f,0);
        impulse(0.75f,0,s*0.12f);
        impulse(1.5f,0,s*0.12f);
    }
    puts("Balance orientation, electrical angle, wheel signs and stop guards passed.");
    return 0;
}
