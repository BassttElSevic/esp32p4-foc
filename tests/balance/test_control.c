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
    for (int s=-1; s<=1; s+=2) {
        // Bracket the 5 degree capture range on both sides.
        assert(!balance_init(&b,&mount,(float[]){9.81f,0,s*0.87f}));
        assert(balance_init(&b,&mount,(float[]){9.81f,0,s*0.85f}));
        assert(b.start_pitch == b.pitch && b.position == 0);
        b.pitch = s*0.259f;
        assert(!balance_step(&b,0.005f,upright,still,0,0));
        b.pitch = s*0.262f;
        expect(balance_step(&b,0.005f,upright,still,0,0),"fall");
    }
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
    assert(balance_init(&b,&mount,upright));
    const char *fault = NULL;
    for (int n=0; !fault && n<20; ++n)
        fault = balance_step(&b,0.005f,upright,still,0,9);
    expect(fault,"overspeed");
}

static void wheel_feedback(int s)
{
    balance_t b;
    assert(balance_init(&b,&mount,upright));
    // Rotation of the chassis around stationary wheels is not ground travel.
    const float a[] = {9.81f,0,s*0.00981f};
    assert(!balance_step(&b,0.005f,a,(float[]){0,s*0.2f,0},s*0.2f,-s*0.2f));
    assert(fabsf(b.position)<1e-6f);

    assert(balance_init(&b,&mount,upright));
    for (int n=0; n<400; ++n)
        assert(!balance_step(&b,0.005f,upright,still,-s*2,s*2));
    assert(s*b.speed[0] > 0 && b.speed[0] == b.speed[1]);
    assert(s*b.travel[0] > 3.5f && b.travel[0] == b.travel[1]);

    // Separate position trim from speed trim: stopped, but one wheel is ahead.
    assert(balance_init(&b,&mount,upright));
    b.travel[0] = s*0.5f;
    b.travel[1] = -s*0.5f;
    assert(!balance_step(&b,0.005f,upright,still,0,0));
    assert(s*(b.q[1]-b.q[0]) > 0);
    // Even while catching at the voltage limit, the leading wheel backs off.
    b.pitch = s*0.1f;
    assert(!balance_step(&b,0.005f,upright,still,0,0));
    assert(s*b.q[1] == 0.115f && s*b.q[0] < 0.115f && s*b.q[0] > 0);
    assert(balance_init(&b,&mount,upright));
    for (int n=0; n<20; ++n)
        assert(!balance_step(&b,0.005f,upright,still,-s*3,-s*3));
    assert(s*(b.q[1]-b.q[0]) > 0);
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
    assert(s*b.q[0]>0);
    // Sustained clipping for a full second must not latch a stop or wind up.
    assert(balance_init(&b,&mount,upright));
    b.pitch = s*0.15f;
    const float a[]={9.81f*cosf(b.pitch),0,9.81f*sinf(b.pitch)};
    for (int n=0; n<200; ++n) {
        assert(!balance_step(&b,0.005f,a,still,0,0));
        assert(s*b.q[0]==0.115f && s*b.q[1]==0.115f);
    }
    b.pitch = -s*0.01f;
    assert(!balance_step(&b,0.005f,upright,still,0,0));
    assert(s*b.q[0] < 0 && fabsf(b.q[0]) < 0.115f && b.q[0] == b.q[1]);
}

// Small-angle wheeled pendulum, no slip. These illustrative plant parameters
// test feedback signs and settling, not the disturbance limit on the real car.
static void impulse(float m, float v, float rate, float asymmetry)
{
    const float h=0.065f, radius=0.04f, M=m+0.24f, mh=m*h;
    const float J=m*(h*h+0.05f*0.05f), determinant=M*J-mh*mh;
    const float dt=0.005f;
    const float half_track=0.075f, yaw_inertia=m*0.05f*0.05f+0.24f*half_track*half_track;
    float yaw_rate=0, yaw=0, peak_yaw=0;
    float x=0, pitch=0, peak=0, peak_tilt=0, ax=0, alpha=0;
    float a[]={9.81f,0,0}, gyro[]={0,0,0};
    balance_t b;
    assert(balance_init(&b,&mount,a));
    for (int n=0;n<2400;++n) {
        float w=v/radius-rate;
        float dw=yaw_rate*half_track/radius;
        const char *fault=balance_step(&b,dt,a,gyro,-(w+dw),w-dw);
        if (fault) printf("fault at %d: %s\n",n,fault);
        assert(!fault);
        // A one-sample IMU delay and an accelerometer above the axle.
        gyro[1]=rate;
        a[2]=9.81f*pitch-ax-0.07f*alpha;
        // A mismatch in torque per volt excites the differential wheel dynamics.
        float t1=(0.09f/5.5f)*(1+asymmetry)*(12*b.q[0]-0.06f*(w+dw));
        float t2=(0.09f/5.5f)*(1-asymmetry)*(12*b.q[1]-0.06f*(w-dw));
        float yaw_accel=(t1-t2)*half_track/(radius*yaw_inertia);
        yaw+=dt*(yaw_rate+0.5f*dt*yaw_accel);
        yaw_rate+=dt*yaw_accel;
        peak_yaw=fmaxf(peak_yaw,fabsf(yaw));
        float torque=t1+t2;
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
    if (asymmetry) {
        printf("gain skew=%.2f yaw_peak=%.5f yaw_end=%.5f\n",asymmetry,peak_yaw,yaw);
        assert(peak_yaw>1e-4f && fabsf(yaw)<0.15f*peak_yaw && fabsf(yaw_rate)<0.005f);
    }
}

int main(void)
{
    signs();
    guards();
    for (int s=-1; s<=1; s+=2) {
        wheel_feedback(s);
        recovery_window(s);
        impulse(0.75f,s*0.05f,0,0);
        impulse(1.5f,s*0.05f,0,0);
        impulse(0.75f,0,s*0.12f,0);
        impulse(1.5f,0,s*0.12f,0);
        impulse(0.75f,0.05f,0,s*0.1f);
    }
    puts("Balance orientation, electrical angle, wheel trim, limits and recovery passed.");
    return 0;
}
