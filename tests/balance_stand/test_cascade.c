#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "control.h"

// Same illustrative small-angle, no-slip plant as tests/balance/test_control.c.
// Test the physical velocity and pitch, independently of the estimated state.
static int recover(float mass, float initial_v, float initial_rate, float skew)
{
    const float dt=0.005f, radius=0.04f, half_track=0.075f, h=0.065f;
    const float M=mass+0.24f, mh=mass*h, J=mass*(h*h+0.05f*0.05f);
    const float det=M*J-mh*mh, yaw_J=mass*0.05f*0.05f+0.24f*half_track*half_track;
    float v=initial_v, rate=initial_rate, pitch=0, yaw_rate=0, ax=0, alpha=0;
    float tail_v=0, tail_pitch=0, tail_rate=0;
    float a[]={9.81f,0,0}, gyro[]={0,0,0};
    const mounting_t mount={.axis={0,1,0},.up={1,0,0}};
    balance_t b;
    assert(balance_init(&b,&mount,a));
    for (int n=0; n<2400; ++n) {
        const float w=v/radius-rate, dw=yaw_rate*half_track/radius;
        const char *fault=balance_step(&b,dt,a,gyro,-(w+dw),w-dw);
        if (fault) {
            fprintf(stderr,"m=%.2f v0=%.3f rate0=%.3f skew=%+.2f: %s at %.3f s\n",
                    mass,initial_v,initial_rate,skew,fault,n*dt);
            return 1;
        }
        assert(fabsf(b.q[0])<=0.075f && fabsf(b.q[1])<=0.075f);

        // One sample of IMU delay, with the accelerometer 7 cm above the axle.
        gyro[1]=rate;
        a[2]=9.81f*pitch-ax-0.07f*alpha;
        const float t1=(0.09f/5.5f)*(1+skew)*(12*b.q[0]-0.06f*(w+dw));
        const float t2=(0.09f/5.5f)*(1-skew)*(12*b.q[1]-0.06f*(w-dw));
        yaw_rate+=dt*(t1-t2)*half_track/(radius*yaw_J);
        const float force=(t1+t2)/radius, moment=mh*9.81f*pitch-(t1+t2);
        ax=(J*force-mh*moment)/det;
        alpha=(M*moment-mh*force)/det;
        pitch+=dt*(rate+0.5f*dt*alpha);
        v+=dt*ax;
        rate+=dt*alpha;
        assert(isfinite(v) && isfinite(pitch) && isfinite(rate));

        // Require settling throughout the final second, not just at a zero crossing.
        if (n>=2200) {
            tail_v=fmaxf(tail_v,fabsf(v));
            tail_pitch=fmaxf(tail_pitch,fabsf(pitch));
            tail_rate=fmaxf(tail_rate,fabsf(rate));
        }
    }
    if (tail_v>=0.005f || tail_pitch>=0.002f || tail_rate>=0.01f) {
        fprintf(stderr,"m=%.2f v0=%.3f rate0=%.3f skew=%+.2f: tail maxima "
                       "v=%.6f m/s pitch=%.6f rad rate=%.6f rad/s\n",
                mass,initial_v,initial_rate,skew,tail_v,tail_pitch,tail_rate);
        return 1;
    }
    return 0;
}

int main(void)
{
    int failures=0;
    for (int m=1; m<=2; ++m)
        for (int s=-1; s<=1; s+=2)
            for (int k=-1; k<=1; ++k) {
                failures+=recover(m*0.75f,s*0.05f,0,k*0.10f);
                failures+=recover(m*0.75f,0,s*0.12f,k*0.10f);
            }
    printf("Closed-loop recovery: %d/24 cases passed.\n",24-failures);
    return failures!=0;
}
