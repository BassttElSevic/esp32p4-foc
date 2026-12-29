// Offline balance for a single calibrated vehicle. Reset required after any stop.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_mac.h"
#include "calibration.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "p4_devices.h"
#include "p4_panel.h"
#include "control.h"

enum { EN1=28, EN2=33, BUTTON=4, PERIOD_MS=5 };
static const float tau = 6.28318530718f;
static float peak[2];
static int max_dt;
static p4_sample_t frame;
static TickType_t tick;
static int64_t last;

enum { TRACE_SIZE = 2000 / PERIOD_MS };
typedef struct {
    int64_t us;
    float pitch, rate, target_pitch, ground_speed, speed_integral, q[2];
} trace_row_t;
static trace_row_t trace[TRACE_SIZE];
static int trace_next, trace_count;

static bool gates(int level)
{
    return gpio_get_level(EN1)==level && gpio_get_level(EN2)==level;
}

// Only record completed updates. Failed steps can leave the previous q in b.
static void record_step(int64_t us, const balance_t *b)
{
    trace[trace_next]=(trace_row_t){
        .us=us, .pitch=b->pitch, .rate=b->rate, .target_pitch=b->target_pitch,
        .ground_speed=b->ground_speed, .speed_integral=b->speed_integral,
        .q={b->q[0],b->q[1]}
    };
    trace_next=(trace_next+1)%TRACE_SIZE;
    if (trace_count<TRACE_SIZE) ++trace_count;
}

static void dump_trace(void)
{
    if (!trace_count || !gates(0)) return;
    printf("TRACE samples=%d t0=enabled completed_updates_only\n",trace_count);
    puts("T,t_us,pitch_rad,rate_rad_s,target_pitch_rad,ground_speed_rad_s,speed_integral_rad,q1_ratio,q2_ratio");
    int first=(trace_next+TRACE_SIZE-trace_count)%TRACE_SIZE;
    for (int i=0;i<trace_count;++i) {
        if (!(i%8)) vTaskDelay(1);
        const trace_row_t *r=&trace[(first+i)%TRACE_SIZE];
        printf("T,%lld,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
               (long long)r->us,r->pitch,r->rate,r->target_pitch,r->ground_speed,
               r->speed_integral,r->q[0],r->q[1]);
    }
    puts("TRACE END");
}

static void light(p4_rgb_t c)
{
    p4_panel_show(c,c);
}

// Require a fresh press after a stable release. A stuck button cannot arm.
static bool arm(void)
{
    int released=0;
    int64_t since=0;
    bool ready=false;
    for (;;) {
        p4_panel_sample_t panel;
        if (!gates(0) || p4_panel_poll(&panel)!=ESP_OK) return false;
        int64_t now=esp_timer_get_time();
        if (released<100) {
            released=gpio_get_level(BUTTON) && !panel.pressed ? released+1 : 0;
        } else if (panel.pressed) {
            if (!since) since=now;
            if (now-since>5000000) return false;
            if (!ready && now-since>=2000000) {
                ready=true;
                light((p4_rgb_t){16,8,0});
            }
        } else if (ready) {
            return gpio_get_level(BUTTON)!=0;
        } else {
            since=0;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

static void begin_sampling(void)
{
    tick=xTaskGetTickCount();
    last=0;
}

static const char *sample(int enabled, float *dt)
{
    vTaskDelayUntil(&tick,pdMS_TO_TICKS(PERIOD_MS));
    if (!gpio_get_level(BUTTON)) return "abort";
    if (!gates(enabled)) return "gate";
    for (int i=0; i<2; ++i) {
        p4_wheel_sample_t *w=&frame.wheel[i];
        if (p4_wheel_read(i,w)!=ESP_OK) return i ? "M2" : "M1";
        if (last && !w->speed_valid) return "speed";
        for (int p=0; p<3; ++p) {
            float ma=fabsf(w->current_ma[p]);
            peak[i]=fmaxf(peak[i],ma);
            if (!(ma < (enabled ? 600 : 100))) return "current";
        }
    }
    if (p4_devices_read_imu_fresh(&frame.imu)!=ESP_OK) return "imu_read";
    int64_t now=frame.imu.timestamp_us;
    int elapsed=last ? (int)(now-last) : PERIOD_MS*1000;
    if (elapsed>max_dt) max_dt=elapsed;
    *dt=elapsed*1e-6f;
    last=now;
    if (elapsed<=0 || elapsed>12000 || now-frame.wheel[0].timestamp_us>6000) return "timeout";
    if (!gpio_get_level(BUTTON) || !gates(enabled)) return "abort";
    return NULL;
}

// Do not treat a hand-held chassis as a zero-rate reference. Use the previously
// measured offsets and wait for a short interval close to the calibrated pose.
static const char *wait_upright(const mounting_t *m, float a[3])
{
    int good=0, best=0;
    float dt, speed[2]={0}, closest=180, origin[3]={0};
    begin_sampling();
    for (int n=0;n<1600;++n) {
        const char *err=sample(0,&dt);
        if (err) return err;
        const float *g=frame.imu.gyro_rad_s;
        for (int j=0;j<3;++j) {
            float x=frame.imu.accel_m_s2[j];
            a[j]=n ? a[j]+dt/(0.035f+dt)*(x-a[j]) : x;
        }
        for (int i=0;i<2;++i) {
            float w=frame.wheel[i].speed_rad_s;
            speed[i]+=dt/(0.025f+dt)*(w-speed[i]);
        }
        float norm=sqrtf(dot(a,a));
        float distance=acosf(fminf(1,fmaxf(-1,dot(a,m->up)/norm)))*360/tau;
        closest=fminf(closest,distance);
        bool upright=distance<5.0f && fabsf(norm-9.81f)<0.55f &&
                     fabsf(dot(a,m->axis)/norm-dot(m->up,m->axis))<0.05f;
        bool slow=dot(g,g)<0.20f*0.20f && fabsf(speed[0])<0.75f && fabsf(speed[1])<0.75f;
        if (!good) memcpy(origin,a,sizeof(origin));
        float variation=0;
        for (int i=0;i<3;++i) {
            variation+=(a[i]-origin[i])*(a[i]-origin[i]);
        }
        good=upright && slow && variation<0.16f*0.16f ? good+1 : 0;
        if (good>best) best=good;
        // The hand-held pose initializes the filter, never the equilibrium.
        balance_t pose;
        if (good>=50 && dot(g,g)<0.10f*0.10f && balance_init(&pose,m,a)) {
            printf("FIXED pitch_deg=%.2f\n",pose.pitch*360/tau);
            return NULL;
        }
    }
    printf("WAIT closest_deg=%.2f stable_ms=%d\n",closest,best*PERIOD_MS);
    return "upright";
}


static const char *run(void)
{
    const mounting_t mount=VEHICLE_MOUNT;
    const float bias[3]=VEHICLE_BIAS;
    if (!(dot(bias,bias)<0.0064f) || p4_devices_set_gyro_bias(bias)!=ESP_OK) return "bias";
    light((p4_rgb_t){0,5,5});
    puts("OFFLINE READY EN=0,0");
    puts("CASCADE PI-PD");
    if (!arm()) return "arm";
    light((p4_rgb_t){10,0,12});
    float up[3],dt;
    const char *err=wait_upright(&mount,up);
    if (err) return err;
    balance_t b,instant;
    if (!balance_init(&b,&mount,up)) return "upright";
    begin_sampling();
    err=sample(0,&dt);
    if (err) return err;
    if (!balance_init(&instant,&mount,frame.imu.accel_m_s2) ||
        fabsf(instant.pitch-b.pitch)>0.014f ||
        dot(frame.imu.gyro_rad_s,frame.imu.gyro_rad_s)>0.0144f) return "start_pose";
    if (!gpio_get_level(BUTTON) || p4_wheel_enable(P4_M1)!=ESP_OK ||
        !gpio_get_level(BUTTON) || p4_wheel_enable(P4_M2)!=ESP_OK) return "enable";
    if (!gates(1) || !gpio_get_level(BUTTON)) return "abort";
    const int64_t start=esp_timer_get_time();
    light((p4_rgb_t){0,18,0});
    tick+=pdMS_TO_TICKS(4);
    for (;;) {
        err=sample(1,&dt);
        if (err) return err;
        err=balance_step(&b,dt,frame.imu.accel_m_s2,frame.imu.gyro_rad_s,
                         frame.wheel[0].speed_rad_s,frame.wheel[1].speed_rad_s);
        if (err) return err;
        for (int i=0;i<2;++i) {
            if (!gpio_get_level(BUTTON)) return "stop";
            float angle=electrical(i,frame.wheel[i].angle_rad,mount.zero[i]);
            if (p4_wheel_set_dq(i,angle,0,b.q[i])!=ESP_OK) return "pwm";
        }
        record_step(last-start,&b);
    }
}

void app_main(void)
{
    const uint8_t expected[6]=VEHICLE_MAC;
    uint8_t mac[6];
    if (p4_devices_init()!=ESP_OK || gpio_input_enable(EN1)!=ESP_OK ||
        gpio_input_enable(EN2)!=ESP_OK || !gates(0) || p4_panel_init()!=ESP_OK ||
        p4_devices_imu_id()!=VEHICLE_IMU || esp_efuse_mac_get_default(mac)!=ESP_OK ||
        memcmp(mac,expected,sizeof(mac))!=0) {
        p4_devices_stop();
        puts("INIT failed");
        return;
    }
    const char *reason=run();
    p4_devices_stop();
    light((p4_rgb_t){12,0,0});
    printf("OFF %s EN=%d,%d peak_mA=%.1f,%.1f dt_max=%d\n",reason,
           gpio_get_level(EN1),gpio_get_level(EN2),peak[0],peak[1],max_dt);
    dump_trace();
}
