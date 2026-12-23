// One RAM session, one command. No motor output on reset or on sensor-only paths.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "p4_devices.h"
#include "p4_panel.h"
#include "control.h"

enum { EN1=28, EN2=33, BUTTON=4, PERIOD_MS=5, STAND_US=3000000, ALIGN_US=4000000 };
static const float tau = 6.28318530718f;
static int64_t last_ping;
static float peak[2];
static int max_dt;
static p4_sample_t frame;
static TickType_t tick;
static int64_t last;

typedef struct {
    int64_t us;
    uint16_t raw[2];
    float a[3], g[3], angle, rate, q[2], amps[2];
} record_t;
enum { TRACE_MAX=1700, HOLD_FRAMES=3000/PERIOD_MS };
static record_t trace[TRACE_MAX];
static int count, oldest;
static int capacity=TRACE_MAX;

static bool gates(int level)
{
    return gpio_get_level(EN1)==level && gpio_get_level(EN2)==level;
}

static void light(p4_rgb_t c)
{
    p4_panel_show(c,c);
}

static bool link_ok(void)
{
    uint8_t c;
    int64_t now=esp_timer_get_time();
    if (!gpio_get_level(BUTTON) || now-last_ping > 200000) return false;
    for (int i=0; i<8 && uart_read_bytes(UART_NUM_0,&c,1,0)==1; ++i) {
        if (c!='.') return false;
        last_ping=now;
    }
    return true;
}

static void begin_sampling(void)
{
    tick=xTaskGetTickCount();
    last=0;
}

static const char *sample(int enabled, float *dt)
{
    vTaskDelayUntil(&tick,pdMS_TO_TICKS(PERIOD_MS));
    if (!link_ok()) return "abort";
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
    if (!link_ok() || !gates(enabled)) return "abort";
    return NULL;
}

static void record(int64_t us, const balance_t *b, float phase)
{
    // Finite runs retain the original prefix. Only HOLD overwrites old frames.
    if (count==TRACE_MAX) return;
    record_t *r=&trace[(oldest+count)%capacity];
    if (count==capacity) oldest=(oldest+1)%capacity;
    else ++count;
    r->us=us;
    r->angle=b ? b->pitch : phase;
    r->rate=b ? b->rate : 0;
    memcpy(r->a,frame.imu.accel_m_s2,sizeof(r->a));
    memcpy(r->g,frame.imu.gyro_rad_s,sizeof(r->g));
    for(int i=0;i<2;++i) {
        const p4_wheel_sample_t *w=&frame.wheel[i];
        r->raw[i]=w->raw_angle;
        r->q[i]=b ? b->q[i] : 0;
        r->amps[i]=sqrtf(2.0f/3.0f*dot(w->current_ma,w->current_ma));
    }
}

static const char *stationary(float up[3])
{
    float bias[3]={0}, first[3]={0}, dt;
    int start[2]={0};
    begin_sampling();
    for (int n=0; n<200; ++n) {
        const char *err=sample(0,&dt);
        if (err) return err;
        float *a=frame.imu.accel_m_s2, *g=frame.imu.gyro_rad_s;
        if (!(dot(g,g)<0.08f*0.08f && fabsf(sqrtf(dot(a,a))-9.81f)<0.65f)) return "not_still";
        if (!n) memcpy(first,a,sizeof(first));
        for (int k=0;k<3;++k) {
            if (fabsf(a[k]-first[k])>0.30f) return "motion";
            bias[k]+=g[k]/200;
            up[k]+=a[k]/200;
        }
        for (int i=0;i<2;++i) {
            int raw=frame.wheel[i].raw_angle;
            if (!n) start[i]=raw;
            int d=(raw-start[i]+6144)%4096-2048;
            if (d < -12 || d > 12) return "wheel_motion";
        }
    }
    if (p4_devices_set_gyro_bias(bias)!=ESP_OK) return "bias";
    printf("STATIC id=%02x a=%.4f,%.4f,%.4f bias=%.5f,%.5f,%.5f raw=%d,%d dt_max=%d\n",
            p4_devices_imu_id(),up[0],up[1],up[2],bias[0],bias[1],bias[2],
            frame.wheel[0].raw_angle,frame.wheel[1].raw_angle,max_dt);
    return NULL;
}

// Do not treat a hand-held chassis as a zero-rate reference. Use the previously
// measured offsets and wait for a short interval close to the calibrated pose.
static const char *wait_upright(mounting_t *m, float a[3])
{
    int good=0, best=0;
    float dt, speed[2]={0}, closest=180, origin[3]={0}, sum[3]={0};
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
        if (!good) {
            memcpy(origin,a,sizeof(origin));
            memset(sum,0,sizeof(sum));
        }
        float variation=0;
        for (int i=0;i<3;++i) {
            variation+=(a[i]-origin[i])*(a[i]-origin[i]);
            sum[i]+=a[i];
        }
        good=upright && slow && variation<0.16f*0.16f ? good+1 : 0;
        if (good>best) best=good;
        if (good>=50 && dot(g,g)<0.10f*0.10f) {
            // Local trim only for this attempt, within the measured upright cone.
            float length=sqrtf(dot(sum,sum));
            for (int i=0;i<3;++i) m->up[i]=sum[i]/length;
            printf("TRIM delta_deg=%.2f up=%.4f,%.4f,%.4f\n",distance,m->up[0],m->up[1],m->up[2]);
            return NULL;
        }
    }
    printf("WAIT closest_deg=%.2f stable_ms=%d\n",closest,best*PERIOD_MS);
    return "upright";
}

// One short FIFO write twice per second. Dump the ring only after both gates are off.
static bool report_live(const balance_t *b, int64_t us)
{
    char line[120];
    int n=snprintf(line,sizeof(line),
        "LIVE ms=%lld tilt_mdeg=%d travel_mrad=%d,%d peak_mA=%d,%d pos_mrad=%d EN=%d,%d\n",
        (long long)(us/1000),(int)(b->pitch*360000/tau),
        (int)(1000*b->travel[0]),(int)(1000*b->travel[1]),
        (int)peak[0],(int)peak[1],(int)(1000*b->position),gpio_get_level(EN1),gpio_get_level(EN2));
    return n>0 && n<(int)sizeof(line) && uart_tx_chars(UART_NUM_0,line,n)==n;
}

static const char *powered(const mounting_t *m, const float up[3], bool hold)
{
    if (hold && !m) return "params";
    if (hold) capacity=HOLD_FRAMES;
    balance_t b={0};
    if (m && !balance_init(&b,m,up)) return "upright";
    float dt;
    begin_sampling();
    const char *err=sample(0,&dt);
    if (err) return err;
    balance_t instant;
    if (m && (!balance_init(&instant,m,frame.imu.accel_m_s2) ||
              fabsf(instant.pitch-b.pitch)>0.014f ||
              dot(frame.imu.gyro_rad_s,frame.imu.gyro_rad_s)>0.0144f)) return "start_pose";
    if (p4_wheel_enable(P4_M1)!=ESP_OK || p4_wheel_enable(P4_M2)!=ESP_OK) return "enable";
    if (!gates(1) || !link_ok()) return "abort";
    int64_t start=esp_timer_get_time();
    int64_t next_report=500000;
    light(m ? (p4_rgb_t){0,18,0} : (p4_rgb_t){18,7,0});
    // Both neutral PWM frames cost two scheduler ticks each.
    tick+=pdMS_TO_TICKS(4);
    for (;;) {
        err=sample(1,&dt);
        if (err) return err;
        int64_t us=last-start;
        if (!hold && us >= (m ? STAND_US : ALIGN_US)) return "timer";
        float phase=0, d=0;
        if (m) {
            err=balance_step(&b,dt,frame.imu.accel_m_s2,frame.imu.gyro_rad_s,
                             frame.wheel[0].speed_rad_s,frame.wheel[1].speed_rad_s);
            if (err) {
                record(us,&b,0);
                return err;
            }
        } else {
            float t=us*1e-6f;
            phase=t<0.6f ? 0 : t<2.0f ? tau*(t-0.6f)/1.4f :
                  t<2.2f ? tau : t<3.6f ? tau*(3.6f-t)/1.4f : 0;
            d=0.075f*fminf(t/0.18f,1);
            if (dot(frame.imu.gyro_rad_s,frame.imu.gyro_rad_s)>0.25f) return "fixture";
            for (int i=0;i<2;++i)
                if (fabsf(frame.wheel[i].speed_rad_s)>23) return "align_speed";
        }
        for (int i=0;i<2;++i) {
            float angle=m ? electrical(i,frame.wheel[i].angle_rad,m->zero[i]) : phase;
            if (p4_wheel_set_dq(i,angle,d,m ? b.q[i] : 0)!=ESP_OK) return "pwm";
        }
        record(us,m ? &b : NULL,phase);
        if (hold && us>=next_report) {
            if (!report_live(&b,us)) return "telemetry";
            next_report+=500000;
        }
    }
}

static const char *passive(void)
{
    light((p4_rgb_t){0,0,20});
    puts("ROCK EN=0,0");
    begin_sampling();
    int64_t start=esp_timer_get_time();
    int64_t trigger=0;
    for (int n=0;n<30000;n++) {
        float dt;
        const char *err=sample(0,&dt);
        if (err) return err;
        if (!trigger && dot(frame.imu.gyro_rad_s,frame.imu.gyro_rad_s)>0.0064f)
            trigger=last;
        if (!(n%4)) {
            // Keep the initial upright sample, then capture from the first tilt.
            if (count<8 || trigger) record(last-start,NULL,0);
        }
        if (trigger && last-trigger>=8000000) return "passive";
    }
    return "no_motion";
}

static const char *session(char *cmd)
{
    mounting_t m;
    float bias[3];
    bool hold=!strncmp(cmd,"HOLD ",5);
    bool stand=hold || !strncmp(cmd,"STAND ",6);
    if (stand) {
        char tail;
        if (sscanf(cmd+(hold ? 5 : 6),"%f %f %f %f %f %f %f %f %f %f %f%c",&m.zero[0],&m.zero[1],
                   &m.axis[0],&m.axis[1],&m.axis[2],&m.up[0],&m.up[1],&m.up[2],
                   &bias[0],&bias[1],&bias[2],&tail)!=11)
            return "params";
        if (!(dot(bias,bias)<0.0064f) || p4_devices_set_gyro_bias(bias)!=ESP_OK) return "bias";
    } else if (strcmp(cmd,"ALIGN") && strcmp(cmd,"CHECK") && strcmp(cmd,"AXIS")) return "command";
    light((p4_rgb_t){10,0,12});
    float up[3]={0};
    const char *err=stand ? wait_upright(&m,up) : stationary(up);
    if (err) return err;
    if (!strcmp(cmd,"CHECK")) return "checked";
    if (!strcmp(cmd,"AXIS")) return passive();
    return powered(stand ? &m : NULL,up,hold);
}

void app_main(void)
{
    if (p4_devices_init()!=ESP_OK || gpio_input_enable(EN1)!=ESP_OK ||
        gpio_input_enable(EN2)!=ESP_OK || !gates(0) || p4_panel_init()!=ESP_OK) {
        p4_devices_stop();
        puts("INIT failed");
        return;
    }
    const uart_config_t uart={.baud_rate=115200,.data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE,.stop_bits=UART_STOP_BITS_1,.source_clk=UART_SCLK_DEFAULT};
    if (uart_param_config(UART_NUM_0,&uart)!=ESP_OK ||
        uart_set_pin(UART_NUM_0,37,38,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK ||
        uart_driver_install(UART_NUM_0,512,0,0,NULL,0)!=ESP_OK) return;
    light((p4_rgb_t){0,5,5});
    uart_flush_input(UART_NUM_0);
    puts("BALANCE READY EN=0,0");
    char cmd[144]={0};
    for (size_t n=0;n<sizeof(cmd)-1;++n) {
        uint8_t c;
        if (uart_read_bytes(UART_NUM_0,&c,1,pdMS_TO_TICKS(4000))!=1) return;
        if (c=='\n') {
            last_ping=esp_timer_get_time();
            const char *reason=session(cmd);
            p4_devices_stop();
            printf("OFF %s EN=%d,%d samples=%d peak_mA=%.1f,%.1f dt_max=%d\n",
                reason,gpio_get_level(EN1),gpio_get_level(EN2),count,peak[0],peak[1],max_dt);
            light((p4_rgb_t){12,0,0});
            for (int i=0;i<count;++i) {
                if (!(i%8)) vTaskDelay(1);  // Let IDLE0 run during the post-stop UART dump.
                const record_t *r=&trace[(oldest+i)%capacity];
                printf("D,%lld,%u,%u,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.1f,%.1f\n",
                    (long long)r->us,r->raw[0],r->raw[1],r->a[0],r->a[1],r->a[2],r->g[0],r->g[1],r->g[2],
                    r->angle,r->rate,r->q[0],r->q[1],r->amps[0],r->amps[1]);
            }
            puts("DONE");
            return;
        }
        if (c<32 || c>126) return;
        cmd[n]=(char)c;
    }
}
