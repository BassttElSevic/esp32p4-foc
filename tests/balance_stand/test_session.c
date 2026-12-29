// Exercise the actual RAM session and controller with simulated time and I/O.
// The synthetic pitch response checks feedback direction, not vehicle stability.
#include <assert.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include "p4_devices.h"
#include "p4_panel.h"

typedef int TickType_t;
typedef struct { int baud_rate, data_bits, parity, stop_bits, source_clk; } uart_config_t;
enum { UART_NUM_0, UART_DATA_8_BITS, UART_PARITY_DISABLE, UART_STOP_BITS_1,
       UART_SCLK_DEFAULT, UART_PIN_NO_CHANGE };
#define pdMS_TO_TICKS(x) (x)
#define vTaskDelay(x) ((void)0)
#define gpio_input_enable(...) ESP_OK
#define uart_param_config(port, config) ((void)(config), ESP_OK)
#define uart_set_pin(...) ESP_OK
#define uart_driver_install(...) ESP_OK
#define uart_flush_input(...) ((void)0)

static int64_t now, enabled_at, ping_at;
static int en[2], outputs, reports;
static float pitch, rate, drive;
static const char *command, *scenario;
static int64_t esp_timer_get_time(void) { return now; }
static int xTaskGetTickCount(void) { return (int)(now/1000); }
static void vTaskDelayUntil(int *tick, int ms)
{
    *tick+=ms;
    now=(int64_t)*tick*1000;
    assert(now<20000000);
    if (enabled_at && strcmp(scenario,"align")) {
        if (outputs==100) rate+=0.08f;
        rate+=0.005f*(10*pitch-120*drive);
        pitch+=0.005f*rate;
    }
}
static int gpio_get_level(int pin)
{
    if (pin==4) return !enabled_at || now-enabled_at<16000000;
    return en[pin==33];
}
static int uart_read_bytes(int port, uint8_t *c, int len, int wait)
{
    (void)port; (void)len; (void)wait;
    if (*command) { *c=*command++; return 1; }
    if (!strcmp(scenario,"loss") && enabled_at && now-enabled_at>4000000) return 0;
    if (now-ping_at<40000) return 0;
    ping_at=now;
    *c='.';
    return 1;
}
static int uart_tx_chars(int port, const char *line, int n);
#include "../../firmware/balance-stand/main/main.c"

static int uart_tx_chars(int port, const char *line, int n)
{
    (void)port;
    assert(gates(1) && strstr(line," EN=1,1"));
    ++reports;
    return (int)fwrite(line,1,n,stdout);
}
esp_err_t p4_devices_init(void) { return ESP_OK; }
esp_err_t p4_panel_init(void) { return ESP_OK; }
esp_err_t p4_panel_show(p4_rgb_t a,p4_rgb_t b) { (void)a; (void)b; return ESP_OK; }
esp_err_t p4_devices_set_gyro_bias(const float bias[3]) { (void)bias; return ESP_OK; }
uint8_t p4_devices_imu_id(void) { return 0x70; }
void p4_devices_stop(void) { en[0]=en[1]=0; }
esp_err_t p4_wheel_enable(p4_wheel_id_t i)
{
    en[i]=1;
    now+=2000;
    enabled_at=now;
    return ESP_OK;
}
esp_err_t p4_wheel_read(p4_wheel_id_t i, p4_wheel_sample_t *w)
{
    (void)i;
    *w=(p4_wheel_sample_t){.timestamp_us=now,.speed_valid=true};
    if (!strcmp(scenario,"current") && enabled_at && now-enabled_at>4000000)
        w->current_ma[0]=600;
    return ESP_OK;
}
esp_err_t p4_devices_read_imu_fresh(p4_imu_sample_t *s)
{
    *s=(p4_imu_sample_t){.timestamp_us=now,
        .accel_m_s2={9.81f*cosf(pitch),0,9.81f*sinf(pitch)},.gyro_rad_s={0,rate,0}};
    return ESP_OK;
}
esp_err_t p4_wheel_set_dq(p4_wheel_id_t i,float angle,float d,float q)
{
    (void)i; (void)angle; (void)d;
    assert(gates(1) && fabsf(q)<=0.075f);
    if (outputs==100 && strcmp(scenario,"align")) assert(q>0);
    drive=q;
    ++outputs;
    return ESP_OK;
}

int main(int argc,char **argv)
{
    assert(argc==2);
    scenario=argv[1];
    command=!strcmp(scenario,"align") ? "ALIGN\n" :
            !strcmp(scenario,"hold") ? "HOLD 0 0 0 1 0 1 0 0 0 0 0\n" :
            "STAND 0 0 0 1 0 1 0 0 0 0 0\n";
    app_main();
    assert(gates(0) && enabled_at);
    if (!strcmp(scenario,"align")) {
        assert(!reports && count==799 && now-enabled_at==4000000);
    } else if (!strcmp(scenario,"loss") || !strcmp(scenario,"current")) {
        assert(now-enabled_at>4000000 && now-enabled_at<=4210000);
    } else {
        assert(now-enabled_at==16000000 && reports==31 && fabsf(pitch)<0.0001f);
        assert(count==(!strcmp(scenario,"hold") ? 0 : TRACE_SIZE));
    }
}
