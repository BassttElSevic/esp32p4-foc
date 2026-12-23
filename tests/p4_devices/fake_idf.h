#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef int esp_err_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_INVALID_ARG, ESP_ERR_INVALID_STATE,
       ESP_ERR_INVALID_RESPONSE, ESP_ERR_NOT_FOUND, ESP_ERR_TIMEOUT };
#define ESP_LOGE(tag,...) ((void)(tag))
#define ESP_RETURN_ON_ERROR(call, tag, ...) do { int rc_ = (call); (void)(tag); if (rc_) return rc_; } while (0)
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(l) assert(++*(l) == 1)
#define portEXIT_CRITICAL(l) assert(--*(l) == 0)
#define pdMS_TO_TICKS(t) (t)
static int64_t clock_us;
static int64_t esp_timer_get_time(void) { return clock_us; }
static void vTaskDelay(unsigned ticks) { clock_us += ticks * 1000; }
typedef void (*esp_timer_handle_t)(void *);
typedef struct { esp_timer_handle_t callback; const char *name; } esp_timer_create_args_t;
static esp_timer_handle_t tick;
#define esp_timer_create(cfg,h) (*(h)=(cfg)->callback, ESP_OK)
#define esp_timer_start_periodic(h,t) (tick=(h), ESP_OK)
#define esp_timer_stop_blocking(h,timeout) (tick=NULL, ESP_OK)
#define esp_timer_delete(h) ESP_OK

static int gpio[55], pwm_gpio[6], duty_count[6];
enum { GPIO_MODE_OUTPUT, GPIO_MODE_INPUT, GPIO_PULLDOWN_ENABLE, GPIO_PULLUP_ENABLE,
       LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_TIMER_10_BIT, LEDC_AUTO_CLK };
typedef struct {uint64_t pin_bit_mask; int mode, pull_up_en, pull_down_en;} gpio_config_t;
typedef struct {int gpio_num, channel, speed_mode, timer_sel, duty;} ledc_channel_config_t;
typedef struct {int speed_mode, duty_resolution, timer_num, freq_hz, clk_cfg, deconfigure;} ledc_timer_config_t;
static int gpio_config(const gpio_config_t *cfg) {
    if (cfg->mode == GPIO_MODE_OUTPUT) assert(cfg->pin_bit_mask == ((1ULL<<28)|(1ULL<<33)));
    else assert(cfg->pin_bit_mask == 28);
    return ESP_OK;
}
static int gpio_set_level(int pin, int value) { gpio[pin]=value; return ESP_OK; }
#define gpio_get_level(pin) gpio[pin]
#define gpio_reset_pin(pin) ((void)(pin))
#define ledc_timer_config(cfg) ((void)(cfg), ESP_OK)
#define ledc_timer_pause(mode,t) ESP_OK
#define ledc_stop(mode,ch,value) ESP_OK
static int ledc_channel_config(const ledc_channel_config_t *cfg) {
    pwm_gpio[cfg->channel] = cfg->gpio_num;
    duty_count[cfg->channel] = cfg->duty;
    return ESP_OK;
}
static int pwm_fail = -1;
#define ledc_update_duty(mode,ch) ESP_OK
static int ledc_set_duty(int mode, int ch, int duty) {
    (void)mode;
    if (ch==pwm_fail) return ESP_FAIL;
    duty_count[ch]=duty;
    return ESP_OK;
}

enum { ADC_CHANNEL_4=4, ADC_CHANNEL_5, ADC_CHANNEL_6, ADC_CHANNEL_7,
       ADC_ATTEN_DB_12, ADC_BITWIDTH_12, ADC_UNIT_1 };
typedef int adc_channel_t;
typedef int *adc_cali_handle_t, *adc_oneshot_unit_handle_t;
typedef struct {int unit_id;} adc_oneshot_unit_init_cfg_t;
typedef struct {int atten, bitwidth;} adc_oneshot_chan_cfg_t;
typedef struct {int unit_id, chan, atten, bitwidth;} adc_cali_curve_fitting_config_t;
static int mv[8] = {0,0,0,0,1640,1650,1660,1670};
#define adc_oneshot_new_unit(cfg,h) ((void)(cfg), *(h)=mv, ESP_OK)
#define adc_oneshot_config_channel(h,ch,cfg) ESP_OK
#define adc_cali_create_scheme_curve_fitting(cfg,h) (*(h)=&mv[(cfg)->chan], ESP_OK)
#define adc_oneshot_read(h,ch,v) (*(v)=(h)[ch], ESP_OK)
#define adc_cali_raw_to_voltage(h,raw,v) ((void)(h), *(v)=(raw), ESP_OK)
#define adc_cali_delete_scheme_curve_fitting(h) ESP_OK
#define adc_oneshot_del_unit(h) ESP_OK

enum { I2C_CLK_SRC_DEFAULT, I2C_ADDR_BIT_LEN_7 };
typedef struct {int i2c_port, scl_io_num, sda_io_num, clk_source, glitch_ignore_cnt;
                struct {bool enable_internal_pullup;} flags;} i2c_master_bus_config_t;
typedef struct {int dev_addr_length, device_address, scl_speed_hz;} i2c_device_config_t;
typedef struct {int port, devices;} bus_t;
typedef bus_t *i2c_master_bus_handle_t;
typedef struct {bus_t *bus; uint8_t regs[128];} chip_t;
typedef chip_t *i2c_master_dev_handle_t;
static bus_t buses[2];
static chip_t devices[3]; // M1, M2, IMU
static chip_t *missing;
static int bad_imu_reg = -1;
static int i2c_new_master_bus(const i2c_master_bus_config_t *cfg, bus_t **b) {
    int i=cfg->i2c_port;
    assert(i==0 || i==1);
    assert(cfg->scl_io_num==(i?8:49) && cfg->sda_io_num==(i?7:5));
    *b=&buses[i];
    assert(!(*b)->devices);
    (*b)->port=i;
    return ESP_OK;
}
static int i2c_master_bus_add_device(bus_t *b, const i2c_device_config_t *cfg, chip_t **dev) {
    assert(cfg->scl_speed_hz==100000);
    assert(cfg->device_address==0x36 || (cfg->device_address==0x68 && b->port==1));
    *dev=&devices[cfg->device_address==0x36 ? b->port : 2];
    assert(!(*dev)->bus);
    (*dev)->bus=b;
    ++b->devices;
    return ESP_OK;
}
static int i2c_master_bus_rm_device(chip_t *d) { --d->bus->devices; d->bus=NULL; return ESP_OK; }
static int i2c_del_master_bus(bus_t *b) { assert(b->devices==0); return ESP_OK; }
static int i2c_master_transmit(chip_t *d,const uint8_t *data,size_t n,int ms) {
    assert(d==&devices[2] && n>1 && ms>0);
    memcpy(d->regs+data[0],data+1,n-1);
    return ESP_OK;
}
static int i2c_master_transmit_receive(chip_t *d,const uint8_t *reg,size_t nr,uint8_t *buf,size_t n,int ms) {
    assert(nr==1 && ms>0 && *reg+n<=sizeof(d->regs));
    if (d==missing) return ESP_ERR_TIMEOUT;
    memcpy(buf,d->regs+*reg,n);
    if (d==&devices[2]) {
        if (*reg==0x3a) {
            assert(n==15); // INT_STATUS + coherent sample
            d->regs[0x3a]=0;
        }
        if (bad_imu_reg>=*reg && (size_t)(bad_imu_reg-*reg)<n)
            buf[bad_imu_reg-*reg]^=1;
    }
    return ESP_OK;
}

typedef void *rmt_channel_handle_t, *rmt_encoder_handle_t;
typedef struct {int gpio_num,clk_src,resolution_hz,mem_block_symbols,trans_queue_depth;} rmt_tx_channel_config_t;
typedef struct {int unused;} rmt_copy_encoder_config_t;
typedef struct {int duration0,level0,duration1,level1;} rmt_symbol_word_t;
typedef struct {int loop_count;} rmt_transmit_config_t;
#define RMT_CLK_SRC_DEFAULT 0
#define rmt_new_tx_channel(cfg,h) (assert((cfg)->gpio_num==52),*(h)=gpio, ESP_OK)
#define rmt_new_copy_encoder(cfg,h) ((void)(cfg),*(h)=gpio,ESP_OK)
#define rmt_enable(h) ESP_OK
#define rmt_disable(h) ESP_OK
#define rmt_del_channel(h) ESP_OK
#define rmt_del_encoder(h) ESP_OK
#define rmt_tx_wait_all_done(h,ms) ESP_OK
static uint8_t led_bytes[6];
static int rmt_transmit(void *h,void *enc,const rmt_symbol_word_t *data,size_t size,const rmt_transmit_config_t *cfg) {
    assert(h && enc && !cfg->loop_count && size==49*sizeof(*data));
    for(int i=0;i<48;i++) led_bytes[i/8]=(led_bytes[i/8]<<1)|(data[i].duration0>10);
    return ESP_OK;
}
