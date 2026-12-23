#include "wheel_internal.h"
#include "wheel_math.h"

#include <math.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "wheel";
enum { PHASES = 3, ZERO_SAMPLES = 128, FRAME_TIMEOUT_US = 50000 };
typedef struct {
    int en, pwm[PHASES];
    adc_channel_t adc[2];
    int scl, sda;
} wiring_t;

// 端子 1、2、3 = U、V、W。M2 经 OUT2、OUT3、OUT1，电流仍按 ISENS-1/2 读。
static const wiring_t pins[P4_WHEEL_COUNT] = {
    [P4_M1] = {28, {31, 30, 29}, {ADC_CHANNEL_4, ADC_CHANNEL_5}, 49, 5},
    [P4_M2] = {33, {27, 32, 26}, {ADC_CHANNEL_6, ADC_CHANNEL_7},  8, 7},
};

typedef struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t encoder;
    adc_cali_handle_t cal[2];
    float zero_mv[2];
    p4_angle_history_t angle;
} wheel_t;

static wheel_t wheels[P4_WHEEL_COUNT];
static adc_oneshot_unit_handle_t adc;
static int pwm_count;
static bool gates_configured, timer_configured, ready;
static esp_timer_handle_t guard;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
// 0 表示禁能。定时器只操作 EN 和截止时间，不经 I²C、ADC 或 LEDC。
static int64_t deadline[P4_WHEEL_COUNT];

static esp_err_t gate_off(int i)
{
    deadline[i] = 0;
    return gpio_set_level(pins[i].en, 0);
}

void p4_devices_stop(void)
{
    if (!gates_configured) return;
    portENTER_CRITICAL(&lock);
    for (int i = 0; i < P4_WHEEL_COUNT; ++i) gate_off(i);
    portEXIT_CRITICAL(&lock);
}

static void check_timeout(void *arg)
{
    (void)arg;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    for (int i = 0; i < P4_WHEEL_COUNT; ++i) {
        if (deadline[i] && now >= deadline[i]) gate_off(i);
    }
    portEXIT_CRITICAL(&lock);
}

static esp_err_t read_mv(int i, int phase, float *mv)
{
    int sum = 0;
    for (int j = 0; j < 2; ++j) {
        int raw;
        esp_err_t err = adc_oneshot_read(adc, pins[i].adc[phase], &raw);
        if (err != ESP_OK) return err;
        if (raw <= 0 || raw >= 4095) return ESP_ERR_INVALID_RESPONSE;
        sum += raw;
    }
    int value;
    esp_err_t err = adc_cali_raw_to_voltage(wheels[i].cal[phase], sum/2, &value);
    if (err != ESP_OK) return err;
    if (value <= 200 || value >= 2900) return ESP_ERR_INVALID_RESPONSE;
    *mv = (float)value;
    return ESP_OK;
}

static esp_err_t init_wheel(int i)
{
    wheel_t *w = &wheels[i];
    for (int p = 0; p < PHASES; ++p) {
        const ledc_channel_config_t ch = {
            .gpio_num = pins[i].pwm[p], .channel = i*PHASES + p,
            .speed_mode = LEDC_LOW_SPEED_MODE, .timer_sel = LEDC_TIMER_0,
            .duty = P4_PWM_NEUTRAL,
        };
        ESP_RETURN_ON_ERROR(ledc_channel_config(&ch), TAG, "M%d PWM%d", i+1, p);
        ++pwm_count;
    }
    for (int p = 0; p < 2; ++p) {
        const adc_oneshot_chan_cfg_t cfg = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
        const adc_cali_curve_fitting_config_t ccfg = {
            .unit_id = ADC_UNIT_1, .chan = pins[i].adc[p],
            .atten = cfg.atten, .bitwidth = cfg.bitwidth,
        };
        ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(adc, ccfg.chan, &cfg), TAG, "ADC1");
        ESP_RETURN_ON_ERROR(adc_cali_create_scheme_curve_fitting(&ccfg, &w->cal[p]),
                            TAG, "M%d ADC calibration", i+1);
    }
    const i2c_master_bus_config_t bus = {
        .i2c_port = i, .scl_io_num = pins[i].scl, .sda_io_num = pins[i].sda,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    const i2c_device_config_t enc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x36, .scl_speed_hz = 100000,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus, &w->bus), TAG, "M%d I2C", i+1);
    return i2c_master_bus_add_device(w->bus, &enc, &w->encoder);
}

static esp_err_t setup(void)
{
    gpio_config_t en = {.mode = GPIO_MODE_OUTPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE};
    for (int i = 0; i < P4_WHEEL_COUNT; ++i) {
        ESP_RETURN_ON_ERROR(gpio_set_level(pins[i].en, 0), TAG, "preload EN");
        en.pin_bit_mask |= 1ULL << pins[i].en;
    }
    ESP_RETURN_ON_ERROR(gpio_config(&en), TAG, "EN pins");
    gates_configured = true;
    p4_devices_stop();
    const ledc_timer_config_t pwm = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 20000, .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&pwm), TAG, "LEDC timer");
    timer_configured = true;
    const adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit, &adc), TAG, "ADC1");
    for (int i = 0; i < P4_WHEEL_COUNT; ++i)
        ESP_RETURN_ON_ERROR(init_wheel(i), TAG, "M%d init", i+1);

    // 四路零点分别估计，不把标称 1.65 V 当作实际零点。
    vTaskDelay(pdMS_TO_TICKS(100));
    for (int n = 0; n < ZERO_SAMPLES; ++n) {
        for (int i = 0; i < P4_WHEEL_COUNT; ++i) {
            for (int p = 0; p < 2; ++p) {
                float mv;
                ESP_RETURN_ON_ERROR(read_mv(i, p, &mv), TAG, "M%d zero ADC%d", i+1, p);
                if (mv < 1400 || mv > 1900) return ESP_ERR_INVALID_RESPONSE;
                wheels[i].zero_mv[p] += mv / ZERO_SAMPLES;
            }
        }
        vTaskDelay(1);
    }
    const esp_timer_create_args_t args = {.callback = check_timeout, .name = "wheel_guard"};
    ESP_RETURN_ON_ERROR(esp_timer_create(&args, &guard), TAG, "guard");
    return esp_timer_start_periodic(guard, 5000);
}

esp_err_t p4_wheels_init(i2c_master_bus_handle_t *shared_bus)
{
    if (gates_configured) return ESP_ERR_INVALID_STATE;
    esp_err_t err = setup();
    if (err != ESP_OK) {
        p4_wheels_deinit();
        return err;
    }
    *shared_bus = wheels[P4_M2].bus;
    ready = true;
    return ESP_OK;
}

esp_err_t p4_wheels_deinit(void)
{
    ready = false;
    p4_devices_stop();
    if (guard) {
        ESP_RETURN_ON_ERROR(esp_timer_stop_blocking(guard, portMAX_DELAY), TAG, "stop guard");
        ESP_RETURN_ON_ERROR(esp_timer_delete(guard), TAG, "remove guard");
        guard = NULL;
    }
    for (int i = 0; i < P4_WHEEL_COUNT; ++i) {
        wheel_t *w = &wheels[i];
        if (w->encoder) {
            ESP_RETURN_ON_ERROR(i2c_master_bus_rm_device(w->encoder), TAG, "detach encoder");
            w->encoder = NULL;
        }
        if (w->bus) {
            ESP_RETURN_ON_ERROR(i2c_del_master_bus(w->bus), TAG, "release bus");
            w->bus = NULL;
        }
        for (int p = 0; p < 2; ++p) {
            if (!w->cal[p]) continue;
            ESP_RETURN_ON_ERROR(adc_cali_delete_scheme_curve_fitting(w->cal[p]), TAG, "ADC cal");
            w->cal[p] = NULL;
        }
        *w = (wheel_t){0};
    }
    if (adc) {
        ESP_RETURN_ON_ERROR(adc_oneshot_del_unit(adc), TAG, "release ADC1");
        adc = NULL;
    }
    while (pwm_count) {
        int ch = pwm_count-1;
        ESP_RETURN_ON_ERROR(ledc_stop(LEDC_LOW_SPEED_MODE, ch, 0), TAG, "stop PWM");
        gpio_reset_pin(pins[ch/PHASES].pwm[ch%PHASES]);
        --pwm_count;
    }
    if (timer_configured) {
        const ledc_timer_config_t cfg = {
            .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0, .deconfigure = true,
        };
        ESP_RETURN_ON_ERROR(ledc_timer_pause(cfg.speed_mode, cfg.timer_num), TAG, "pause timer");
        ESP_RETURN_ON_ERROR(ledc_timer_config(&cfg), TAG, "release timer");
        timer_configured = false;
    }
    gates_configured = false; // EN 保持输出低电平
    return ESP_OK;
}

static esp_err_t sample(int i, p4_wheel_sample_t *s)
{
    wheel_t *w = &wheels[i];
    for (int p = 0; p < 2; ++p) {
        esp_err_t err = read_mv(i, p, &s->adc_mv[p]);
        if (err != ESP_OK) return err;
    }
    p4_phase_currents(s->adc_mv, w->zero_mv, s->current_ma);
    for (int p = 0; p < PHASES; ++p)
        if (fabsf(s->current_ma[p]) > 1500.0f) return ESP_ERR_INVALID_STATE;

    const uint8_t reg = 0x0b;  // STATUS, RAW_ANGLE_H, RAW_ANGLE_L
    uint8_t data[3];
    esp_err_t err = i2c_master_transmit_receive(w->encoder, &reg, 1, data, sizeof(data), 10);
    if (err != ESP_OK) return err;
    if (!(data[0] & 0x20)) return ESP_ERR_NOT_FOUND;
    s->timestamp_us = esp_timer_get_time();
    s->magnet_status = data[0];
    s->raw_angle = ((data[1] & 15) << 8) | data[2];
    s->angle_rad = s->raw_angle * P4_RAD_PER_COUNT;
    s->speed_valid = p4_speed_update(&w->angle, s->raw_angle, s->timestamp_us, &s->speed_rad_s);
    return ESP_OK;
}

esp_err_t p4_wheel_read(p4_wheel_id_t id, p4_wheel_sample_t *out)
{
    if (!ready) return ESP_ERR_INVALID_STATE;
    if ((unsigned)id >= P4_WHEEL_COUNT || !out) {
        p4_devices_stop();
        return ESP_ERR_INVALID_ARG;
    }
    p4_wheel_sample_t s = {0};
    esp_err_t err = sample(id, &s);
    if (err != ESP_OK) {
        p4_devices_stop();
        wheels[id].angle.valid = false;
        return err;
    }
    *out = s;
    return ESP_OK;
}

esp_err_t p4_wheel_disable(p4_wheel_id_t id)
{
    if (!ready) return ESP_ERR_INVALID_STATE;
    if ((unsigned)id >= P4_WHEEL_COUNT) {
        p4_devices_stop();
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&lock);
    esp_err_t err = gate_off(id);
    portEXIT_CRITICAL(&lock);
    return err;
}

static esp_err_t output(p4_wheel_id_t id, bool enable, float theta, float d, float q)
{
    if (!ready) return ESP_ERR_INVALID_STATE;
    uint32_t duty[PHASES];
    if ((unsigned)id >= P4_WHEEL_COUNT || !p4_dq_pwm(theta, d, q, duty))
        return ESP_ERR_INVALID_ARG;
    const p4_angle_history_t *angle = &wheels[id].angle;
    const int64_t expires = angle->time_us + FRAME_TIMEOUT_US;
    if (!angle->valid || esp_timer_get_time() >= expires) return ESP_ERR_INVALID_STATE;
    if (!enable) {
        portENTER_CRITICAL(&lock);
        bool active = esp_timer_get_time() < deadline[id];
        portEXIT_CRITICAL(&lock);
        if (!active) return ESP_ERR_INVALID_STATE;
    }
    // 单任务写 LEDC。先装载整组，再依次更新，不依赖 LEDC fade 服务。
    for (int p = 0; p < PHASES; ++p) {
        esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, id*PHASES+p, duty[p]);
        if (err != ESP_OK) return err;
    }
    for (int p = 0; p < PHASES; ++p) {
        esp_err_t err = ledc_update_duty(LEDC_LOW_SPEED_MODE, id*PHASES+p);
        if (err != ESP_OK) return err;
    }
    // 禁能期间可能留有旧占空比，先让中性帧经过一个 PWM 周期。
    if (enable) vTaskDelay(2);
    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&lock);
    int64_t now = esp_timer_get_time();
    if (now >= expires || (!enable && now >= deadline[id])) {
        err = ESP_ERR_INVALID_STATE;
    } else {
        if (enable) err = gpio_set_level(pins[id].en, 1);
        if (err == ESP_OK) deadline[id] = expires;
    }
    portEXIT_CRITICAL(&lock);
    return err;
}

esp_err_t p4_wheel_enable(p4_wheel_id_t id)
{
    esp_err_t err = p4_wheel_disable(id);
    if (err == ESP_OK) err = output(id, true, 0, 0, 0);
    if (err != ESP_OK) p4_devices_stop();
    return err;
}

esp_err_t p4_wheel_set_dq(p4_wheel_id_t id, float theta_e, float d, float q)
{
    esp_err_t err = output(id, false, theta_e, d, q);
    if (err != ESP_OK) p4_devices_stop();
    return err;
}
