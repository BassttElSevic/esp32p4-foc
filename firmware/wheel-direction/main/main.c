// Lift both wheels. One positive electrical sweep, no phase/sign compensation.
// Both bridges stay disabled at boot. A reset never starts a run.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "p4_devices.h"

enum { M1_EN = 28, M2_EN = 33, RUN_US = 20000000, REPORT_US = 500000 };
static const float tau = 6.28318530718f;

// A lifted-wheel direction check does not use attitude feedback.
static esp_err_t read_pair(p4_sample_t *s)
{
    esp_err_t err = p4_wheel_read(P4_M1, &s->wheel[P4_M1]);
    if (err == ESP_OK) err = p4_wheel_read(P4_M2, &s->wheel[P4_M2]);
    return err;
}

static void identify_imu(void)
{
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x68, .scl_speed_hz = 100000,
    };
    if (i2c_master_get_bus_handle(I2C_NUM_1, &bus) != ESP_OK ||
        i2c_master_bus_add_device(bus, &cfg, &dev) != ESP_OK) return;
    const uint8_t reg = 0x75;
    uint8_t id;
    if (i2c_master_transmit_receive(dev, &reg, 1, &id, 1, 10) == ESP_OK)
        printf("IMU 0x68 WHO_AM_I=0x%02x\n", id);
    i2c_master_bus_rm_device(dev);
}

static int diff(int a, int b)
{
    int d = a - b;
    return d > 2048 ? d-4096 : d < -2048 ? d+4096 : d;
}

static bool idle(p4_sample_t *s)
{
    if (gpio_get_level(M1_EN) || gpio_get_level(M2_EN)) return false;
    for (int n = 0; n < 12; ++n) {
        esp_err_t err = read_pair(s);
        if (err != ESP_OK) {
            printf("IDLE error=%s\n", esp_err_to_name(err));
            return false;
        }
        for (int i = 0; i < 2; ++i) {
            const p4_wheel_sample_t *w = &s->wheel[i];
            for (int p = 0; p < 3; ++p)
                if (fabsf(w->current_ma[p]) > 100) return false;
            if (n == 11)
                printf("M%d raw=%u status=0x%02x mV=%.1f,%.1f\n", i+1, w->raw_angle,
                       w->magnet_status, w->adc_mv[0], w->adc_mv[1]);
        }
        vTaskDelay(pdMS_TO_TICKS(4));
    }
    return true;
}

static void run_pair(p4_sample_t *s)
{
    int prev[2] = {s->wheel[0].raw_angle, s->wheel[1].raw_angle};
    int counts[2] = {0}, window[2] = {0}, frames = 0;
    float peak[2] = {0};
    const char *reason = "enable";
    int64_t start = esp_timer_get_time(), next = REPORT_US;
    if (p4_wheel_enable(P4_M1) != ESP_OK || p4_wheel_enable(P4_M2) != ESP_OK)
        goto stop;
    // Enable sequentially at equal duty, then drive both from the same time base.
    start = esp_timer_get_time();
    for (;;) {
        int64_t us = esp_timer_get_time() - start;
        if (us >= RUN_US) { reason = "timer"; break; }
        uint8_t abort_byte;
        if (uart_read_bytes(UART_NUM_0, &abort_byte, 1, 0) == 1) {
            reason = "abort"; break;
        }
        if (!gpio_get_level(M1_EN) || !gpio_get_level(M2_EN)) {
            reason = "gate"; break;
        }
        // Integral of a 0 -> 3 electrical Hz ramp over 600 ms.
        float t = us * 1e-6f;
        float angle = tau * (t < 0.6f ? 2.5f*t*t : 3.0f*(t-0.3f));
        float amp = 0.075f * fminf(1.0f, t/0.12f);
        if (p4_wheel_set_dq(P4_M1, angle, amp, 0) != ESP_OK ||
            p4_wheel_set_dq(P4_M2, angle, amp, 0) != ESP_OK) {
            reason = "pwm"; break;
        }
        if (read_pair(s) != ESP_OK) { reason = "sensor"; break; }
        for (int i = 0; i < 2; ++i) {
            const p4_wheel_sample_t *w = &s->wheel[i];
            int step = diff(w->raw_angle, prev[i]);
            if (!w->speed_valid || abs(step)>160) { reason = "angle"; goto stop; }
            prev[i] = w->raw_angle;
            counts[i] += step;
            for (int p = 0; p < 3; ++p)
                peak[i] = fmaxf(peak[i], fabsf(w->current_ma[p]));
            if (peak[i] > 600) { reason = "current"; goto stop; }
        }
        ++frames;
        if (us >= next) {
            printf("PAIR ms=%ld ticks=%d,%d\n", (long)(us/1000), counts[0], counts[1]);
            for (int i = 0; i < 2; ++i) {
                if (next >= 1000000 && abs(counts[i]-window[i]) < 165) {
                    reason = i ? "stall_M2" : "stall_M1"; goto stop;
                }
                window[i] = counts[i];
            }
            next += REPORT_US;
        }
        vTaskDelay(1);
    }
stop:
    p4_devices_stop();
    printf("END %s ms=%ld ticks=%d,%d peak_mA=%.1f,%.1f frames=%d EN=%d,%d\n",
           reason, (long)((esp_timer_get_time()-start)/1000), counts[0], counts[1],
           peak[0], peak[1], frames, gpio_get_level(M1_EN), gpio_get_level(M2_EN));
    vTaskDelay(pdMS_TO_TICKS(500));
    p4_sample_t a, b;
    if (read_pair(&a) != ESP_OK) return;
    vTaskDelay(pdMS_TO_TICKS(300));
    if (read_pair(&b) != ESP_OK) return;
    printf("REST ticks=%d,%d EN=%d,%d\n", diff(b.wheel[0].raw_angle,a.wheel[0].raw_angle),
           diff(b.wheel[1].raw_angle,a.wheel[1].raw_angle),
           gpio_get_level(M1_EN), gpio_get_level(M2_EN));
}

void app_main(void)
{
    if (p4_devices_init_wheels() != ESP_OK) return;
    if (gpio_input_enable(M1_EN) != ESP_OK || gpio_input_enable(M2_EN) != ESP_OK) return;
    const uart_config_t uart = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_param_config(UART_NUM_0, &uart) != ESP_OK ||
        uart_set_pin(UART_NUM_0, 37, 38, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
        return;
    if (uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0) != ESP_OK) return;
    p4_sample_t s;
    if (!idle(&s)) { puts("IDLE invalid"); return; }
    identify_imu();
    uart_flush_input(UART_NUM_0);
    puts("PAIR READY EN=0,0");
    const char cmd[] = "PAIR-ONCE\n";
    for (size_t i = 0; i < sizeof(cmd)-1; ++i) {
        uint8_t ch = 0;
        if (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(8000)) != 1 || ch != cmd[i]) {
            printf("RX rejected pos=%u byte=0x%02x\n", (unsigned)i, ch);
            return;
        }
    }
    if (!idle(&s)) { puts("IDLE invalid"); return; }
    run_pair(&s);
    p4_devices_stop();
    puts("PAIR OFF");
}
