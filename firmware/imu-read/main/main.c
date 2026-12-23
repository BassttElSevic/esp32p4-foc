// UART RAM diagnostic for U6. No motor PWM, no writes to IMU registers.
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

enum { M1_EN = 28, M2_EN = 33, SAMPLES = 250 };
static i2c_master_dev_handle_t imu;

static esp_err_t read_reg(uint8_t addr, uint8_t *dst, size_t n)
{
    return i2c_master_transmit_receive(imu, &addr, 1, dst, n, 20);
}

static int raw(const uint8_t *p)
{
    return (int16_t)((p[0] << 8) | p[1]);
}

void app_main(void)
{
    ESP_ERROR_CHECK(gpio_set_level(M1_EN, 0));
    ESP_ERROR_CHECK(gpio_set_level(M2_EN, 0));
    const gpio_config_t en = {
        .pin_bit_mask = (1ULL << M1_EN) | (1ULL << M2_EN),
        .mode = GPIO_MODE_INPUT_OUTPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&en));
    i2c_master_bus_handle_t bus;
    const i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_1, .sda_io_num = 7, .scl_io_num = 8,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    const i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = 0x68, .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev, &imu));
    vTaskDelay(pdMS_TO_TICKS(1200));
    uint8_t who, pwr[2], conf[5];
    ESP_ERROR_CHECK(read_reg(0x75, &who, 1));
    ESP_ERROR_CHECK(read_reg(0x6b, pwr, sizeof(pwr)));
    ESP_ERROR_CHECK(read_reg(0x19, conf, sizeof(conf)));
    printf("IMU addr=68 id=%02x pwr=%02x,%02x div=%02x cfg=%02x gyro=%02x accel=%02x accel2=%02x EN=%d,%d\n",
           who, pwr[0], pwr[1], conf[0], conf[1], conf[2], conf[3], conf[4],
           gpio_get_level(M1_EN), gpio_get_level(M2_EN));
    int errors = 0;
    TickType_t last = xTaskGetTickCount();
    for (int i = 0; i < SAMPLES; ++i) {
        uint8_t frame[14];
        esp_err_t err = read_reg(0x3b, frame, sizeof(frame));
        if (err == ESP_OK) {
            printf("D,%lld,%d,%d,%d,%d,%d,%d,%d\n", (long long)esp_timer_get_time(),
                   raw(frame), raw(frame+2), raw(frame+4), raw(frame+6),
                   raw(frame+8), raw(frame+10), raw(frame+12));
        } else {
            ++errors;
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
    }
    printf("DONE samples=%d errors=%d EN=%d,%d\n", SAMPLES-errors, errors,
           gpio_get_level(M1_EN), gpio_get_level(M2_EN));
}
