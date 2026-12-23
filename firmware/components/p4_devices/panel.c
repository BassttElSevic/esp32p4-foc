#include "p4_panel.h"

#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_timer.h"

enum { PIN_A = 2, PIN_B = 3, PIN_BUTTON = 4, PIN_LED = 52, DEBOUNCE_US = 20000 };

static struct {
    rmt_channel_handle_t tx;
    rmt_encoder_handle_t encoder;
    bool enabled;
    bool inputs;
    uint8_t ab;
    bool candidate;
    int64_t changed_us;
    p4_panel_sample_t sample;
} panel;

static uint8_t read_ab(void)
{
    return (gpio_get_level(PIN_A) << 1) | gpio_get_level(PIN_B);
}

esp_err_t p4_panel_init(void)
{
    if (panel.enabled) return ESP_OK;
    if (panel.inputs || panel.tx || panel.encoder) return ESP_ERR_INVALID_STATE;

    // 12/15 版 SW3 的 C、E 已接地，GPIO4 接按键 D。
    const gpio_config_t inputs = {
        .pin_bit_mask = (1ULL << PIN_A) | (1ULL << PIN_B) | (1ULL << PIN_BUTTON),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    esp_err_t err = gpio_config(&inputs);
    if (err != ESP_OK) return err;
    panel.inputs = true;
    const rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = PIN_LED,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 20000000,
        .mem_block_symbols = 96,
        .trans_queue_depth = 1,
    };
    const rmt_copy_encoder_config_t enc_cfg = {};
    err = rmt_new_tx_channel(&tx_cfg, &panel.tx);
    if (err == ESP_OK) err = rmt_new_copy_encoder(&enc_cfg, &panel.encoder);
    if (err == ESP_OK) err = rmt_enable(panel.tx);
    if (err != ESP_OK) {
        p4_panel_deinit();
        return err;
    }
    panel.ab = read_ab();
    panel.candidate = !gpio_get_level(PIN_BUTTON);
    panel.changed_us = esp_timer_get_time();
    panel.sample = (p4_panel_sample_t){0};
    panel.enabled = true;
    return ESP_OK;
}

esp_err_t p4_panel_poll(p4_panel_sample_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    if (!panel.enabled) return ESP_ERR_INVALID_STATE;
    // 按上次 AB 选行，按当前 AB 选列。两位同时变化时丢弃这一跳。
    static const int8_t delta[4][4] = {
        { 0, -1,  1,  0},
        { 1,  0,  0, -1},
        {-1,  0,  0,  1},
        { 0,  1, -1,  0},
    };
    const uint8_t ab = read_ab();
    const int step = delta[panel.ab][ab];
    panel.ab = ab;
    if ((step > 0 && panel.sample.steps < INT32_MAX) ||
        (step < 0 && panel.sample.steps > INT32_MIN)) {
        panel.sample.steps += step;
    }
    const bool pressed = !gpio_get_level(PIN_BUTTON);
    const int64_t now = esp_timer_get_time();
    if (pressed != panel.candidate) {
        panel.candidate = pressed;
        panel.changed_us = now;
    } else if (now - panel.changed_us >= DEBOUNCE_US) {
        panel.sample.pressed = pressed;
    }
    *out = panel.sample;
    return ESP_OK;
}

esp_err_t p4_panel_show(p4_rgb_t first, p4_rgb_t second)
{
    if (!panel.enabled) return ESP_ERR_INVALID_STATE;
    // 上次等待超时后，RMT 仍可能持有帧缓冲区。
    esp_err_t err = rmt_tx_wait_all_done(panel.tx, 20);
    if (err != ESP_OK) return err;
    static rmt_symbol_word_t frame[2 * 24 + 1];
    const uint8_t grb[] = {first.g, first.r, first.b, second.g, second.r, second.b};
    size_t n = 0;
    for (size_t i = 0; i < sizeof(grb); ++i) {
        for (int bit = 7; bit >= 0; --bit) {
            // 每拍 50 ns，每位 1.25 us。末尾低电平保持 300 us。
            const int high = (grb[i] & (1U << bit)) ? 13 : 6;
            frame[n++] = (rmt_symbol_word_t){
                .level0 = 1, .duration0 = high, .level1 = 0, .duration1 = 25 - high,
            };
        }
    }
    frame[n] = (rmt_symbol_word_t){.duration0 = 3000, .duration1 = 3000};
    const rmt_transmit_config_t cfg = {.loop_count = 0};
    err = rmt_transmit(panel.tx, panel.encoder, frame, sizeof(frame), &cfg);
    return err == ESP_OK ? rmt_tx_wait_all_done(panel.tx, 20) : err;
}

esp_err_t p4_panel_deinit(void)
{
    esp_err_t err;
    if (panel.enabled) {
        err = rmt_disable(panel.tx);
        if (err != ESP_OK) return err;
        panel.enabled = false;
    }
    if (panel.tx) {
        err = rmt_del_channel(panel.tx);
        if (err != ESP_OK) return err;
        panel.tx = NULL;
        gpio_reset_pin(PIN_LED);
    }
    if (panel.encoder) {
        err = rmt_del_encoder(panel.encoder);
        if (err != ESP_OK) return err;
        panel.encoder = NULL;
    }
    if (panel.inputs) {
        gpio_reset_pin(PIN_A);
        gpio_reset_pin(PIN_B);
        gpio_reset_pin(PIN_BUTTON);
        panel.inputs = false;
    }
    return ESP_OK;
}
