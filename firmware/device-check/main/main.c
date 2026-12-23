// 只读自检。整个示例不调用电机使能或调制接口。
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "p4_devices.h"
#include "p4_panel.h"

static const char *TAG = "check";

static void report_wheel(p4_wheel_id_t id)
{
    p4_wheel_sample_t w;
    esp_err_t err = p4_wheel_read(id, &w);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "M%d ADC/AS5600: %s", id + 1, esp_err_to_name(err));
        return;
    }
    ESP_LOGI(TAG, "M%d raw=%u status=0x%02x%s speed=%.3f rad/s%s "
                  "ADC=%.1f/%.1f mV Iuvw=%.1f/%.1f/%.1f mA",
             id+1, w.raw_angle, w.magnet_status,
             (w.magnet_status & 0x18) ? " field-warning" : "",
             w.speed_rad_s, w.speed_valid ? "" : " (no delta)",
             w.adc_mv[0], w.adc_mv[1], w.current_ma[0], w.current_ma[1], w.current_ma[2]);
}

static void panel_task(void *arg)
{
    (void)arg;
    p4_panel_sample_t s = {0}, previous = {0};
    TickType_t last = xTaskGetTickCount();
    while (p4_panel_poll(&s) == ESP_OK) {
        if (s.steps != previous.steps || s.pressed != previous.pressed) {
            ESP_LOGI(TAG, "knob=%" PRId32 " button=%d", s.steps, s.pressed);
            previous = s;
        }
        vTaskDelayUntil(&last, 1);
    }
    vTaskDelete(NULL);
}

void app_main(void)
{
    if (p4_devices_init() != ESP_OK) return;
    ESP_LOGI(TAG, "M1/M2 disabled. Rotate wheels by hand to check encoders.");
    if (p4_panel_init() != ESP_OK ||
        xTaskCreate(panel_task, "panel", 3072, NULL, 2, NULL) != pdPASS) {
        ESP_LOGW(TAG, "panel unavailable");
        p4_panel_deinit();
    }
    TickType_t last = xTaskGetTickCount();
    unsigned failed = 0;
    for (unsigned i = 0; ; ++i) {
        if (i % 10 == 0) {
            if (failed) ESP_LOGW(TAG, "%u intermediate frames failed", failed);
            failed = 0;
            report_wheel(P4_M1);
            report_wheel(P4_M2);
            p4_imu_sample_t s;
            esp_err_t err = p4_devices_read_imu(&s);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "MPU-6050: %s", esp_err_to_name(err));
            } else {
                ESP_LOGI(TAG, "a=%.2f/%.2f/%.2f m/s^2 gyro=%.3f/%.3f/%.3f rad/s T=%.2f C",
                         s.accel_m_s2[0], s.accel_m_s2[1], s.accel_m_s2[2],
                         s.gyro_rad_s[0], s.gyro_rad_s[1], s.gyro_rad_s[2], s.temperature_c);
            }
        } else {
            p4_sample_t frame;
            // 50 Hz 读取，5 Hz 输出。失败只在下一次报告周期打印，避免日志阻塞。
            if (p4_devices_read(&frame) != ESP_OK) ++failed;
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
    }
}
