#include "wheel_internal.h"
#include "esp_log.h"

static p4_imu_t imu;

esp_err_t p4_devices_init_wheels(void)
{
    i2c_master_bus_handle_t bus;
    return p4_wheels_init(&bus);
}

esp_err_t p4_devices_init(void)
{
    if (imu.dev) return ESP_ERR_INVALID_STATE;
    i2c_master_bus_handle_t shared_bus;
    esp_err_t err = p4_wheels_init(&shared_bus);
    if (err != ESP_OK) {
        ESP_LOGE("devices", "wheel I/O init: %s", esp_err_to_name(err));
        return err;
    }
    // U6 与 CN1/M2 编码器共用 GPIO8/7，不能再创建第三条总线。
    err = p4_imu_init(&imu, shared_bus);
    if (err != ESP_OK) {
        ESP_LOGE("devices", "IMU @0x68 on SCL8/SDA7: %s", esp_err_to_name(err));
        p4_devices_deinit();
    }
    return err;
}

esp_err_t p4_devices_deinit(void)
{
    p4_devices_stop();
    esp_err_t err = p4_imu_deinit(&imu);
    return err == ESP_OK ? p4_wheels_deinit() : err;
}

uint8_t p4_devices_imu_id(void)
{
    return imu.ready ? imu.who_am_i : 0;
}

esp_err_t p4_devices_read_imu(p4_imu_sample_t *out)
{
    esp_err_t err = p4_imu_read(&imu, out);
    if (err != ESP_OK) p4_devices_stop();
    return err;
}

esp_err_t p4_devices_read_imu_fresh(p4_imu_sample_t *out)
{
    esp_err_t err = p4_imu_read_fresh(&imu, out);
    if (err != ESP_OK && err != ESP_ERR_NOT_FOUND) p4_devices_stop();
    return err;
}

esp_err_t p4_devices_set_gyro_bias(const float bias_rad_s[3])
{
    return p4_imu_set_gyro_bias(&imu, bias_rad_s);
}

esp_err_t p4_devices_read(p4_sample_t *out)
{
    if (!out) {
        p4_devices_stop();
        return ESP_ERR_INVALID_ARG;
    }
    p4_sample_t frame;
    esp_err_t err = p4_wheel_read(P4_M1, &frame.wheel[P4_M1]);
    if (err == ESP_OK) err = p4_wheel_read(P4_M2, &frame.wheel[P4_M2]);
    if (err == ESP_OK) err = p4_devices_read_imu(&frame.imu);
    if (err == ESP_OK) *out = frame;
    return err;
}
