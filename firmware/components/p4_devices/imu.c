#include "p4_imu.h"

#include <math.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* InvenSense RM-MPU-6000A-00, revision 4.2. U6 ties AD0 to GND. */
enum {
    MPU_ADDR = 0x68,
    MPU_ID = 0x68,
    SMPLRT_DIV = 0x19,
    ACCEL_XOUT_H = 0x3b,
    PWR_MGMT_1 = 0x6b,
    WHO_AM_I = 0x75,
    TIMEOUT_MS = 10,
};

static esp_err_t read_regs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(dev, &reg, 1, buf, n, TIMEOUT_MS);
}

static esp_err_t configure(i2c_master_dev_handle_t dev)
{
    uint8_t id;
    esp_err_t err = read_regs(dev, WHO_AM_I, &id, 1);
    if (err != ESP_OK) return err;
    if (id != MPU_ID) return ESP_ERR_INVALID_RESPONSE;

    /* Reset only this chip. Do not reset its shared I2C controller. */
    const uint8_t reset[] = {PWR_MGMT_1, 0x80};
    err = i2c_master_transmit(dev, reset, sizeof(reset), TIMEOUT_MS);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(100));

    /* Wake up with the X gyro PLL, all axes enabled. */
    const uint8_t power[] = {PWR_MGMT_1, 0x01, 0x00};
    err = i2c_master_transmit(dev, power, sizeof(power), TIMEOUT_MS);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(50));

    /* 0x19..0x1c: 1 kHz / 5, DLPF 44/42 Hz (accel/gyro), +/-500 dps, +/-4 g. */
    const uint8_t config[] = {SMPLRT_DIV, 4, 3, 0x08, 0x08};
    err = i2c_master_transmit(dev, config, sizeof(config), TIMEOUT_MS);
    if (err != ESP_OK) return err;
    uint8_t check[sizeof(config) - 1];
    err = read_regs(dev, PWR_MGMT_1, check, sizeof(power) - 1);
    if (err != ESP_OK) return err;
    if (memcmp(check, power + 1, sizeof(power) - 1)) return ESP_ERR_INVALID_RESPONSE;
    err = read_regs(dev, SMPLRT_DIV, check, sizeof(check));
    if (err != ESP_OK) return err;
    if (memcmp(check, config + 1, sizeof(check))) return ESP_ERR_INVALID_RESPONSE;
    vTaskDelay(pdMS_TO_TICKS(20)); /* Let new-scale samples replace the old frame. */
    return ESP_OK;
}

esp_err_t p4_imu_init(p4_imu_t *imu, i2c_master_bus_handle_t bus)
{
    if (!imu || !bus) return ESP_ERR_INVALID_ARG;
    if (imu->dev) return ESP_ERR_INVALID_STATE;
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_ADDR,
        .scl_speed_hz = 100000,
    };
    i2c_master_dev_handle_t dev;
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &dev);
    if (err != ESP_OK) return err;
    *imu = (p4_imu_t){ .dev = dev };
    err = configure(dev);
    if (err != ESP_OK) {
        esp_err_t cleanup = p4_imu_deinit(imu);
        return cleanup == ESP_OK ? err : cleanup;
    }
    imu->ready = true;
    return ESP_OK;
}

static int16_t signed_be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

esp_err_t p4_imu_read(p4_imu_t *imu, p4_imu_sample_t *out)
{
    if (!imu || !out) return ESP_ERR_INVALID_ARG;
    if (!imu->ready) return ESP_ERR_INVALID_STATE;
    /* One burst keeps all seven channels on the same sensor sample. */
    uint8_t frame[14];
    esp_err_t err = read_regs(imu->dev, ACCEL_XOUT_H, frame, sizeof(frame));
    if (err != ESP_OK) return err;
    p4_imu_sample_t sample = {
        .timestamp_us = esp_timer_get_time(),
        .temperature_c = signed_be16(frame + 6) / 340.0f + 36.53f,
    };
    for (int axis = 0; axis < 3; ++axis) {
        sample.accel_m_s2[axis] = signed_be16(frame + 2 * axis) * (9.80665f / 8192.0f);
        sample.gyro_rad_s[axis] = signed_be16(frame + 8 + 2 * axis) *
                                  (0.01745329252f / 65.5f) - imu->gyro_bias_rad_s[axis];
    }
    *out = sample;
    return ESP_OK;
}

esp_err_t p4_imu_set_gyro_bias(p4_imu_t *imu, const float bias_rad_s[3])
{
    if (!imu || !bias_rad_s) return ESP_ERR_INVALID_ARG;
    if (!imu->ready) return ESP_ERR_INVALID_STATE;
    for (int axis = 0; axis < 3; ++axis) {
        if (!isfinite(bias_rad_s[axis])) return ESP_ERR_INVALID_ARG;
    }
    for (int axis = 0; axis < 3; ++axis) imu->gyro_bias_rad_s[axis] = bias_rad_s[axis];
    return ESP_OK;
}

esp_err_t p4_imu_deinit(p4_imu_t *imu)
{
    if (!imu) return ESP_ERR_INVALID_ARG;
    if (!imu->dev) return ESP_OK;
    esp_err_t err = i2c_master_bus_rm_device(imu->dev);
    if (err == ESP_OK) *imu = (p4_imu_t){0};
    return err;
}
