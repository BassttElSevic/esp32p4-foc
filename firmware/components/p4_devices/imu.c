#include "p4_imu.h"

#include <math.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* InvenSense RM-MPU-6000A-00 and RM-MPU-6500A-00. U6 ties AD0 to GND. */
enum {
    MPU_ADDR = 0x68,
    MPU6050_ID = 0x68,
    MPU6500_ID = 0x70,
    SMPLRT_DIV = 0x19,
    INT_ENABLE = 0x38,
    INT_STATUS = 0x3a,
    DATA_RDY = 0x01,
    PWR_MGMT_1 = 0x6b,
    WHO_AM_I = 0x75,
    TIMEOUT_MS = 10,
};

static esp_err_t read_regs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(dev, &reg, 1, buf, n, TIMEOUT_MS);
}

static esp_err_t configure(p4_imu_t *imu)
{
    i2c_master_dev_handle_t dev = imu->dev;
    esp_err_t err = read_regs(dev, WHO_AM_I, &imu->who_am_i, 1);
    if (err != ESP_OK) return err;
    const bool is6500 = imu->who_am_i == MPU6500_ID;
    if (!is6500 && imu->who_am_i != MPU6050_ID) return ESP_ERR_INVALID_RESPONSE;

    /* Reset only this chip. Do not reset its shared I2C controller. */
    const uint8_t reset[] = {PWR_MGMT_1, 0x80};
    err = i2c_master_transmit(dev, reset, sizeof(reset), TIMEOUT_MS);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(100));

    /* Select PLL clock and enable all axes. */
    const uint8_t power[] = {PWR_MGMT_1, 0x01, 0x00};
    err = i2c_master_transmit(dev, power, sizeof(power), TIMEOUT_MS);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(50));

    /* 1 kHz, DLPF=3, +/-500 dps, +/-4 g. The 6500 has a separate accel
     * filter in 0x1d. Do not write that register on the 6050. */
    const uint8_t config[] = {SMPLRT_DIV, 0, 3, 0x08, 0x08, 3};
    const size_t len = is6500 ? sizeof(config) : sizeof(config) - 1;
    err = i2c_master_transmit(dev, config, len, TIMEOUT_MS);
    if (err != ESP_OK) return err;
    /* Poll INT_STATUS, cleared on read. No ESP GPIO is wired to INT. */
    const uint8_t irq[] = {INT_ENABLE, DATA_RDY};
    err = i2c_master_transmit(dev, irq, sizeof(irq), TIMEOUT_MS);
    if (err != ESP_OK) return err;
    uint8_t check[sizeof(config) - 1];
    err = read_regs(dev, PWR_MGMT_1, check, sizeof(power) - 1);
    if (err != ESP_OK) return err;
    if (memcmp(check, power + 1, sizeof(power) - 1)) return ESP_ERR_INVALID_RESPONSE;
    err = read_regs(dev, SMPLRT_DIV, check, len - 1);
    if (err != ESP_OK) return err;
    if (memcmp(check, config + 1, len - 1)) return ESP_ERR_INVALID_RESPONSE;
    err = read_regs(dev, INT_ENABLE, check, 1);
    if (err != ESP_OK) return err;
    if (check[0] != DATA_RDY) return ESP_ERR_INVALID_RESPONSE;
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
    err = configure(imu);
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

static esp_err_t read_frame(p4_imu_t *imu, p4_imu_sample_t *out, bool require_fresh)
{
    if (!imu || !out) return ESP_ERR_INVALID_ARG;
    if (!imu->ready) return ESP_ERR_INVALID_STATE;
    /* Read-to-clear INT_STATUS and all seven channels in one transaction. */
    uint8_t burst[15];
    esp_err_t err = read_regs(imu->dev, INT_STATUS, burst, sizeof(burst));
    if (err == ESP_ERR_NOT_FOUND) return ESP_ERR_INVALID_RESPONSE;
    if (err != ESP_OK) return err;
    if (require_fresh && !(burst[0] & DATA_RDY)) return ESP_ERR_NOT_FOUND;
    const uint8_t *frame = burst + 1;
    const int16_t temp = signed_be16(frame + 6);
    p4_imu_sample_t sample = {
        .timestamp_us = esp_timer_get_time(),
        .temperature_c = imu->who_am_i == MPU6500_ID
            ? temp / 333.87f + 21.0f : temp / 340.0f + 36.53f,
    };
    for (int axis = 0; axis < 3; ++axis) {
        sample.accel_m_s2[axis] = signed_be16(frame + 2 * axis) * (9.80665f / 8192.0f);
        sample.gyro_rad_s[axis] = signed_be16(frame + 8 + 2 * axis) *
                                  (0.01745329252f / 65.5f) - imu->gyro_bias_rad_s[axis];
    }
    *out = sample;
    return ESP_OK;
}

esp_err_t p4_imu_read(p4_imu_t *imu, p4_imu_sample_t *out)
{
    return read_frame(imu, out, false);
}

esp_err_t p4_imu_read_fresh(p4_imu_t *imu, p4_imu_sample_t *out)
{
    return read_frame(imu, out, true);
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
