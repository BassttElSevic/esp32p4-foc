#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Zero-initialize before first use. Serialize all calls for a given IMU.
 * The bus belongs to the caller and may also host an AS5600. */
typedef struct {
    i2c_master_dev_handle_t dev;
    float gyro_bias_rad_s[3];
    bool ready;
    uint8_t who_am_i; /* 0x68 (MPU-6050) or 0x70 (MPU-6500) when ready. */
} p4_imu_t;

typedef struct {
    float accel_m_s2[3];  /* Sensor X/Y/Z, includes gravity at rest. */
    float gyro_rad_s[3];  /* Sensor X/Y/Z, bias subtracted. */
    float temperature_c;
    int64_t timestamp_us; /* esp_timer time at read completion, not the sensor clock. */
} p4_imu_sample_t;

/* MPU-6050 or MPU-6500 at 0x68 (AD0 low). Internal 1 kHz, +/-4 g, +/-500 deg/s. */
esp_err_t p4_imu_init(p4_imu_t *imu, i2c_master_bus_handle_t bus);
/* Returns the latest complete frame, possibly repeated. Both read calls consume
 * DATA_RDY. On any error the caller's output is unchanged. */
esp_err_t p4_imu_read(p4_imu_t *imu, p4_imu_sample_t *out);
/* One burst, no retries. ESP_ERR_NOT_FOUND means no new DATA_RDY since the
 * previous read. Skip this frame and enforce a deadline in the control loop. */
esp_err_t p4_imu_read_fresh(p4_imu_t *imu, p4_imu_sample_t *out);
/* Absolute zero-rate offsets in sensor axes. Reset to zero on initialization. */
esp_err_t p4_imu_set_gyro_bias(p4_imu_t *imu, const float bias_rad_s[3]);
esp_err_t p4_imu_deinit(p4_imu_t *imu);

#ifdef __cplusplus
}
#endif
