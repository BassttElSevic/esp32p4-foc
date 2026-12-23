#pragma once

#include "p4_devices.h"

// 由 p4_devices 统一管理 ADC1、LEDC 和两个 I²C 主机的生命周期。
esp_err_t p4_wheels_init(i2c_master_bus_handle_t *shared_bus);
esp_err_t p4_wheels_deinit(void);
