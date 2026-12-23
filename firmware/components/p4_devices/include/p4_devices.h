#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "p4_imu.h"

#ifdef __cplusplus
extern "C" {
#endif

// M1/M2 指接线端子，不能由照片推断哪一路是左轮。
typedef enum { P4_M1, P4_M2, P4_WHEEL_COUNT } p4_wheel_id_t;

typedef struct {
    int64_t timestamp_us;       // AS5600 读完时刻
    uint16_t raw_angle;         // 单圈 0..4095
    uint8_t magnet_status;      // STATUS 原始值，ML/MH 为磁场强弱告警
    float angle_rad;            // AS5600 机械角，范围 [0, 2π)
    float speed_rad_s;          // 原始机械角增量 / 采样间隔
    bool speed_valid;           // 首帧、失联恢复或长间隔后为 false
    float adc_mv[2];            // GPIO 对应的 U、V 两相采样电压
    float current_ma[3];        // 按电机端子 U、V、W 排列，W 由 U、V 重构
} p4_wheel_sample_t;

typedef struct {
    p4_wheel_sample_t wheel[P4_WHEEL_COUNT];
    p4_imu_sample_t imu;
} p4_sample_t;

// 单个控制任务持有设备。初始化后两路 EN 均为低，面板由调用方按需初始化。
esp_err_t p4_devices_init(void);
// 架空轮组测试可单独初始化双轮，不读写 IMU。只用 p4_wheel_read 分别采样。
esp_err_t p4_devices_init_wheels(void);
esp_err_t p4_devices_deinit(void);
void p4_devices_stop(void);

// 顺序采样，只有全部成功才更新 out。单独读取适用于轮和 IMU 分频运行。
esp_err_t p4_devices_read(p4_sample_t *out);
// 已初始化时返回 WHO_AM_I (0x68 / 0x70)，否则返回 0。
uint8_t p4_devices_imu_id(void);
esp_err_t p4_devices_read_imu(p4_imu_sample_t *out);
// 所有 IMU 读取均消费 DATA_RDY。无更新时返回 ESP_ERR_NOT_FOUND，保持 out 不变，
// 不自动停机。调用者应跳过本帧，超过采样时限须主动停机。其他错误会禁能双轮。
esp_err_t p4_devices_read_imu_fresh(p4_imu_sample_t *out);
esp_err_t p4_devices_set_gyro_bias(const float bias_rad_s[3]);
esp_err_t p4_wheel_read(p4_wheel_id_t id, p4_wheel_sample_t *out);

// 必须先有新鲜的编码器和电流读数。使能时三相占空比相等。
// theta_e 是已标定的电角度，d/q 是相对于母线的调制比，非伏特或电流给定。
esp_err_t p4_wheel_enable(p4_wheel_id_t id);
esp_err_t p4_wheel_set_dq(p4_wheel_id_t id, float theta_e, float d, float q);
esp_err_t p4_wheel_disable(p4_wheel_id_t id);

#ifdef __cplusplus
}
#endif
