#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int32_t steps;  // 启动后累计的有符号正交边沿数，非机械格数
    bool pressed;   // 按键稳定 20 ms 后更新，按下为 true
} p4_panel_sample_t;

typedef struct {
    uint8_t r, g, b;
} p4_rgb_t;

// 板载 EC11 和两颗 WS2812B-V6，共用一个实例。由同一任务串行调用。
esp_err_t p4_panel_init(void);
// 建议每 1 ms 轮询一次，过慢会丢失正交边沿。
esp_err_t p4_panel_poll(p4_panel_sample_t *out);
// 先 LED2 再 LED6。等待 RMT 发送、锁存完成，勿放入电流环。
esp_err_t p4_panel_show(p4_rgb_t first, p4_rgb_t second);
// 释放引脚和 RMT，灯珠保持上一帧。需要熄灯时先发送全黑。
esp_err_t p4_panel_deinit(void);

#ifdef __cplusplus
}
#endif
