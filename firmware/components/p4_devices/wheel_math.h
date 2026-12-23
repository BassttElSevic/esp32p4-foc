#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int64_t time_us;
    uint16_t raw;
    bool valid;
} p4_angle_history_t;

bool p4_speed_update(p4_angle_history_t *prev, uint16_t raw, int64_t now, float *rad_s);
bool p4_dq_pwm(float angle, float d, float q, uint32_t duty[3]);
void p4_phase_currents(const float mv[2], const float zero[2], float current_ma[3]);
#define P4_RAD_PER_COUNT (6.28318530718f / 4096.0f)
#define P4_PWM_NEUTRAL 512U
