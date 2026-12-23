#include "wheel_math.h"
#include <math.h>

bool p4_speed_update(p4_angle_history_t *prev, uint16_t raw, int64_t now, float *rad_s)
{
    int64_t dt = now - prev->time_us;
    int delta = (int)raw - prev->raw;
    if (delta > 2048) delta -= 4096;
    if (delta < -2048) delta += 4096;
    // 整半圈无法判向。跨样点的实际位移必须小于半圈。
    bool ok = prev->valid && dt > 0 && dt <= 50000 && delta != 2048 && delta != -2048;
    *rad_s = ok ? delta * P4_RAD_PER_COUNT * (1e6f / (float)dt) : 0.0f;
    *prev = (p4_angle_history_t){ .time_us = now, .raw = raw, .valid = true };
    return ok;
}

bool p4_dq_pwm(float angle, float d, float q, uint32_t duty[3])
{
    // 20 kHz、10 bit。超出原台架 0.4 调制限制时拒绝整帧，避免逐相削顶。
    if (!isfinite(angle) || !isfinite(d) || !isfinite(q) || hypotf(d, q) > 0.4f)
        return false;
    float c = cosf(angle), s = sinf(angle);
    float alpha = d*c - q*s, beta = d*s + q*c;
    float phase[] = { alpha, -0.5f*alpha + 0.8660254f*beta,
                             -0.5f*alpha - 0.8660254f*beta };
    for (int i = 0; i < 3; ++i)
        duty[i] = (uint32_t)((0.5f + phase[i]) * 1024.0f + 0.5f);
    return true;
}

void p4_phase_currents(const float mv[2], const float zero[2], float current_ma[3])
{
    // INA199A1，15 mΩ × 50 = 0.75 mV/mA，驱动器流向电机为正。
    current_ma[0] = (mv[0] - zero[0]) / 0.75f;
    current_ma[1] = (mv[1] - zero[1]) / 0.75f;
    current_ma[2] = -(current_ma[0] + current_ma[1]);
}
