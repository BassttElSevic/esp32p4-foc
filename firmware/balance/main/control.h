#pragma once
#include <stdbool.h>

typedef struct {
    float zero[2];   // electrical phase offsets, radians
    float axis[3];   // positive wheel rotation axis in sensor coordinates
    float up[3];     // accelerometer direction at mechanical upright
} mounting_t;

typedef struct {
    mounting_t mount;
    float pitch, rate, speed[2], travel[2], q[2], saturated_s;
    float start_pitch, position; // mean rotation relative to ground since enable, rad
} balance_t;

float electrical(int i, float raw_rad, float zero);
float dot(const float a[3], const float b[3]);
bool balance_init(balance_t *b, const mounting_t *m, const float accel[3]);
const char *balance_step(balance_t *b, float dt, const float a[3], const float g[3],
                         float w1, float w2);
