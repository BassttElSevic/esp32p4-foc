#pragma once
// Public template. Use a private calibration.local.h with this vehicle's measurements.
#if __has_include("calibration.local.h")
#include "calibration.local.h"
#else
// Placeholder identity and invalid pose keep the vehicle disabled.
#define VEHICLE_MAC {0,0,0,0,0,0}
#define VEHICLE_IMU 0x70
#define VEHICLE_BIAS {0.0f,0.0f,0.0f}
#define VEHICLE_MOUNT { .zero={0,0}, .axis={0,0,0}, .up={0,0,0} }
#endif
