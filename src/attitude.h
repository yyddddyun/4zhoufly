#pragma once
#include "imu_types.h"

typedef struct { float w,x,y,z; } Quat;

typedef struct {
    Quat q;         // Hamilton, body (forward/left/up) to world (+Z up)
    float R[3][3];  // same rotation: world = R * body
    float tilt_var; // rad^2 per horizontal error axis; zero until aligned
} Attitude;

// Zero initialization is also valid. First sample must supply plausible +1 g.
// Thereafter rejected gravity observations give a successful gyro-only step.
// False: no estimate committed. Gyro in deg/s, acceleration in g, 0 < dt <= 20 ms.
bool attitude_step(Attitude *s, Sample imu, float dt_s);
void attitude_reset(Attitude *s);
