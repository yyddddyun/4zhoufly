#pragma once
#include "cascade.h"
#include "vertical.h"

typedef struct {
    Attitude attitude;
    Vertical vertical;
    Cascade pid;
    ControlOut output;
    bool datum_frozen; // latched on first movement, never follows pressure in motion
    bool attitude_valid, height_valid, control_valid;
    float datum_residual_pa; // sub-float corrections near 100000 Pa, desk only
} Pipeline;

// No hardware dependencies. NULL imu denotes a missed sample, not zero motion.
void pipeline_reset(Pipeline *s);
void pipeline_estimate(Pipeline *s, const Sample *imu, float dt_s,
                       bool fresh, float pressure_pa, bool stationary);
void pipeline_control(Pipeline *s, const Sample *imu, float dt_s, const Setpoint *target);
void pipeline_step(Pipeline *s, const Sample *imu, float dt_s,
                   bool fresh, float pressure_pa, Setpoint target);
