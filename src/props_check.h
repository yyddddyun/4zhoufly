#pragma once
#include "drive.h"

enum { CHECK_CAP=150u, CHECK_LINK_MS=80u };
typedef struct {
    uint32_t since, started, last_tick, motor, duty;
    bool waiting;
} PropsCheck;

void check_stop(PropsCheck *s, DriveReport *out, Remote *rc, Pipeline *p, unsigned reason);
void check_step(PropsCheck *s, DriveReport *out, Remote *rc, Pipeline *p,
                DriveBattery b, uint32_t now, float dt);
