#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#include "imu_types.h"
typedef struct { uint8_t seq, throttle; int8_t roll,pitch,yaw; bool arm; } Command;
typedef enum { LOCKED, READY, HOLD, ARMED } Mode;
typedef struct {
    Mode mode;
    uint32_t last_rx, hold_start;
    bool have_rx;
    Command cmd;
    float roll, pitch; // degrees; roll + = right down, pitch + = nose up
    Vec integral;
    uint16_t motor[4]; // permille, logical FL, FR, RR, RL
} FC;
uint8_t crc8(const uint8_t *p,int n);
bool receive(FC *f,const uint8_t p[PACKET_SIZE],uint32_t now);
void stop(FC *f);
void update(FC *f,Sample s,bool healthy,uint32_t now,uint32_t dt_us);
