#pragma once
#include "drive_status.h"

// SWD only, held in RAM. No Flash storage or EEPROM writes.
enum { STOP_WORDS=32, STOP_MAGIC=0x5446, STOP_COMMIT=0xa55a };
typedef struct { uint16_t w[STOP_WORDS]; } StopRecord;
typedef struct {
    uint16_t arm_mv, window[8], min_mv, max_mv;
} StopTrace;
_Static_assert(sizeof(StopRecord)==64, "SWD stop ABI");

static inline void trace_window(StopTrace *t, const BatteryFilter *f, uint32_t mv)
{
    for (unsigned i=1;i<8;i++) t->window[i-1]=t->window[i];
    t->window[7]=(uint16_t)mv;
    t->min_mv=(uint16_t)battery_mv(f->min_raw,1);
    t->max_mv=(uint16_t)battery_mv(f->max_raw,1);
}

static inline uint16_t stop_crc(const StopRecord *r)
{
    uint16_t crc=0xffffu;
    for (unsigned i=0;i<30;i++) {
        crc^=r->w[i];
        for (unsigned bit=0;bit<16;bit++)
            crc=(crc&1u) ? (crc>>1)^0xa001u : crc>>1;
    }
    return crc;
}

static inline uint16_t short_ms(uint32_t ms) { return ms>65535 ? 65535 : (uint16_t)ms; }

// See tools/read_stops.ps1. The history ends at the first LAND or
// direct stop, before a post-cut voltage rebound can overwrite it.
static inline StopRecord stop_encode(const volatile DriveEvents *e, const StopTrace *t)
{
    const volatile DriveEvent *s=&e->stop, *l=&e->landing;
    StopRecord r={.w={STOP_MAGIC,1,s->phase_before,s->reason,s->mv,s->adc_status,
        short_ms(s->adc_age_ms),short_ms(s->rc_age_ms),s->lift,s->keys,
        s->duty[0],s->duty[1],s->duty[2],s->duty[3],
        l->phase_before,l->reason,l->mv,l->phase_before ? short_ms(s->ms-l->ms) : 0,
        t->arm_mv,t->min_mv,t->max_mv,short_ms(s->ms/1000u)}};
    for (unsigned i=0;i<8;i++) r.w[22+i]=t->window[i];
    r.w[30]=stop_crc(&r);
    r.w[31]=STOP_COMMIT;
    return r;
}

// A new arming clears the live events, not this history. Four recent
// stops are retained until reset. Commit each slot only after its CRC.
typedef struct { uint32_t count; StopRecord slots[4]; } StopHistory;
_Static_assert(sizeof(StopHistory)==260, "SWD history ABI");
