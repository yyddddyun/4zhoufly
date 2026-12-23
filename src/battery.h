#pragma once
#include <stdint.h>

// PA5: R6 = R7 = 10k. VDDA is nominal, not a measured reference.
// Never infer chemistry, capacity or state of charge from voltage alone.
enum { VBAT_VDDA_MV = 3300u, VBAT_FULL = 4095u };
enum { VBAT_WINDOW = 5u };
enum { VBAT_WAIT, VBAT_NEAR_ZERO, VBAT_MEASURED, VBAT_CLIPPED, VBAT_FAULT };
typedef struct {
    uint32_t raw, mv, status, errors;
} BatteryReading;
typedef struct {
    uint32_t sum, count;
} BatteryFilter;

static inline uint32_t battery_mv(uint32_t sum, uint32_t count)
{
    const uint32_t denom = count * VBAT_FULL;
    return (sum * 2u * VBAT_VDDA_MV + denom/2u) / denom;
}

static inline void battery_push(BatteryFilter *f, BatteryReading *out, uint32_t raw)
{
    out->raw = raw;
    if (raw >= VBAT_FULL) {
        *f = (BatteryFilter){0};
        out->mv = 0;
        out->status = raw == VBAT_FULL ? VBAT_CLIPPED : VBAT_FAULT;
        ++out->errors;
        return;
    }
    f->sum += raw;
    if (++f->count == VBAT_WINDOW) {
        out->mv = battery_mv(f->sum,VBAT_WINDOW);
        out->status = out->mv < 100u ? VBAT_NEAR_ZERO : VBAT_MEASURED;
        f->sum=f->count=0;
    }
}
