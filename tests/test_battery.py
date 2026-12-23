"""Cortex-M3 regression tests for the PA5 debug monitor."""
from arm_test import run_test

HARNESS = r"""
#include "battery.h"
static int failures;
static BatteryFilter f;
static BatteryReading b;
static void check(int ok, const char *msg) {
    volatile uint32_t *log=(volatile uint32_t *)0x50000000;
    if (!ok) ++failures;
    const char *s=ok ? "PASS " : "FAIL ";
    while (*s) *log=*s++;
    while (*msg) *log=*msg++;
    *log='\n';
}
static void repeat(uint32_t raw, unsigned count) {
    while (count--) battery_push(&f,&b,raw);
}
int main(void) {
    repeat(0,4);
    check(b.status==VBAT_WAIT, "battery: no partial estimate at startup");
    repeat(0,1);
    check(b.status==VBAT_NEAR_ZERO && !b.mv, "battery: near-zero input not treated as a cell");
    repeat(2296,5);
    check(b.status==VBAT_MEASURED && b.mv==3701 && b.raw==2296, "battery: equal divider at about 3.7 V");
    repeat(2604,2); repeat(2608,2); repeat(2606,1);
    check(b.mv==4200 && !b.errors, "battery: five sample mean at about 4.2 V");
    repeat(2296,3); repeat(4095,1);
    check(b.status==VBAT_CLIPPED && !b.mv && b.errors==1, "battery: full-scale invalidates previous estimate");
    repeat(0,2); repeat(UINT32_MAX,1);
    check(b.status==VBAT_FAULT && !b.mv && b.errors==2, "battery: ADC fault discards partial window");
    repeat(4094,4);
    check(b.status==VBAT_FAULT, "battery: fault persists until fresh full window");
    repeat(4094,1);
    check(b.status==VBAT_MEASURED && b.mv==6598 && b.errors==2, "battery: no overflow at top valid code");
    *(volatile uint32_t *)0x50000004=failures;
    for (;;) {}
}
"""
if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS))
