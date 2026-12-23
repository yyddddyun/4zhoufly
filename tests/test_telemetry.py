from arm_test import run_test

HARNESS = r"""
#include "telemetry.h"
#include <math.h>
#include <string.h>

static int failures;
static void check(bool ok, const char *name)
{
    if (!ok) ++failures;
    volatile uint32_t *log = (volatile uint32_t *)0x50000000;
    const char *prefix = ok ? "PASS " : "FAIL ";
    while (*prefix) *log = *prefix++;
    while (*name) *log = *name++;
    *log = '\n';
}

static bool row(Quat q, float z, float vz, const char *want)
{
    uint8_t line[ESTIMATE_LINE_CAPACITY];
    uint32_t n = telemetry_encode(line,q,z,vz);
    return n == strlen(want) && n > 31 && n <= 62 && !memcmp(line, want, n);
}

int main(void)
{
    uint8_t line[ESTIMATE_LINE_CAPACITY];
    check(row((Quat){1,0,-.000001f,0},0,0,
          "1.00000,0.00000,0.00000,0.00000,0.000,0.000\r\n"), "level FireWater CSV and CRLF");
    check(row((Quat){.70710678f,0,-.70710678f,0},12.125f,-.0316f,
          "0.70711,0.00000,-0.70711,0.00000,12.125,-0.032\r\n"), "quarter turn and signed vertical speed");
    check(row((Quat){-.5f,-.5f,-.5f,-.5f},-5000,-150,
          "-0.50000,-0.50000,-0.50000,-0.50000,-5000.000,-150.000\r\n"), "maximum width fits two packets");
    check(!telemetry_encode(line,(Quat){1,0,0,NAN},1,1) &&
          !telemetry_encode(line,(Quat){1,0,0,0},INFINITY,1) &&
          !telemetry_encode(line,(Quat){1,0,0,0},1,-151), "invalid telemetry suppressed");
    *(volatile uint32_t *)0x50000004 = failures;
    for (;;) {}
}
"""

if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "telemetry"))
