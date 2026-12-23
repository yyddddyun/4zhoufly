from arm_test import run_test

HARNESS = r"""
#include "spl06.h"
#include "clock.h"
#include "i2c.h"

/* Packed c0,c1,c00,c10,c01,c11,c20,c21,c30, including both sign choices
 * at the two shared byte boundaries. Expected outputs are fixed vectors. */
static const uint8_t cal_a[] = { /* 51,-101,98875,-16001,327,-201,-512,128,-96 */
    0x03,0x3f,0x9b,0x18,0x23,0xbf,0xc1,0x7f,0x01,0x47,
    0xff,0x37,0xfe,0x00,0x00,0x80,0xff,0xa0
};
static const uint8_t cal_b[] = { /* -11,123,-44567,297654,-300,400,-160,-135,72 */
    0xff,0x50,0x7b,0xf5,0x1e,0x94,0x8a,0xb6,0xfe,0xd4,
    0x01,0x90,0xff,0x60,0xff,0x79,0x00,0x48
};

static uint8_t addr, regs[256], fail_reg, boot_bits;
static unsigned elapsed, reads, writes, bursts, pairs, failures;
static bool bad_write, corrupt_cfg;

static void sensor(uint8_t address, const uint8_t *cal)
{
    addr = address;
    regs[13] = 0x10;
    for (int i = 0; i < 18; ++i) regs[16+i] = cal[i];
    boot_bits = 0xc0;
    fail_reg = 0xff;
    elapsed = reads = writes = bursts = pairs = 0;
    bad_write = corrupt_cfg = false;
}

void delay_ms(uint32_t ms) { elapsed += ms * 1000u; }
void delay_us(uint32_t us) { elapsed += us; }
uint32_t time_cycles(void) { return elapsed * 72u; }
uint32_t time_cycles_per_us(void) { return 72u; }

bool i2c_write_reg(uint8_t a, uint8_t reg, uint8_t value)
{
    ++writes;
    if (a != addr || (regs[13] != 0x10 && regs[13] != 0x11)) {
        bad_write = true;
        return false;
    }
    if (reg == fail_reg) return false;
    if (reg == 12 && value == 9) {
        for (int i = 0; i <= 9; ++i) regs[i] = 0;
        elapsed = 0;
        return true;
    }
    if (reg < 6 || reg > 9 || regs[8] != 0xc0) return false;
    regs[reg] = reg == 8 ? (0xc0 | (value & 7)) : value;
    return true;
}

bool i2c_read_regs(uint8_t a, uint8_t reg, uint8_t *out, uint8_t len)
{
    ++reads;
    if (a != addr) {
        if (a == 0x76 && addr == 0x77 && reg == 13 && len == 1) {
            *out = 0x42;  /* unrelated device: never reset it */
            return true;
        }
        return false;
    }
    if (reg == fail_reg) return false;
    if (reg == 8 && !(regs[8] & 7) && elapsed >= 20000) regs[8] = boot_bits;
    if (reg == 16 && (len != (regs[13] == 0x11 ? 21 : 18) || regs[8] != 0xc0)) return false;
    if (reg == 0 && len != 6 && len != 3) return false;
    for (int i = 0; i < len; ++i) out[i] = regs[reg+i];
    if (reg == 6 && corrupt_cfg) out[0] ^= 1;
    if (reg == 0) {
        ++bursts;
        regs[8] &= ~0x10;
        if (len == 6) { regs[8] &= ~0x20; ++pairs; }
    }
    return true;
}

static void check(bool ok, const char *name)
{
    if (!ok) ++failures;
    volatile uint32_t *log = (volatile uint32_t *)0x50000000;
    const char *prefix = ok ? "PASS " : "FAIL ";
    while (*prefix) *log = *prefix++;
    while (*name) *log = *name++;
    *log = '\n';
}

static void sample(uint32_t p, uint32_t t)
{
    for (int i = 0; i < 3; ++i) {
        regs[2-i] = p >> (8*i);
        regs[5-i] = t >> (8*i);
    }
    regs[8] |= 0x30;
}

/* Check both transactional outputs and the per-call I2C budget. */
static bool poll(int rc, float pa, float deg, unsigned expected_reads)
{
    float p = -1.0f, t = -99.0f;
    unsigned before = reads, w = writes, us = elapsed;
    if (spl06_poll(&p, &t) != rc || reads-before != expected_reads ||
        writes != w || elapsed != us) return false;
    if (rc != 1) return p == -1.0f && t == -99.0f;
    return __builtin_fabsf(p-pa) < 0.02f && __builtin_fabsf(t-deg) < 0.001f;
}

static bool cadence(unsigned rate, uint32_t raw_quarter)
{
    // Prime the temperature cache. Cross the 32-bit DWT wrap during the test.
    elapsed = 59640000;
    sample(raw_quarter, 131072);
    if (!poll(1, 94912.4375f, 0.25f, 2)) return false;
    unsigned count = bursts, tc = pairs;
    for (unsigned i = 1; i <= 250; ++i) {
        elapsed += 4000;
        if (i*16/250 != (i-1)*16/250) regs[8] |= 0x20;
        if (i*rate/250 != (i-1)*rate/250) {
            regs[8] |= 0x10;
            if (!poll(1, 94912.4375f, 0.25f, 2)) return false;
        } else if (!poll(0, 0, 0, 1)) return false;
    }
    return bursts-count == rate && pairs-tc == 16;
}

int main(void)
{
    sensor(0, cal_a);
    check(poll(-1, 0, 0, 0) && !spl06_init() && !writes, "uninitialized / absent");
    sensor(0x76, cal_a);
    regs[13] = 0x42;
    check(!spl06_init() && !writes, "wrong chip ID");
    sensor(0x76, cal_a);
    boot_bits = 0x40;
    check(!spl06_init() && elapsed <= 50000, "bounded coefficient timeout");
    boot_bits = 0x80;
    check(!spl06_init() && elapsed <= 50000, "bounded sensor timeout");
    sensor(0x76, cal_a);
    for (int i = 0; i < 18; ++i) regs[16+i] = 0;
    check(!spl06_init(), "empty calibration");
    for (int i = 0; i < 18; ++i) regs[16+i] = 0xff;
    check(!spl06_init(), "erased calibration");
    sensor(0x76, cal_a);
    fail_reg = 16;
    check(!spl06_init(), "calibration read failure");
    fail_reg = 9;
    check(!spl06_init(), "config write failure");
    fail_reg = 0xff;
    corrupt_cfg = true;
    check(!spl06_init(), "config readback mismatch");

    sensor(0x76, cal_a);
    check(spl06_init() && spl06_address() == 0x76 && spl06_id() == 0x10 &&
          regs[6] == 0x70 && regs[7] == 0xc0 && regs[8] == 0xc7 && regs[9] == 0,
          "SPL06 delayed boot / 128 Hz pressure / 16 Hz external temperature / no shift");
    float v;
    check(spl06_poll(0, &v) == -1 && spl06_poll(&v, 0) == -1, "null outputs");
    check(poll(0, 0, 0, 1), "idle");
    regs[8] = 0xd7;
    check(poll(0, 0, 0, 1), "pressure waits for initial temperature");
    regs[8] = 0xe7;
    check(poll(0, 0, 0, 1) && !bursts, "temperature only");
    sample(-262144, -65536);
    check(poll(1, 106702.0625f, 38.125f, 2), "negative raw P and T / signed coefficients");
    check(poll(0, 0, 0, 1), "no stale repeat");
    sample(-262144, 131072);
    check(poll(1, 106874.375f, 0.25f, 2), "same raw pressure, different compensation");
    sample(131072, 0);
    regs[8] &= ~0x20;
    check(poll(1, 94912.4375f, 0.25f, 2) && poll(0, 0, 0, 1),
          "pressure only uses cached scaled temperature exactly once");
    check(cadence(128, 131072), "4 ms polling / 128 pressure updates, 16 temperatures");
    elapsed += 250000;
    regs[8] |= 0x10;
    check(poll(0,0,0,1), "expired temperature blocks pressure");
    regs[8] |= 0x20;
    check(poll(1,94912.4375f,0.25f,2), "fresh pair resumes compensation");
    fail_reg = 8;
    check(poll(-1, 0, 0, 1), "status NACK");
    sample(131072, 131072);
    fail_reg = 0;
    check(poll(-1, 0, 0, 2), "burst NACK");
    fail_reg = 0xff;
    check(poll(1, 94912.4375f, 0.25f, 2), "recover on next poll");
    sample(2621440, 131072);
    check(poll(-1, 0, 0, 2), "pressure out of range");
    sample(131072, 524288);
    check(poll(-1, 0, 0, 2), "temperature out of range");
    regs[8] |= 0x10;
    check(poll(0, 0, 0, 1), "invalid temperature cannot poison next observation");
    sample(0, 0);
    check(poll(-1, 0, 0, 2), "blank data");
    sample(-1, -1);
    check(poll(-1, 0, 0, 2), "all ones data");
    regs[8] = 0xff;
    check(poll(-1, 0, 0, 1), "invalid status");
    regs[8] = 0xc0;
    check(poll(-1, 0, 0, 1), "lost continuous mode");

    sensor(0x76, cal_a);
    regs[13] = 0x11; // SPA06, C31=-128, C40=256 (packed 12-bit)
    regs[34] = 0xf8; regs[35] = 0x01; regs[36] = 0x00;
    // Independent raw values for the same physical input at each oversampling level.
    const int kp = SPA_PRESSURE_HZ == 50 ? 7864320 : SPA_PRESSURE_HZ == 100 ? 3670016 : 524288;
    const unsigned prs = SPA_PRESSURE_HZ == 50 ? 0xd3 : SPA_PRESSURE_HZ == 100 ? 0xe2 : 0xf0;
    check(spl06_init() && spl06_id() == 0x11 && regs[6] == prs && regs[7] == 0x40 &&
          regs[8] == 0xc7 && regs[9] == 0 && spl06_address() == 0x76,
          "SPA06 pressure preset / 16 Hz temperature / 21-byte trim / no shift");
    sample(-kp/2, 131072); // p=-0.5, t=0.25, delta=+4+16 Pa
    check(poll(1, 106894.375f, 0.25f, 2), "SPA06 signed C31 and C40 compensation");
    regs[34] = 0x08; regs[35] = 0x0f; regs[36] = 0x00;
    check(spl06_init(), "SPA06 reinit");
    regs[8] |= 0x10;
    check(poll(0,0,0,1), "reinit discards temperature cache");
    sample(-kp/2, 131072);
    check(poll(1, 106854.375f, 0.25f, 2), "SPA06 negative quartic coefficient");
    regs[34] = regs[35] = regs[36] = 0;
    check(spl06_init() && cadence(SPA_PRESSURE_HZ, kp/4),
          "4 ms polling / SPA06 fresh pressure at configured rate, 16 temperatures");
    sensor(0x77, cal_b);
    check(spl06_init() && !bad_write && spl06_address() == 0x77 &&
          spl06_id() == 0x10, "alternate address, skip other device");
    sample(262144, 131072);
    check(poll(1, 104195.5625f, 25.25f, 2), "negative c0/c00, positive c1/c10");
    sensor(0, cal_a);
    check(!spl06_init() && !spl06_address() && !spl06_id() &&
          poll(-1, 0, 0, 0), "failed reinit invalidates old state");
    *(volatile uint32_t *)0x50000004 = failures;
    for (;;) {}
}
"""


if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "spl06"))
