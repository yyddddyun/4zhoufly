from arm_test import run_test

HARNESS = r"""
#include "mpu6500.h"
#include "i2c.h"
#include "clock.h"
#include "cascade.h"

enum { STILL, SPIN, SHAKE, NOISE, INVERTED, ERROR_I2C, RETRY,
       SPIN_X, SPIN_Y, GYRO_SHAKE, LATE_TILT, LOW_G, HIGH_G, SIDE,
       DRIFT, BOARD_1, BOARD_2, TILT_RIGHT, TILT_LEFT, TILT_FRONT, TILT_REAR, BODY_RATE };
static int mode, n, failures;
static uint8_t regs[256];

void delay_ms(uint32_t ms) { (void)ms; }
void delay_us(uint32_t us) { (void)us; }
bool i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    regs[reg] = value;
    return addr == 0x68;
}
bool i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *out, uint8_t len) {
    if (addr != 0x68) return false;
    if (len == 1) {
        *out = reg == 0x75 ? 0x70 : regs[reg];
        return true;
    }
    if (reg != 0x3b || len != 14) return false;
    int i = n++;
    if (mode == ERROR_I2C && i == 32) return false;
    int noise = mode == NOISE ? (i % 2 ? 1 : -1) : 0;
    int shake = mode == SHAKE ? (i % 40 < 20 ? 1200 : -1200) : 0;
    int shift = mode == RETRY || mode == ERROR_I2C ? 5 : 0;
    if (mode == DRIFT) shift = 10;
    // Big-endian accel, temperature, gyro. Invert gravity, not the sensor bias.
    int raw[] = {-187 + shake + 8*noise, 37 - 6*noise,
                 4216 - (mode == INVERTED ? 8192 : 0) + 10*noise, 0,
                 -34 + shift + noise, 21 - shift - noise,
                 -15 + shift + 2*noise + (mode == SPIN ? 82 : 0)};
    switch (mode) {
    // Sensor-frame medians of the four 2026-12-16 holds, converted back
    // to counts including the board's fixed offsets. M1/M2 at the front.
    case TILT_RIGHT: raw[0]=-2505; raw[1]=-388; raw[2]=3483; break;
    case TILT_LEFT:  raw[0]=2014; raw[1]=-195; raw[2]=3516; break;
    case TILT_FRONT: raw[0]=-297; raw[1]=-2651; raw[2]=3235; break;
    case TILT_REAR:  raw[0]=42; raw[1]=2320; raw[2]=3478; break;
    case BODY_RATE: raw[4]+=164; raw[5]+=328; raw[6]-=82; break;
    case SPIN_X: raw[4] -= 32; break;
    case SPIN_Y: raw[5] += 32; break;
    case GYRO_SHAKE: raw[5] += i % 2 ? 16 : -16; break; // zero mean motion
    case LATE_TILT: if (i == 255) raw[1] += 256; break; // still near 1 g
    case LOW_G: raw[2] -= 410; break;
    case HIGH_G: raw[2] += 410; break;
    case SIDE: raw[0] += 4096; raw[2] -= 4096; break;
    // Approximate the two measured means with 256 integer samples.
    case BOARD_1:
        raw[4] = -34 + (i < 90);
        raw[5] =  21 - (i < 20);
        raw[6] = -15 - (i < 49);
        break;
    case BOARD_2:
        raw[4] = -33 + (i < 20);
        raw[5] =  21 - (i < 41);
        raw[6] = -16 - (i < 154);
        break;
    }
    for (int j = 0; j < 7; ++j) {
        out[2*j] = (uint16_t)raw[j] >> 8;
        out[2*j+1] = (uint8_t)raw[j];
    }
    return true;
}

static bool calibrate(int input) {
    mode = input;
    n = 0;
    return mpu6500_calibrate();
}
static bool bias_is(float x, float y, float z) {
    Vec b = mpu6500_gyro_bias_dps();
    return __builtin_fabsf(b.x - x / 16.384f) < .0002f &&
           __builtin_fabsf(b.y - y / 16.384f) < .0002f &&
           __builtin_fabsf(b.z - z / 16.384f) < .0002f;
}
static bool reading(int input, float gz) {
    Sample s;
    mode = input;
    float y = input == SIDE ? -1.f : 0.f;
    float z = input == SIDE ? 0.f : input == INVERTED ? -1.f : 1.f;
    return mpu6500_read(&s) && __builtin_fabsf(s.a.x) < .001f &&
           __builtin_fabsf(s.a.y - y) < .001f && __builtin_fabsf(s.a.z - z) < .001f &&
           __builtin_fabsf(s.g.x) < .1f && __builtin_fabsf(s.g.y) < .1f &&
           __builtin_fabsf(s.g.z - gz) < .1f;
}
static bool body_rate(void) {
    Sample s;
    mode = BODY_RATE;
    return mpu6500_read(&s) && __builtin_fabsf(s.g.x-20.f)<.05f &&
           __builtin_fabsf(s.g.y+10.f)<.05f && __builtin_fabsf(s.g.z+5.f)<.05f;
}
static bool hold(int pose, int roll, int pitch) {
    Sample s;
    Attitude a;
    Cascade pid={0};
    ControlOut o;
    mode = pose;
    attitude_reset(&a);
    if (!mpu6500_read(&s) || !attitude_step(&a,s,.004f) ||
        !cascade_step(&pid,a.q,s.g,0,0,(Quat){.w=1},0,true,.004f,&o)) return false;
    // Down-facing edge: right => +roll, nose => +pitch. Corrections
    // must oppose the disturbance, not act predominantly cross-axis.
    float tilt = roll*a.R[2][1] - pitch*a.R[2][0];
    float correction = roll*o.torque.x + pitch*o.torque.y;
    float cross = roll*o.torque.y - pitch*o.torque.x;
    return tilt>.45f && a.R[2][2]>.65f && correction<-.4f &&
           __builtin_fabsf(cross)<-.3f*correction;
}
static void check(bool ok, const char *name) {
    if (!ok) ++failures;
    const char *prefix = ok ? "PASS " : "FAIL ";
    volatile uint32_t *log = (volatile uint32_t *)0x50000000;
    while (*prefix) *log = *prefix++;
    while (*name) *log = *name++;
    *log = '\n';
}
int main(void) {
    check(!calibrate(STILL) && n == 0, "reject before init");
    regs[0x19] = 3; // pre-load the old divider so a missing write is visible
    bool init = mpu6500_init();
    check(init && regs[0x19] == 0 && regs[0x1a] == 0x01 && regs[0x1b] == 0x18 &&
          regs[0x1c] == 0x10 && regs[0x1d] == 3,
          "1 kHz registers, 184 Hz gyro, 41 Hz accel, original ranges");
    bool accepted = init && calibrate(SPIN);
    bool absorbed = accepted && reading(SPIN, 0) && reading(STILL, -5);
    check(init && !accepted, absorbed ? "Z +5 deg/s absorbed: spinning ~0, stopped ~-5"
                                      : "reject startup Z +5 deg/s");
    check(bias_is(0, 0, 0), "failed startup does not install a bias");
    check(!calibrate(SPIN_X) && !calibrate(SPIN_Y), "reject steady X and Y rotation");
    check(mpu6500_init() && !calibrate(SHAKE), "reject accel shake");
    check(mpu6500_init() && calibrate(NOISE) && reading(STILL, 0), "quiet noise");
    check(mpu6500_init() && calibrate(INVERTED) && reading(INVERTED, 0), "inverted -1 g");
    check(calibrate(SIDE) && reading(SIDE, 0), "sensor +X is body -Y");
    check(calibrate(BOARD_1) && n == 256 && bias_is(-33.65f, 20.92f, -15.19f),
          "board run 1 fractional XYZ bias in deg/s");
    check(calibrate(BOARD_2) && n == 256 && bias_is(-32.92f, 20.84f, -16.60f),
          "board run 2 fractional XYZ bias in deg/s");
    check(mpu6500_init() && calibrate(STILL) && reading(STILL, 0), "still +1 g");
    check(!calibrate(ERROR_I2C) && n == 33, "I2C error mid-calibration");
    check(bias_is(-34, 21, -15) && reading(STILL, 0), "old bias retained");
    check(calibrate(RETRY) && bias_is(-29, 16, -10) && reading(RETRY, 0),
          "retry commits new bias");
    check(!calibrate(DRIFT) && bias_is(-29, 16, -10), "no drift from fixed XYZ reference");
    check(!calibrate(GYRO_SHAKE) && bias_is(-29, 16, -10), "reject zero-mean gyro shake");
    check(!calibrate(LATE_TILT) && n == 256 && bias_is(-29, 16, -10),
          "reject last-sample accel change near 1 g");
    check(!calibrate(LOW_G) && !calibrate(HIGH_G) && bias_is(-29, 16, -10),
          "reject steady 0.9 g and 1.1 g");
    check(!calibrate(SPIN) && reading(RETRY, 0), "spin cannot replace committed bias");
    check(calibrate(STILL) && reading(SPIN, 5), "motion visible after stationary retry");
    check(body_rate(), "sensor gyro XYZ -> body Y,-X,Z after bias subtraction");
    check(hold(TILT_RIGHT,1,0), "board replay: right low -> negative roll correction");
    check(hold(TILT_LEFT,-1,0), "board replay: left low -> positive roll correction");
    check(hold(TILT_FRONT,0,1), "board replay: nose low -> negative pitch correction");
    check(hold(TILT_REAR,0,-1), "board replay: tail low -> positive pitch correction");
    *(volatile uint32_t *)0x50000004 = failures;
    for (;;) {}
}
"""


if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "mpu6500", "attitude", "cascade"))
