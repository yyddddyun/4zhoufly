from arm_test import run_test

HARNESS = r"""
#include "vertical.h"
#include "spl06.h"
#include <math.h>

static Vertical s;
static Attitude att;
static const Vec up = {0,0,1};
static const float dt = .004f, p0 = 101325.f;
static int failures;
static volatile union { uint32_t bits; float f; } bad = {0x7fc00000u}, inf = {0x7f800000u};

static void check(bool ok, const char *name)
{
    if (!ok) ++failures;
    volatile uint32_t *log = (volatile uint32_t *)0x50000000;
    const char *prefix = ok ? "PASS " : "FAIL ";
    while (*prefix) *log = *prefix++;
    while (*name) *log = *name++;
    *log = '\n';
}

static bool tick(Vec a, bool fresh, float pa)
{
    return vertical_step(&s, &att, a, dt, fresh, pa);
}

static bool reference(void)
{
    if (!attitude_step(&att, (Sample){.a=up}, dt)) return false;
    for (int i=0; i<16; ++i) {
        if (tick(up,false,80000.f) || tick(up,true,i&1 ? p0+3 : p0-3) != (i==15))
            return false;
    }
    return s.p0 == p0 && s.age == 0.f && s.z == 0.f && s.vz == 0.f;
}

static bool reset_at(Vec a)
{
    attitude_reset(&att);
    vertical_reset(&s);
    if (!attitude_step(&att, (Sample){.a=a}, dt)) return false;
    for (int i=0; i<16; ++i)
        if (tick(a,true,p0) != (i==15)) return false;
    return true;
}

static bool tilt(void)
{
    // Gravity along (0,.8,.6); add 0.5 g in the horizontal plane.
    Vec a = {0,.8f,.6f};
    if (!reset_at(a)) return false;
    for (int i=0; i<250; ++i)
        if (!tick((Vec){0,1.1f,.2f}, i%16==0, p0)) return false;
    if (fabsf(s.az)>.0001f || fabsf(s.z)>.0001f || fabsf(s.vz)>.0001f) return false;
    if (!reset_at((Vec){1,0,0}) || !tick((Vec){1.1f,0,0},false,0) ||
        fabsf(s.az-.980665f)>.0001f) return false;
    return reset_at((Vec){0,0,-1}) && tick((Vec){0,0,-.9f},false,0) &&
           fabsf(s.az+.980665f)<.0001f;
}

static bool outage(void)
{
    if (!reset_at(up)) return false;
    for (int i=1; i<=125; ++i) {
        if (!tick(up,i%16==0,p0-500.f)) return false;
    }
    if (s.rejected!=7 || s.baro_z!=0 || s.z!=0 || tick(up,false,p0)) return false;
    if (tick(up,true,bad.f) || s.rejected!=8 || s.age<=.5f) return false;
    if (!tick(up,true,p0-12.f) || s.age!=0 || fabsf(s.baro_z-1.f)>.01f ||
        s.z<=0.f || s.vz<=0.f || s.bias>=0.f) return false;
    return true;
}

static bool reacquire(void)
{
    if (!reset_at(up)) return false;
    for (int i=1; i<=750; ++i)
        if (tick(up,false,p0) != (i<=125)) return false;
    // A single spike must not re-enable height. Consistent measurements
    // outside the stale gate must eventually restore the original datum.
    if (tick(up,true,p0+96.f)) return false;
    for (int i=1; i<=48; ++i)
        if (tick(up,i%16==0,p0-72.f) != (i==48)) return false;
    return s.age==0 && s.p0==p0 && fabsf(s.z-6.f)<.02f && s.vz==0.f &&
           tick(up,false,bad.f);
}

static bool invalid(void)
{
    vertical_reset(&s);
    attitude_reset(&att);
    if (tick(up,true,inf.f) || tick(up,true,0) || tick(up,true,120000.f) ||
        s.rejected!=3 || s.p0!=0) return false;
    if (!reference()) return false;
    if (vertical_step(&s,&att,up,0,false,0) || vertical_step(&s,&att,up,bad.f,false,0) ||
        vertical_step(&s,0,up,dt,true,p0) || tick((Vec){bad.f,0,1},true,p0)) return false;
    att.R[2][1] = inf.f;
    if (tick(up,true,p0)) return false;
    attitude_reset(&att);
    if (!tick(up,true,bad.f) || s.age<=0 || s.rejected!=4 || s.p0!=p0) return false;
    s.vz = bad.f;
    return !tick(up,true,p0) && s.vz==0 && s.p0==0 && reference();
}

static bool motion(int hz)
{
    if (!reset_at(up)) return false;
    // +2, -2, -2, +2 m/s^2 for one second each: rise 2 m then return.
    // Independent pressure reference near sea level: 12.01 Pa/m.
    for (int i=1; i<=1000; ++i) {
        int j = i<=500 ? i : 1000-i;
        float t = (j<=250 ? j : 500-j) * dt;
        float z = j<=250 ? t*t : 2.f-t*t;
        float v = (i<=500 ? 2.f : -2.f)*t;
        float a = (i<=250 || i>750) ? 2.f : -2.f;
        bool fresh = i*hz/250 != (i-1)*hz/250 && !(i>240 && i<336);
        if (!tick((Vec){0,0,1+a/9.80665f},fresh,p0-12.01f*z) ||
            fabsf(s.z-z)>.01f || fabsf(s.vz-v)>.01f) return false;
    }
    return s.rejected==0;
}

static bool pressure_pulse(int hz)
{
    if (!reset_at(up)) return false;
    // Still IMU. A brief +3 Pa disturbance must not create a large velocity.
    for (int i=1; i<=760; ++i) {
        bool fresh = i*hz/250 != (i-1)*hz/250;
        if (!tick(up,fresh,i>750 ? p0+3.f : p0)) return false;
        if (fabsf(s.z)>.105f || fabsf(s.vz)>.15f) return false;
    }
    if (s.z>=-.01f || s.vz>=0.f || s.rejected) return false;
    // A smaller gain must not open the original innovation gate.
    return tick(up,true,p0-24.f) && s.rejected==1 && s.age>0.f;
}

// The first four IMU ticks precede the next 50 Hz pressure. Pitch the
// sensor so body Z alone cannot give the correct world vertical response.
static bool inertial_lead(int sign)
{
    Vec gravity = {.6f, 0, .8f};
    if (!reset_at(gravity)) return false;
    float accel = 2.f * sign;
    float scale = 1.f + accel / 9.80665f;
    Vec a = {gravity.x * scale, 0, gravity.z * scale};
    for (int i=1; i<5; ++i) {
        float t = i * dt;
        if (!tick(a, false, p0-12.f) || fabsf(s.vz - accel*t) > 1.e-6f ||
            fabsf(s.z - .5f*accel*t*t) > 1.e-7f || s.baro_z != 0.f) return false;
    }
    return true;
}

static bool moving_spike(int sign, int hz)
{
    if (!reset_at(up)) return false;
    for (int i=1; i<=750; ++i)
        if (!tick(up,i*hz/250 != (i-1)*hz/250,p0)) return false;
    // +/-0.8 m/s with a single 8 Pa outlier below the physical rejection
    // threshold. Speed alone must not increase pressure authority.
    float speed = .8f*sign;
    s.vz = speed;
    for (int i=1; i<=250; ++i) {
        float z = speed * dt * i;
        float pa = p0 - 12.01f*z - (i==100 ? 8.f*sign : 0.f);
        if (!tick(up,i*hz/250 != (i-1)*hz/250,pa) || fabsf(s.z-z)>.01f ||
            fabsf(s.vz-speed)>.02f) return false;
        if (i==100 && (s.age!=0 || fabsf(s.baro_z-z)<.6f)) return false;
    }
    return s.rejected==0;
}

static bool height_response(int hz)
{
    if (!reset_at(up)) return false;
    // Isolate altitude correction: steady IMU and a sustained ~0.5 m step
    // in pressure altitude. Check response, velocity coupling and overshoot.
    for (int i=1; i<=1250; ++i) {
        bool fresh = i*hz/250 != (i-1)*hz/250;
        if (!tick(up,fresh,i>750 ? p0-6.f : p0)) return false;
        if (i==775 && s.z<.25f) return false;  // 50% within 100 ms
        if (i==815 && s.z<.45f) return false;  // 90% within 260 ms
        if (s.z>.59f || fabsf(s.vz)>.65f) return false;
    }
    return !s.rejected && fabsf(s.z-.5f)<.05f;
}

static uint32_t seed = 42;
static float noise(void)
{
    seed = seed*1664525u+1013904223u;
    return (int)(seed>>16)*(1.f/32768.f)-1.f;
}

static bool drift(void)
{
    if (!reset_at(up)) return false;
    // 250 Hz accelerometer with constant +0.24 m/s^2 offset, ~16 Hz
    // pressure with bounded 0.25 m noise and periodic packet loss.
    for (int i=1; i<=3000; ++i) {
        Vec a = {0,0,1.f+(.24f+.08f*noise())/9.80665f};
        bool fresh = i%16==0 && i%80!=0;
        if (!tick(a,fresh,p0+3.f*noise())) return false;
        if (i>2000 && (fabsf(s.z)>.18f || fabsf(s.vz)>.22f ||
                       fabsf(s.bias-.24f)>.06f)) return false;
    }
    return s.rejected==0 && fabsf(s.az)<.14f;
}

int main(void)
{
    check(reference(), "16 fresh samples only, mean pressure at zero height");
    check(tilt(), "tilt, horizontal force, side and inverted projection");
    check(outage(), "innovation gate, 0.5 s expiry, recovery and gain signs");
    check(reacquire(), "long outage, reject spike and reacquire after displacement");
    check(invalid(), "invalid pressure, time, IMU, attitude and state");
    check(motion(16) && motion(50) && motion(100) && motion(200), "rise, brake, descend and coast through lost packets");
    check(pressure_pulse(50), "50 Hz pressure transient and spike gate");
    check(pressure_pulse(100), "100 Hz pressure transient and spike gate");
    check(pressure_pulse(200), "200 Hz pressure transient and spike gate");
    check(pressure_pulse(128), "128 Hz pressure transient and spike gate");
    check(inertial_lead(1) && inertial_lead(-1), "tilted IMU: z and vz respond in 4 ms before new pressure");
    check(moving_spike(1,50) && moving_spike(-1,50), "50 Hz: 8 Pa spike at +/-0.8 m/s, <1 cm error");
    check(moving_spike(1,100) && moving_spike(-1,100), "100 Hz: 8 Pa spike at +/-0.8 m/s, <1 cm error");
    check(moving_spike(1,200) && moving_spike(-1,200), "200 Hz: 8 Pa spike at +/-0.8 m/s, <1 cm error");
    check(height_response(SPA_PRESSURE_HZ), "configured SPA06 pressure rate: response, overshoot, velocity");
    check(height_response(100), "100 Hz sustained pressure correction: response, overshoot, velocity");
    check(height_response(200), "200 Hz sustained pressure correction: response, overshoot, velocity");
    check(drift(), "stationary bias convergence under noise and packet loss");
    *(volatile uint32_t *)0x50000004 = failures;
    for (;;) {}
}
"""


if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "attitude", "vertical"))
