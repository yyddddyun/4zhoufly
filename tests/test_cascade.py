from arm_test import run_test

HARNESS = r"""
#include "cascade.h"
#include "pid_tuning.h"
#include <math.h>
#include <stddef.h>

static const Quat id = {1, 0, 0, 0};
static const Vec rest = {0, 0, 0};
static const float dt = .01f;
static int failures;

static void check(bool ok, const char *name)
{
    if (!ok) ++failures;
    const char *prefix = ok ? "PASS " : "FAIL ";
    volatile uint32_t *log = (volatile uint32_t *)0x50000000;
    while (*prefix) *log = *prefix++;
    while (*name) *log = *name++;
    *log = '\n';
}

static bool near(float a, float b)
{
    return fabsf(a - b) < .0002f;
}

static bool same(Vec a, Vec b)
{
    return near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z);
}

static bool zero(ControlOut o)
{
    return same(o.rate_sp_dps, rest) && same(o.torque, rest)
        && o.vz_sp == 0 && o.thrust_delta == 0;
}

static ControlOut initial(Quat q, Quat target)
{
    Cascade s = {0};
    ControlOut o;
    if (!cascade_step(&s, q, rest, 0, 0, target, 0, true, dt, &o)) ++failures;
    return o;
}

static void rotations(void)
{
    // A quarter-turn around world Z followed by a small body X rotation.
    Quat q = {.70710678f, 0, 0, .70710678f};
    Quat t = {.70441603f, .06162842f, .06162842f, .70441603f};
    ControlOut a = initial(q, t);
    check(near(a.rate_sp_dps.x, 39.94925f) && a.torque.x > 0 &&
          near(a.rate_sp_dps.y, 0) && near(a.rate_sp_dps.z, 0),
          "body X, not world X; deg/s");
    ControlOut b = initial((Quat){-2*q.w, 0, 0, -2*q.z}, t);
    ControlOut c = initial(q, (Quat){-t.w, -t.x, -t.y, -t.z});
    check(same(a.rate_sp_dps, b.rate_sp_dps) && same(a.torque, b.torque) &&
          same(a.rate_sp_dps, c.rate_sp_dps) && same(a.torque, c.torque),
          "independent q and target sign, normalization");

    a = initial(id, (Quat){.98f, -.1f, .1f, -.1f});
    check(a.rate_sp_dps.x < 0 && a.rate_sp_dps.y > 0 && a.rate_sp_dps.z < 0 &&
          a.torque.x < 0 && a.torque.y > 0 && a.torque.z < 0, "three body signs");
    a = initial(id, (Quat){-.9961947f, 0, 0, .08715574f});
    check(near(a.rate_sp_dps.z, -39.94925f), "350 degrees uses short arc");
    a = initial(id, (Quat){0, 0, -1, 0});
    b = initial(id, (Quat){0, 0, 1, 0});
    check(near(a.rate_sp_dps.y, 240) && same(a.rate_sp_dps, b.rate_sp_dps) &&
          same(a.torque, b.torque), "half-turn tie");

    // Axis-angle samples either side of 90 degrees about +Y.
    Quat lo = {.71325045f, 0, .70090926f, 0};
    Quat mid = {.70710678f, 0, .70710678f, 0};
    Quat hi = {.70090926f, 0, .71325045f, 0};
    a = initial(lo, hi);
    b = initial(mid, hi);
    c = initial(hi, lo);
    check(same(a.rate_sp_dps, (Vec){0, 7.99959f, 0}) &&
          near(b.rate_sp_dps.y, 3.99995f) && near(c.rate_sp_dps.y, -7.99959f),
          "89 -> 90 -> 91 degrees and back");
}

static void saturation(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        Cascade s = {0};
        ControlOut o;
        bool ok = true;
        for (int i = 0; i < 100; ++i) {
            ok &= cascade_step(&s, id, rest, 0, 0, (Quat){.1f, sign, 0, 0},
                               sign*100, true, dt, &o);
            ok &= near(o.rate_sp_dps.x, sign*240) && o.torque.x == sign &&
                  o.vz_sp == sign*2 && o.thrust_delta == sign;
        }
        ok &= cascade_step(&s, id, rest, 0, 0, id, 0, true, dt, &o);
        check(ok && zero(o), sign > 0 ? "positive limits, no windup"
                                       : "negative limits, no windup");
    }
    Vec v = initial(id, (Quat){.1f, 1, -2, 3}).rate_sp_dps;
    check(near(sqrtf(v.x*v.x + v.y*v.y + v.z*v.z), 240) &&
          near(v.y, -2*v.x) && near(v.z, 3*v.x), "bounded rate preserves axis");
}

static void feedback(void)
{
    Cascade s = {0};
    ControlOut a, b, c;
    Vec rate = {10, -10, 10};
    bool ok = cascade_step(&s, id, rate, 0, .2f, id, 0, true, dt, &a);
    ok &= cascade_step(&s, id, rate, 0, .2f, id, 0, true, dt, &b);
    const float first_vz = -.2f*(vz_pid.kp + vz_pid.ki*dt);
    const float step_vz = first_vz - .2f*vz_pid.kd/(vz_pid.tau_s+dt);
    check(ok && near(a.torque.x, -.0603f) && a.torque.y > 0 && a.torque.z < 0 &&
          near(a.thrust_delta, first_vz) && b.torque.x < a.torque.x &&
          b.thrust_delta < a.thrust_delta, "measurement signs, first sample, I growth");

    cascade_reset(&s);
    ok = cascade_step(&s, id, rest, 0, 0, id, 0, true, dt, &a);
    ok &= cascade_step(&s, id, rate, 0, .2f, id, 0, true, dt, &b);
    ok &= cascade_step(&s, id, rate, 0, .2f, id, 0, true, dt, &c);
    check(ok && zero(a) && near(b.torque.x, -.1003f) && near(b.thrust_delta, step_vz)
          && b.torque.x < c.torque.x && c.torque.x < -.07f &&
          b.thrust_delta < c.thrust_delta && c.thrust_delta < -.15f,
          "D on measurement, filtered decay");

    ok = cascade_step(&s, id, rate, NAN, NAN, id, NAN, false, dt, &a);
    ok &= cascade_step(&s, id, rate, 1, 0, id, 1, true, dt, &b);
    check(ok && a.vz_sp == 0 && a.thrust_delta == 0 && a.torque.x < -.07f &&
          b.thrust_delta == 0, "height loss resets only vertical history");
}

static bool rejects(Quat q, Vec gyro, Quat target, float z, float vz, float zt, float step)
{
    Cascade s = {0};
    ControlOut o;
    return cascade_step(&s, id, (Vec){5, 6, 7}, 0, .5f, id, 1, true, dt, &o)
        && !cascade_step(&s, q, gyro, z, vz, target, zt, true, step, &o) && zero(o)
        && cascade_step(&s, id, rest, 0, 0, id, 0, true, dt, &o) && zero(o);
}

static void invalid(void)
{
    check(rejects((Quat){0}, rest, id, 0, 0, 0, dt), "zero quaternion reset");
    check(rejects(id, rest, (Quat){1, NAN, 0, 0}, 0, 0, 0, dt), "NaN target reset");
    check(rejects(id, (Vec){0, INFINITY, 0}, id, 0, 0, 0, dt), "invalid gyro reset");
    check(rejects(id, rest, id, NAN, 0, 0, dt) &&
          rejects(id, rest, id, 0, NAN, 0, dt) &&
          rejects(id, rest, id, 0, 0, NAN, dt), "invalid height data reset");
    check(rejects(id, rest, id, 0, 0, 0, 0) &&
          rejects(id, rest, id, 0, 0, 0, -.01f) &&
          rejects(id, rest, id, 0, 0, 0, .1f) &&
          rejects(id, rest, id, 0, 0, 0, NAN), "invalid timestep reset");
    Cascade s = {0};
    ControlOut o;
    check(!cascade_step(NULL, id, rest, 0, 0, id, 0, true, dt, &o) && zero(o) &&
          !cascade_step(&s, id, rest, 0, 0, id, 0, true, dt, NULL), "null pointers");
}

// Quaternion kinematics q_dot = q * [0, omega_body]/2, then renormalize.
static Quat advance(Quat q, Vec rate)
{
    float k = .00872664626f * dt;
    float x = k*rate.x, y = k*rate.y, z = k*rate.z;
    Quat p = {q.w - q.x*x - q.y*y - q.z*z,
              q.x + q.w*x + q.y*z - q.z*y,
              q.y + q.w*y + q.z*x - q.x*z,
              q.z + q.w*z + q.x*y - q.y*x};
    float n = sqrtf(p.w*p.w + p.x*p.x + p.y*p.y + p.z*p.z);
    return (Quat){p.w/n, p.x/n, p.y/n, p.z/n};
}

static bool closed_loop(void)
{
    Cascade s = {0};
    Quat q = id, t = {.5f, .28867513f, .57735027f, -.57735027f}; // 120 degrees
    Vec w = rest;
    float z = 0, vz = 0;
    for (int i = 0; i < 1400; ++i) {
        ControlOut o;
        if (!cascade_step(&s, q, w, z, vz, t, 3, true, dt, &o)) return false;
        Vec u = o.torque;
        if (fabsf(u.x) > 1 || fabsf(u.y) > 1 || fabsf(u.z) > 1 ||
            fabsf(o.thrust_delta) > 1) return false;
        // Independent damped axes with constant disturbances, no mixer.
        w.x += dt * (3400*u.x - 1.5f*w.x + 20);
        w.y += dt * (3400*u.y - 1.5f*w.y - 12);
        w.z += dt * (3400*u.z - 1.5f*w.z + 30);
        q = advance(q, w);
        vz += dt * (9*o.thrust_delta - .45f*vz - .45f);
        z += dt * vz;
        if (i >= 1300) {
            float dot = q.w*t.w + q.x*t.x + q.y*t.y + q.z*t.z;
            if (!(fabsf(dot) > .99999f && w.x*w.x + w.y*w.y + w.z*w.z < .01f &&
                  fabsf(z - 3) < .02f && fabsf(vz) < .02f)) return false;
        }
    }
    return true;
}

// 65 g total incl. battery. Thrust gain N/unit and motor lag below are
// hypothetical perturbations around hover, NOT a measured PWM mapping.
static bool vertical_65g(float gain, float lag)
{
    Cascade pid={0};
    const float m=.065f, gravity=9.80665f, h=.004f;
    float z=0, vz=0, thrust=m*gravity;
    unsigned clipped=0;
    for (unsigned i=0;i<3500;++i) {
        float goal=i<1750 ? .5f : 0.f;
        ControlOut o;
        if (!cascade_step(&pid,id,rest,z,vz,id,goal,true,h,&o)) return false;
        if (fabsf(o.thrust_delta)>=.999f) ++clipped;
        float request=m*gravity + gain*o.thrust_delta;
        if (request<0) request=0;
        thrust += h/(lag+h)*(request-thrust);
        vz += h*(thrust/m-gravity-.45f*vz);
        z += h*vz;
        if (!(z>-.10f && z<.60f && fabsf(vz)<1.5f)) return false;
        if (i%1750>=1500 && (fabsf(z-goal)>.025f || fabsf(vz)>.025f)) return false;
    }
    return clipped==0;
}

int main(void)
{
    rotations();
    saturation();
    feedback();
    invalid();
    check(closed_loop(), "3-axis and altitude closed loop with disturbances");
    check(vertical_65g(.30f,.080f), "65g height step: 0.30 N/unit, 80 ms lag");
    check(vertical_65g(.60f,.045f), "65g height step: 0.60 N/unit, 45 ms lag");
    check(vertical_65g(.90f,.020f), "65g height step: 0.90 N/unit, 20 ms lag");
    *(volatile uint32_t *)0x50000004 = failures;
    for (;;) {}
}
"""


if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "cascade"))
