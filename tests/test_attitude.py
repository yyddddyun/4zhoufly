from arm_test import run_test

HARNESS = r"""
#include "attitude.h"
#include <math.h>

static Attitude s;
static int failures;
static const Vec up = {0,0,1}, zero = {0,0,0};
static const float dt = .004f;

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
    return fabsf(a-b) < .0002f;
}

static bool step(Vec a, Vec g)
{
    if (!attitude_step(&s, (Sample){a,g}, dt)) return false;
    Quat q = s.q;
    if (!near(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z, 1.f)) return false;
    // Proper orthonormal basis on every step, not just at the endpoints.
    for (int i=0; i<3; ++i) {
        float *u = s.R[i], *v = s.R[(i+1)%3], *w = s.R[(i+2)%3];
        if (!near(u[0]*u[0]+u[1]*u[1]+u[2]*u[2], 1.f) ||
            !near(u[1]*v[2]-u[2]*v[1], w[0]) ||
            !near(u[2]*v[0]-u[0]*v[2], w[1]) ||
            !near(u[0]*v[1]-u[1]*v[0], w[2])) return false;
    }
    return true;
}

static bool aligned(Vec a)
{
    return near(s.R[2][0], a.x) && near(s.R[2][1], a.y) && near(s.R[2][2], a.z);
}

static bool start(Vec a)
{
    attitude_reset(&s);
    return step(a, zero) && aligned(a);
}

static bool repeat(Vec a, Vec g, int n)
{
    for (int i=0; i<n; ++i) if (!step(a,g)) return false;
    return true;
}

static bool compound(void)
{
    if (!start(up)) return false;
    // Body X +90, then body Z +180. Right multiplication is essential.
    for (int i=1; i<=250; ++i) {
        float t = i * (1.570796327f/250.f);
        if (!step((Vec){0,sinf(t),cosf(t)}, (Vec){90,0,0})) return false;
    }
    if (!aligned((Vec){0,1,0}) || !near(s.R[1][2], -1.f)) return false;
    for (int i=1; i<=250; ++i) {
        float t = i * (3.141592654f/250.f);
        if (!step((Vec){sinf(t),cosf(t),0}, (Vec){0,0,180})) return false;
    }
    return aligned((Vec){0,-1,0}) && near(s.R[0][0], -1.f) && near(s.R[1][2], -1.f);
}

static bool oblique(void)
{
    if (!start(up)) return false;
    // Rodrigues reference: one turn around (1,2,-2)/3 in one second.
    for (int i=1; i<=250; ++i) {
        float t = i * (6.283185307f/250.f);
        float d = (1.f-cosf(t))/9.f, u = sinf(t)/3.f;
        Vec a = {-2*d-2*u, -4*d+u, 1.f-5*d};
        Vec sample = (i>70 && i<150) ? (Vec){a.x+2.f,a.y,a.z} : a;
        if (!step(sample, (Vec){120,240,-240}) || !aligned(a) ||
            !near(s.R[0][1], 2*d+2*u) || !near(s.R[1][2], -4*d-u) ||
            !near(s.q.w, cosf(.5f*t)) || !near(s.q.z, -2.f*sinf(.5f*t)/3.f)) return false;
    }
    return true;
}

int main(void)
{
    check(!attitude_step(&s,(Sample){zero,zero},dt) &&
          !attitude_step(&s,(Sample){{0,0,2},zero},dt), "no gravity at startup");
    check(step(up,zero) && aligned(up) && near(s.q.w,1), "zero-initialized level");
    check(start((Vec){1,0,0}) && start((Vec){0,-1,0}), "90 deg startup");
    check(start((Vec){0,0,-1}) && start((Vec){.001f,-.002f,-.9999975f}),
          "180 deg and near antipode");
    check(compound(), "dynamic 90 then 180 around body axes");
    check(oblique(), "oblique 360 with acceleration burst");
    check(start(up) && repeat(up,(Vec){0,0,90},250) && near(s.R[1][0],1.f) &&
          near(s.R[0][1],-1.f) && repeat(up,zero,250) && near(s.R[1][0],1.f),
          "gravity cannot observe heading");
    check(start(up) && repeat((Vec){.6f,0,.8f},zero,100) &&
          repeat((Vec){0,1,1},zero,100) && aligned(up) &&
          repeat(zero,(Vec){0,180,0},125) && aligned((Vec){-1,0,0}),
          "direction and magnitude gates; gyro-only in free fall");
    check(start(up) && repeat(zero,(Vec){50,0,0},25) && s.R[2][1] > .08f &&
          repeat(up,zero,500) && fabsf(s.R[2][1]) < .001f,
          "gravity corrects accumulated tilt error");
    check(start(up) && repeat(up,(Vec){0,0,90},250) &&
          repeat(zero,(Vec){0,-50,0},25) && s.R[2][0] > .08f &&
          repeat((Vec){0,0,1.01f},zero,500) && fabsf(s.R[2][0]) < .001f &&
          near(s.R[1][0],1.f), "world tilt correction preserves rotated heading");
    check(start(up) && repeat(up,(Vec){1,-1,0},750) &&
          fabsf(s.R[2][0]) < .006f && fabsf(s.R[2][1]) < .006f,
          "bounded tilt with residual gyro bias");
    Sample good = {up,zero};
    // Inject raw IEEE-754 faults, even with ARMClang's finite-only FP mode.
    volatile union { uint32_t bits; float f; } bad = {0x7fc00000u}, inf = {0x7f800000u};
    check(start(up) && !attitude_step(&s,good,0.f) && !attitude_step(&s,good,.2f) &&
          !attitude_step(&s,good,bad.f) &&
          !attitude_step(&s,(Sample){{0,bad.f,1},zero},dt) &&
          !attitude_step(&s,(Sample){up,{inf.f,0,0}},dt) &&
          step(up,zero) && aligned(up), "invalid samples and dt do not poison state");
    s.q.x = bad.f;
    check(!attitude_step(&s,good,dt) && start(up), "nonfinite quaternion and reset");
    s.q.w = .5f;
    check(!attitude_step(&s,good,dt) && start(up), "invalid quaternion norm and reset");
    *(volatile uint32_t *)0x50000004 = failures;
    for (;;) {}
}
"""


if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "attitude"))
