from arm_test import run_test

HARNESS = r"""
#include "pipeline.h"
#include <math.h>
#include <stddef.h>

static int failures;
static Pipeline p;
static const Sample still = {.a.z=1.f};
static const float dt=.004f, p0=101325.f;
static const Setpoint level = {.q.w=1.f};

static void check(bool ok, const char *name)
{
    if (!ok) ++failures;
    volatile uint32_t *log = (volatile uint32_t *)0x50000000;
    const char *prefix = ok ? "PASS " : "FAIL ";
    while (*prefix) *log = *prefix++;
    while (*name) *log = *name++;
    *log = '\n';
}

static bool startup(Setpoint sp)
{
    pipeline_reset(&p);
    for (int i=1; i<=256; ++i) {
        pipeline_step(&p,&still,dt,i%16==0,p0,sp);
        if (!p.attitude_valid || !p.control_valid || p.height_valid!=(i==256))
            return false;
        if (i<256 && (p.output.thrust_delta || p.output.vz_sp)) return false;
    }
    return true;
}

static bool stale(void)
{
    Setpoint sp = {.q={.99f, .1f, 0, 0}, .height_m=1};
    if (!startup(sp)) return false;
    if (!(p.output.torque.x>0 && p.output.thrust_delta>0)) return false;
    for (int i=0; i<130; ++i) pipeline_step(&p,&still,dt,false,p0,sp);
    if (p.height_valid || p.output.thrust_delta || p.pid.vertical.integral ||
        !p.control_valid || !(p.output.torque.x>0)) return false;
    pipeline_step(&p,&still,dt,true,p0,sp);
    return p.height_valid && p.output.thrust_delta>0;
}

static bool invalid(void)
{
    pipeline_step(&p,NULL,dt,false,0,level);
    if (p.attitude_valid || p.height_valid || p.control_valid ||
        p.output.torque.x || p.output.thrust_delta) return false;
    if (!startup(level)) return false;
    pipeline_step(&p,&still,.04f,false,0,level);
    return !p.control_valid && !p.height_valid && !p.attitude_valid;
}

static bool desk(void)
{
    Setpoint sp = level;
    sp.stationary_bench=true;
    if (!startup(sp)) return false;
    // Emulate a static desk and a 0.2 Pa/s decrease in pressure.
    for (int i=1; i<=2000; ++i) {
        pipeline_step(&p,&still,dt,i%16==0,p0-.2f*dt*i,sp);
        if (p.datum_frozen || !p.height_valid || fabsf(p.vertical.z)>.04f ||
            fabsf(p.output.thrust_delta)>.08f) return false;
    }
    float base=p.vertical.p0;
    if (!(base<p0-1.f)) return false;
    // Lift 1 m, then hold still. Pressure datum must not chase the lift.
    for (int i=1; i<=1500; ++i) {
        float az = i<=250 ? 1.f : (i<=500 ? -1.f : 0.f);
        float t = i<=250 ? i*dt : (i<=500 ? (500-i)*dt : 0.f);
        float h = i<=250 ? .5f*t*t : 1.f-.5f*t*t;
        Sample imu = {.a.z=1.f+az/9.80665f};
        pipeline_step(&p,&imu,dt,i%16==0,base-12.f*h,sp);
        if (!p.datum_frozen || p.vertical.p0!=base || !p.height_valid) return false;
    }
    return fabsf(p.vertical.z-1.f)<.02f && fabsf(p.vertical.vz)<.02f &&
           p.output.thrust_delta<0;
}

static bool fast_baro(unsigned hz)
{
    pipeline_reset(&p);
    unsigned samples=0;
    for (unsigned i=1; i<=250; ++i) {
        bool fresh = i*hz/250 != (i-1)*hz/250;
        if (fresh) ++samples;
        pipeline_estimate(&p,&still,dt,fresh,p0,true);
        if (p.height_valid != (samples>=16)) return false;
    }
    // A small shift should move the desk reference by ~63% in one second,
    // even when each individual correction is smaller than one float ULP.
    for (unsigned i=1; i<=250; ++i)
        pipeline_estimate(&p,&still,dt,i*hz/250 != (i-1)*hz/250,p0-.5f,true);
    float datum=p.vertical.p0;
    if (!p.height_valid || p.datum_frozen || fabsf(p0-datum-.316f)>.015f) return false;
    for (unsigned i=1; i<=250; ++i)
        pipeline_estimate(&p,&still,dt,i*hz/250 != (i-1)*hz/250,datum-1.f,false);
    return p.datum_frozen && p.vertical.p0==datum && p.height_valid &&
           p.vertical.z>.04f && !p.vertical.rejected;
}

static bool lateral_pressure(float dp, Quat q)
{
    if (!startup(level)) return false;
    for (int i=1; i<=750; ++i) pipeline_step(&p,&still,dt,i%5==0,p0,level);
    Pipeline flat = p;
    Setpoint sp = level;
    sp.q = p.attitude.q = q;
    // 20 deg tilt, body thrust giving exactly 1 g world-up. Same 200 ms
    // pressure pulse in both runs; only one has horizontal acceleration.
    Sample push = {.a.z=1.f/.93969262f};
    for (int i=1; i<=50; ++i) {
        pipeline_step(&flat,&still,dt,i%5==0,p0+dp,level);
        pipeline_step(&p,&push,dt,i%5==0,p0+dp,sp);
        if (!p.height_valid || !p.control_valid || p.vertical.rejected) return false;
    }
    if (flat.vertical.lateral || p.vertical.lateral < .99f ||
        fabsf(p.vertical.z)>.045f || fabsf(p.vertical.vz)>.065f) return false;
    if (dp==0.f) {
        if (fabsf(p.output.thrust_delta)>.001f) return false;
    } else if (fabsf(flat.vertical.z)<.13f || p.vertical.z*dp>=0.f ||
               fabsf(p.output.thrust_delta)>.35f*fabsf(flat.output.thrust_delta)) return false;

    p.attitude.q = level.q;
    for (int i=1; i<=250; ++i) {
        pipeline_step(&p,&still,dt,i%5==0,p0,level);
        if (!p.height_valid || (i==5 && p.vertical.lateral<=0.f) ||
            (i>=41 && p.vertical.lateral!=0.f)) return false;
    }
    return fabsf(p.vertical.z)<.01f && fabsf(p.vertical.vz)<.02f;
}

static bool lateral_climb(int sign)
{
    if (!startup(level)) return false;
    Setpoint sp = level;
    sp.q = p.attitude.q = (Quat){.w=.98480775f,.y=.17364818f};
    // A tilted but stationary board must not be mistaken for translation.
    Sample rest = {.a={-.34202014f,0,.93969262f}};
    for (int i=1; i<=50; ++i) pipeline_step(&p,&rest,dt,i%5==0,p0,sp);
    if (p.vertical.lateral!=0.f) return false;
    float az = sign*2.f;
    Sample push = {.a.z=(1.f+az/9.80665f)/.93969262f};
    for (int i=1; i<=100; ++i) {
        float t=i*dt, z=.5f*az*t*t;
        pipeline_step(&p,&push,dt,i%5==0,p0-12.01f*z,sp);
        if (!p.height_valid || fabsf(p.vertical.z-z)>.005f ||
            fabsf(p.vertical.vz-az*t)>.01f) return false;
    }
    return p.vertical.lateral>.99f && sign*p.output.thrust_delta<0.f;
}

static bool feedback(void)
{
    if (!startup(level)) return false;
    // Plant: one body axis and vertical translation, with constant
    // disturbances. The pipeline sees only body IMU and sparse pressure,
    // never the true quaternion, height or speed.
    float w=0, qw=1, qx=0, z=0, vz=0, az=0;
    Setpoint sp = {.q={.98480775f,.17364818f,0,0}, .height_m=1.5f};
    for (int i=1; i<=3000; ++i) {
        float f=1.f+az/9.80665f;
        Sample imu = {.a={0,2*qw*qx*f,(1-2*qx*qx)*f}, .g.x=w};
        pipeline_step(&p,&imu,dt,i%16==0,p0-12.01f*z,sp);
        if (!p.control_valid || !p.height_valid || !p.datum_frozen) return false;
        w+=dt*(3400*p.output.torque.x-1.5f*w+14.f);
        float k=w*dt*.00872664626f;
        float u=qw-qx*k, v=qx+qw*k;
        float norm=sqrtf(u*u+v*v);
        qw=u/norm; qx=v/norm;
        az=9*p.output.thrust_delta-.45f*vz-.25f;
        z+=dt*(vz+.5f*dt*az);
        vz+=dt*az;
        if (i>2750 && !(fabsf(qx-sp.q.x)<.002f && fabsf(w)<.1f &&
            fabsf(z-sp.height_m)<.03f && fabsf(vz)<.025f &&
            fabsf(z-p.vertical.z)<.01f)) return false;
    }
    return true;
}

int main(void)
{
    check(stale(),"pressure timeout stops only vertical control, then resumes");
    check(invalid(),"IMU failure and late sample clear both outputs");
    check(desk(),"slow desk drift vs actual lift and stationary hold");
    check(fast_baro(50),"50 Hz pressure: fresh samples, desk time constant and frozen flight datum");
    check(fast_baro(100),"100 Hz pressure: fresh samples, desk time constant and frozen flight datum");
    check(fast_baro(200),"200 Hz pressure: fresh samples, desk time constant and frozen flight datum");
    check(fast_baro(128),"128 Hz pressure: fresh samples, desk time constant and frozen flight datum");
    check(lateral_pressure(3.f,(Quat){.w=.98480775f,.y=.17364818f}) &&
          lateral_pressure(-3.f,(Quat){.w=.98480775f,.x=-.17364818f}),
          "pitch/roll: reduce both pressure pulse signs, restore level weighting");
    check(lateral_pressure(0.f,(Quat){.w=.98480775f,.y=-.17364818f}),
          "lateral thrust alone creates no height correction");
    check(lateral_climb(1) && lateral_climb(-1),
          "static tilt retains baro; real ascent/descent during lateral motion tracks IMU");
    check(feedback(),"IMU + sparse baro -> estimators -> PID -> simulated feedback");
    *(volatile uint32_t *)0x50000004 = failures;
    for (;;) {}
}
"""

if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "attitude", "vertical", "cascade", "pipeline"))
