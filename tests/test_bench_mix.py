"""Offline FLU direction checks. No PWM, throttle baseline or board functions."""
from arm_test import run_test

HARNESS = r"""
#include "control_tick.h"
#include "config.h"
#include <math.h>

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

static void project(ControlOut o, float d[4])
{
    Allocation a;
    if (!allocate_corrections(o, &a)) ++failures;
    for (int i=0; i<4; i++) d[i] = a.delta[i];
}

// Expected results in physical PCB order M1, M2, M3, M4, independent
// of the logical indexing in config.h. Test both signs of every axis.
static bool direction(int axis, int sign, int m1, int m2, int m3, int m4)
{
    Sample sample = {.a.z=1.f};
    if (axis == 0) { sample.a.y = sign*.17364818f; sample.a.z=.98480775f; }
    if (axis == 1) { sample.a.x = -sign*.17364818f; sample.a.z=.98480775f; }
    Attitude a;
    attitude_reset(&a);
    if (!attitude_step(&a,sample,.004f)) return false;
    // Gravity cannot observe heading. Inject a known relative yaw.
    if (axis == 2) a.q=(Quat){.9961947f,0,0,sign*.08715574f};
    Cascade pid={0};
    ControlOut o;
    float z = axis==3 ? .2f*sign : 0.f;
    if (!cascade_step(&pid,a.q,sample.g,z,0,(Quat){.w=1},0,true,.004f,&o))
        return false;
    float d[4];
    project(o,d);
    int expected[4]={m1,m2,m3,m4};
    for (int i=0; i<4; i++)
        if (!(d[i]*expected[i] > .01f && fabsf(d[i]) <= 1.f &&
              fabsf(fabsf(d[i])-fabsf(d[0])) < .0001f)) return false;
    return true;
}

static bool limits(void)
{
    // Verify common scaling by reconstructing the four components.
    for (int i=0; i<81; ++i) {
        float x=i%3-1, y=i/3%3-1, z=i/9%3-1, h=i/27-1;
        float d[4];
        project((ControlOut){.torque={x,y,z},.thrust_delta=h},d);
        float peak=0;
        for (int k=0; k<4; k++) {
            if (!(fabsf(d[k])<=1.f)) return false;
            if (fabsf(d[k])>peak) peak=fabsf(d[k]);
        }
        if (i==40) { if (peak!=0) return false; continue; }
        float b[4]={-d[0]+d[1]+d[2]-d[3], -d[0]-d[1]+d[2]+d[3],
                    -d[0]+d[1]-d[2]+d[3], d[0]+d[1]+d[2]+d[3]};
        float w[4]={x,y,z,h};
        float scale=0;
        for (int k=0;k<4;k++) if (w[k]) scale=b[k]*w[k];
        if (!(scale>0 && peak==1.f)) return false;
        for (int k=0;k<4;k++) if (fabsf(b[k]-scale*w[k])>.0001f) return false;
    }
    return true;
}

static bool blocked(void)
{
    SafetyState states[]={RC_LOCKED,RC_LOCKED,RC_ESTOP,RC_ARMED};
    for (int i=0; i<4; i++) {
        Remote r={.state=RC_ACTIVE,.safety=states[i],.pressing=i==1};
        Pipeline p={.attitude_valid=true,.height_valid=i!=3,.control_valid=true,
                    .output={.torque={.1f,-.2f,.3f},.thrust_delta=.4f}};
        remote_guard(&r,&p);
        float d[4];
        project(p.output,d);
        for (int k=0;k<4;k++) if (d[k]!=0.f) return false;
        if (r.safety==RC_ARMED || (i==2 && r.safety!=RC_ESTOP)) return false;
    }
    return true;
}

static bool invalid(void)
{
    float bad[]={NAN,INFINITY,-INFINITY,1.001f,-1.001f};
    for (int i=0;i<5;++i) {
        Allocation a={.delta={1,1,1,1},.scale=1};
        if (allocate_corrections((ControlOut){.torque.y=bad[i]},&a) ||
            a.scale || a.delta[0] || a.delta[1] || a.delta[2] || a.delta[3]) return false;
    }
    return true;
}

static bool antiwindup(void)
{
    Remote rc;
    Pipeline p;
    Sample imu={.a.z=1};
    remote_init(&rc);
    pipeline_reset(&p);
    for (int i=0;i<256;++i)
        control_tick(&rc,&p,4*i,.004f,&imu,i%16==0,101325.f);
    rc.state=RC_ACTIVE;
    rc.safety=RC_ARMED;
    rc.last_ms=1024;
    rc.target.stationary_bench=false;
    rc.tracking_height=true;
    rc.target.height_m=.8f;
    rc.sticks.roll=100;
    Allocation a=control_tick(&rc,&p,1024,.004f,&imu,false,0);
    if (!(a.scale>0 && a.scale<1 && p.output.torque.x>0 && p.output.thrust_delta>0 &&
          p.output.torque.x<1 && p.output.thrust_delta<1 &&
          p.pid.x.integral==0 && p.pid.vertical.integral==0)) return false;
    rc.target.height_m=0;
    a=control_tick(&rc,&p,1028,.004f,&imu,false,0);
    return a.scale==1 && p.pid.x.integral>0;
}

int main(void)
{
    check(direction(0, 1, 1,-1,-1, 1),"right low: M1 M4 positive");
    check(direction(0,-1,-1, 1, 1,-1),"left low: M2 M3 positive");
    check(direction(1, 1, 1, 1,-1,-1),"nose low: M1 M2 positive");
    check(direction(1,-1,-1,-1, 1, 1),"tail low: M3 M4 positive");
    check(direction(2, 1, 1,-1, 1,-1),"relative nose left: negative yaw correction");
    check(direction(2,-1,-1, 1,-1, 1),"relative nose right: positive yaw correction");
    check(direction(3, 1,-1,-1,-1,-1),"above target: all negative");
    check(direction(3,-1, 1, 1, 1, 1),"below target: all positive");
    check(limits(),"81 signed combinations: bounds, zero and ratios");
    check(blocked(),"zero corrections: locked, holding, emergency and height failure");
    check(invalid(),"allocation: invalid requests clear all channels");
    check(antiwindup(),"allocation: joint saturation inhibits integrators until authority returns");
    *(volatile uint32_t *)0x50000004=failures;
    for (;;) {}
}
"""

if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "control_tick", "remote", "pipeline", "cascade", "vertical", "attitude"))
