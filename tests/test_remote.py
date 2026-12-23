from arm_test import run_test

HARNESS = r"""
#include "remote.h"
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

static Remote rc;
static Pipeline p;
static const Sticks center={50,50,50,50};
static const Sample level={.a.z=1.f};
static uint8_t packet[32];
static uint16_t seq;

static bool keys(Sticks s, uint8_t mask, uint32_t now)
{
    return rc_pack(packet,s,mask,seq++) && remote_receive(&rc,packet,32,now);
}

static bool send_frame(Sticks s, uint32_t now)
{
    return keys(s,0,now);
}

static Setpoint step(uint32_t now)
{
    return remote_step(&rc,&p,now,.004f);
}

static bool acquire(uint32_t now)
{
    remote_init(&rc);
    pipeline_reset(&p);
    for (int i=0;i<256;i++)
        pipeline_step(&p,&level,.004f,i%16==0,101325.f,rc.target);
    if (!p.height_valid) return false;
    // End at now+200 so the original integration and tick-wrap cases
    // exercise the same timestamps, but require a real hold before control.
    for (uint32_t k=0;k<=2220;k+=20) {
        uint32_t t=now-2020u+k;
        if (!keys(center,k<=200 ? 0 : KEY_ARM,t)) return false;
        step(t);
        if (k<200 && rc.state!=RC_CENTER) return false;
        if (k<2220 && rc.safety==RC_ARMED) return false;
    }
    return rc.state==RC_ACTIVE && rc.safety==RC_ARMED &&
           rc.tracking_height && !rc.target.stationary_bench;
}

static bool protocol(void)
{
    remote_init(&rc);
    const uint8_t wire[32]={9,0xaa,0,50,100,37,0,0x34,0x12,0xff};
    if (!rc_pack(packet,(Sticks){0,50,100,37},0,0x1234) || memcmp(packet,wire,32) ||
        rc_pack(packet,(Sticks){0,50,101,37},0,0)) return false;
    if (!remote_receive(&rc,wire,32,0) || rc.sticks.roll!=37 || rc.sticks.pitch!=100 ||
        rc.sticks.lift!=0 || rc.sticks.yaw!=50) return false;
    if (remote_receive(&rc,wire,31,5) || remote_receive(&rc,NULL,32,5)) return false;
    for (int i=0;i<=9;i++) {
        if (i==7 || i==8) continue;
        memcpy(packet,wire,32);
        packet[i] = i==9 ? 0 : 254;
        if (remote_receive(&rc,packet,32,100)) return false;
    }
    return rc.valid==1 && rc.rejected==10 && rc.last_ms==0;
}

static bool signs(void)
{
    if (!acquire(0)) return false;
    for (int i=0;i<2;++i) {
        uint8_t v=i?100:0;
        float sign=i?1.f:-1.f;
        send_frame((Sticks){50,50,50,v},(220+10*i));
        if (step((220+10*i)).q.x*sign < .17f) return false;
        send_frame((Sticks){50,50,v,50},(224+10*i));
        if (step((224+10*i)).q.y*sign < .17f) return false;
        send_frame((Sticks){50,50,v,v},(228+10*i));
        Quat q=step((228+10*i)).q;
        if (fabsf(q.w-.98480775f)>.00001f || fabsf(q.x-q.y)>.00001f) return false;
    }
    send_frame((Sticks){45,55,45,55},240);
    return step(240).q.w==1 && rc.target.height_m==0;
}

static bool integrate(void)
{
    if (!acquire(0)) return false;
    for (int i=1;i<=250;i++) {
        uint32_t now=200+i*4;
        if (i%5==1) send_frame((Sticks){100,100,50,50},now);
        step(now);
    }
    if (fabsf(rc.target.q.z+.5f)>.0001f || fabsf(rc.target.height_m-1.f)>.0001f) return false;
    send_frame(center,1210);
    Setpoint hold=step(1210);
    if (fabsf(hold.q.z+.5f)>.0001f || fabsf(hold.height_m-1.f)>.0001f) return false;
    send_frame((Sticks){0,0,50,50},1220);
    Setpoint down=step(1220);
    return down.height_m<hold.height_m && down.q.z>hold.q.z;
}

static bool loss(void)
{
    if (!acquire(UINT32_MAX-100u)) return false;
    Sticks deflect={100,0,100,100};
    send_frame(deflect,120);
    if (step(269).stationary_bench) return false;
    p.pid.x.integral=.2f;
    p.vertical.z=.6f;
    if (!step(270).stationary_bench || rc.state!=RC_LOST || rc.target.q.x ||
        rc.target.height_m!=.6f || rc.sticks.roll!=50 || p.pid.x.integral) return false;
    for (int i=0;i<20;i++) {
        send_frame(deflect,300+20*i);
        if (!step(300+20*i).stationary_bench) return false;
    }
    send_frame(center,710);
    send_frame(center,810);
    send_frame(center,910);
    return rc.state==RC_ACTIVE && step(910).height_m==.6f && rc.safety==RC_LOCKED;
}

static bool faults(void)
{
    if (!acquire(0)) return false;
    send_frame((Sticks){100,50,50,50},210);
    p.height_valid=false;
    step(210);
    p.height_valid=true;
    p.vertical.z=3.f;
    if (step(214).height_m!=3.f || rc.tracking_height) return false;
    send_frame(center,230);
    step(230);
    if (rc.tracking_height || rc.safety!=RC_LOCKED) return false;
    p.attitude_valid=false;
    return step(234).stationary_bench && rc.state==RC_LOST;
}

static bool control(void)
{
    if (!acquire(0)) return false;
    send_frame((Sticks){100,100,100,100},220);
    Setpoint sp=step(220);
    pipeline_step(&p,&level,.004f,false,101325.f,sp);
    return p.control_valid && p.output.torque.x>0 && p.output.torque.y>0 &&
           p.output.torque.z<0 && p.output.thrust_delta>0;
}

static bool startup_and_abort(void)
{
    if (!acquire(0)) return false;
    remote_init(&rc);
    for (unsigned t=0;t<=3000;t+=20) {
        keys(center,KEY_ARM,t);
        if (!step(t).stationary_bench || rc.safety!=RC_LOCKED) return false;
    }
    send_frame(center,3020); step(3020);
    keys(center,KEY_ARM,3040); step(3040);
    if (rc.safety!=RC_LOCKED || !rc.pressing) return false;
    keys((Sticks){70,50,50,50},KEY_ARM,3060); step(3060);
    for (unsigned t=3080;t<5600;t+=20) {
        keys(center,KEY_ARM,t); step(t);
        if (rc.safety!=RC_LOCKED) return false;
    }
    send_frame(center,5600); step(5600);
    p.attitude.R[2][2]=.8f;
    keys(center,KEY_ARM,5620); step(5620);
    return rc.safety==RC_LOCKED;
}

static bool stops(void)
{
    if (!acquire(0)) return false;
    p.pid.x.integral=.2f;
    p.output.torque.x=1;
    p.output.thrust_delta=1;
    keys(center,KEY_ARM|KEY_STOP,220); step(220);
    remote_guard(&rc,&p);
    if (rc.safety!=RC_LOCKED || p.pid.x.integral || p.output.torque.x ||
        p.output.thrust_delta) return false;
    for (unsigned t=240;t<=2440;t+=20) {
        keys(center,KEY_ARM,t); step(t);
        if (rc.safety!=RC_LOCKED) return false;
    }
    for (unsigned e=4;e<=8;e*=2) {
        if (!acquire(0)) return false;
        keys(center,e|KEY_STOP|KEY_ARM,220); step(220);
        if (rc.safety!=RC_ESTOP) return false;
        step(420);
        for (unsigned t=440;t<=3440;t+=20) {
            keys(center,t<900?0:KEY_ARM,t); step(t);
            if (rc.safety!=RC_ESTOP || !rc.target.stationary_bench) return false;
        }
    }
    return true;
}

static bool sequence(void)
{
    seq=65500;
    if (!acquire(0)) return false;
    if (remote_receive(&rc,packet,32,340) || rc.last_ms!=200) return false;
    step(350);
    if (rc.safety!=RC_LOCKED || rc.state!=RC_LOST) return false;
    if (!acquire(0)) return false;
    packet[6]=4; packet[2]=222;
    return !remote_receive(&rc,packet,32,210) && rc.safety==RC_ESTOP;
}

int main(void)
{
    check(protocol(),"remote: exact frame, invalid bounds/header/footer and no stale refresh");
    check(acquire(0),"remote: 200 ms of centered frames required");
    check(signs(),"remote: tilt signs, circular limit and deadband");
    check(integrate(),"remote: yaw and climb rates, hold and reverse");
    check(loss(),"remote: wrap, 150 ms timeout, clear PID and center before reacquiring");
    check(faults(),"remote: height loss locks through recovery, IMU loss drops link");
    check(startup_and_abort(),"safety: boot held, deflection and excessive tilt block arming");
    check(stops(),"safety: stop preempts arm, clears PID, both emergency keys latch");
    check(sequence(),"safety: sequence wrap, duplicate timeout and malformed emergency");
    check(control(),"remote: packed sticks -> quaternion + altitude -> PID signs");
    *(volatile uint32_t *)0x50000004 = failures;
    for (;;) {}
}
"""

if __name__ == "__main__":
    raise SystemExit(run_test(HARNESS, "remote", "pipeline", "cascade", "vertical", "attitude"))
