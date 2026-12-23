// Software in the loop: simulated ADC and buttons -> real wire format ->
// flight control -> signed corrections -> independent plant -> IMU/barometer.
#include "../../ToyRC/src/tx_frame.h"
#include "../../ToyRC/src/buttons.h"
#include "control_tick.h"
#include "telemetry.h"
#include "config.h"
#include "drive.h"
#include <math.h>

_Static_assert(LOOP_US == 4000, "update the simulator time base");
static const float dt = .004f;
static unsigned failures;
static void log_text(const char *s)
{
    while (*s) *(volatile uint32_t *)0x50000000 = *s++;
}
static void number(unsigned x)
{
    if (x >= 10) number(x/10);
    *(volatile uint32_t *)0x50000000 = '0' + x%10;
}
static void check(bool ok, const char *name)
{
    if (!ok) ++failures;
    log_text(ok ? "PASS system: " : "FAIL system: ");
    log_text(name);
    log_text("\n");
}

typedef struct {
    Calibration cal;
    Buttons buttons;
    Remote rc;
    Pipeline p;
    Allocation mix;
    uint16_t adc[AX_COUNT], seq;
    unsigned ticks, telemetry;
    bool corrupt;
} Rig;
static Rig r;
// Synthetic fixture, not a set of recommended hardware parameters.
static const DriveProfile fixture={100,500,900,3100,3400,3700,4300};
static Drive motor;
static DriveBattery battery;
static uint32_t published_mv;
static bool use_drive;
static const Sample level = {.a.z=1};
enum { DROP=1, ADC_FAULT=2, IMU_FAULT=4, BARO_DROP=8, STALE_VBAT=16 };

static void center(void)
{
    for (int i=0;i<AX_COUNT;++i) r.adc[i]=2048;
}
static void reset(void)
{
    r=(Rig){.seq=65500}; // cross the sequence wrap during startup
    motor=(Drive){0};
    battery=(DriveBattery){.reading={.status=VBAT_MEASURED,.mv=4000}};
    published_mv=0;
    remote_init(&r.rc);
    pipeline_reset(&r.p);
    center();
}
static bool zero(void)
{
    ControlOut o=r.p.output;
    Cascade *c=&r.p.pid;
    for (int i=0;i<4;++i) if (r.mix.delta[i]!=0) return false;
    return !r.mix.scale && !o.thrust_delta && !o.torque.x && !o.torque.y && !o.torque.z &&
           !c->x.integral && !c->y.integral && !c->z.integral && !c->vertical.integral;
}
static void tick(Sample imu, float pa, uint8_t keys, unsigned fault)
{
    unsigned t = r.ticks++;
    uint8_t filtered=0;
    for (int i=0;i<4;++i) filtered=buttons_tick(&r.buttons,keys);
    // One new pressure measurement at 16 Hz, not a cached value every tick.
    bool fresh = (t*16/250 != (t+1)*16/250) && !(fault&BARO_DROP);
    if (use_drive) {
        // A voltage injection represents a newly completed ADC window.
        // Do not backdate a new mV reading to the previous window.
        if (!(fault&STALE_VBAT) && (published_mv!=battery.reading.mv ||
                                  4*t-battery.sampled_ms>=100)) {
            published_mv=battery.reading.mv;
            battery.sampled_ms=4*t;
        }
        r.mix=drive_tick(&motor,&fixture,battery,&r.rc,&r.p,4*t,dt,
                         (fault&IMU_FAULT)?NULL:&imu,fresh,pa);
        for (unsigned i=0;i<4;++i) {
            unsigned v=motor.report.duty[i];
            if (v>fixture.ceiling || (v && (motor.report.phase<DRIVE_RAMP ||
                r.rc.safety!=RC_ARMED))) r.corrupt=true;
        }
    } else r.mix=control_tick(&r.rc,&r.p,4*t,dt,(fault&IMU_FAULT)?NULL:&imu,fresh,pa);
    if (r.rc.safety!=RC_ARMED && !zero()) r.corrupt=true;
    if (t%25==0 && r.p.attitude_valid && r.p.height_valid) {
        uint8_t line[ESTIMATE_LINE_CAPACITY];
        unsigned n=telemetry_encode(line,r.p.attitude.q,r.p.vertical.z,r.p.vertical.vz);
        if (n<2 || n>sizeof(line) || line[n-2]!='\r' || line[n-1]!='\n') r.corrupt=true;
        else ++r.telemetry;
    }
    // Match the board's ordering: receive after calculation, apply next tick.
    if (t%5==4) {
        uint8_t packet[RC_PACKET_BYTES];
        if (!tx_frame(&r.cal,(fault&ADC_FAULT)?NULL:r.adc,filtered,r.seq++,packet))
            r.corrupt=true;
        else if (!(fault&DROP) && !remote_receive(&r.rc,packet,sizeof(packet),4*t))
            r.corrupt=true;
    }
}
static void idle(unsigned n, uint8_t keys, unsigned fault)
{
    for (unsigned i=0;i<n;++i) tick(level,101325.f,keys,fault);
}
static bool start(void)
{
    reset();
    idle(300,0,0);
    if (r.rc.state!=RC_ACTIVE || !r.p.height_valid || !zero()) return false;
    idle(505,KEY_ARM,0);
    if (r.rc.safety!=RC_LOCKED || !r.rc.pressing || !zero()) return false;
    idle(20,KEY_ARM,0);
    idle(10,0,0);
    return !r.corrupt && r.rc.safety==RC_ARMED && r.mix.scale==1;
}
static bool demand(void)
{
    if (!start()) return false;
    r.adc[AX_ROLL]=3550;
    r.adc[AX_LIFT]=3300;
    idle(20,0,0);
    return r.p.output.torque.x>0 && r.p.output.thrust_delta>0 && r.mix.scale>0;
}
static void safety(void)
{
    bool ok=demand();
    idle(37,0,DROP); // 148 ms
    ok &= r.rc.safety==RC_ARMED;
    idle(1,0,DROP);  // 152 ms
    ok &= r.rc.state==RC_LOST && zero();
    center();
    idle(120,0,0);
    check(ok && r.rc.state==RC_ACTIVE && r.rc.safety==RC_LOCKED && zero() && !r.corrupt,
          "loss at 150 ms, reconnect never resumes corrections");
    reset();
    idle(300,0,0);
    idle(250,KEY_ARM,0);
    idle(25,KEY_ARM,DROP);
    idle(550,KEY_ARM,0);
    check(!r.corrupt && r.rc.safety==RC_LOCKED && zero(),
          "a gap during hold requires release and a new press");
    ok=demand();
    idle(6,KEY_STOP,0);
    check(ok && !r.corrupt && r.rc.safety==RC_LOCKED && zero(),"stop clears all channels and integrators");
    ok=demand();
    idle(6,0,ADC_FAULT);
    check(ok && !r.corrupt && r.rc.safety==RC_LOCKED && zero(),"transmitter ADC fault forces stop");
    ok=demand();
    idle(6,4|KEY_ARM,ADC_FAULT);
    idle(100,0,DROP);
    idle(200,0,0);
    check(ok && !r.corrupt && r.rc.safety==RC_ESTOP && zero(),"emergency survives ADC loss and reconnection");
    ok=demand();
    idle(1,0,IMU_FAULT);
    check(ok && !r.corrupt && !r.p.attitude_valid && zero(),"IMU failure suppresses same tick");
    ok=demand();
    idle(130,0,BARO_DROP);
    ok &= !r.p.height_valid && zero();
    idle(50,0,0);
    check(ok && !r.corrupt && r.p.height_valid && r.rc.safety==RC_LOCKED && zero(),
          "barometer outage and recovery stay locked");
    ok=demand();
    Sample tumbling={.a.z=1,.g.x=600};
    for (int i=0;i<26;++i) tick(tumbling,101325.f,0,0);
    check(ok && !r.corrupt && r.p.attitude_valid && r.p.attitude.R[2][2]<.64f &&
          r.rc.safety==RC_LOCKED && zero(),"excess tilt locks without an Euler conversion");
}

// Reduced model about hover. Unknown values are varied, not inferred from mass.
// No ground contact, propeller calibration, battery model or horizontal position.
typedef struct {
    Quat q;
    Vec w;
    float z, vz, accel, response[4];
} Plant;
static void advance(Plant *s, float gain, float lag, float external_accel)
{
    float *d=s->response;
    for (int i=0;i<4;++i) d[i]+=dt/(dt+lag)*(r.mix.delta[i]-d[i]);
    // Reconstruct moments from physical positions, not the config.h indices.
    float x=.25f*(-d[0]+d[1]+d[2]-d[3]), y=.25f*(-d[0]-d[1]+d[2]+d[3]);
    float z=.25f*(-d[0]+d[1]-d[2]+d[3]), h=.25f*(d[0]+d[1]+d[2]+d[3]);
    Vec w=s->w;
    w.x+=dt*(3400*x-1.5f*w.x);
    w.y+=dt*(3400*y-1.5f*w.y);
    w.z+=dt*(2200*z-1.5f*w.z);
    s->w=w;
    const float k=dt*.00872664626f;
    Quat q=s->q;
    Quat a={q.w-k*(q.x*w.x+q.y*w.y+q.z*w.z), q.x+k*(q.w*w.x+q.y*w.z-q.z*w.y),
            q.y+k*(q.w*w.y+q.z*w.x-q.x*w.z), q.z+k*(q.w*w.z+q.x*w.y-q.y*w.x)};
    float n=sqrtf(a.w*a.w+a.x*a.x+a.y*a.y+a.z*a.z);
    s->q=(Quat){a.w/n,a.x/n,a.y/n,a.z/n};
    float up=1-2*(s->q.x*s->q.x+s->q.y*s->q.y);
    s->accel=(9.80665f+gain*h/.065f)*up-9.80665f-.45f*s->vz+external_accel;
    s->vz+=dt*s->accel;
    s->z+=dt*s->vz;
}
static void run_model(float gain,float lag)
{
    bool ok=start();
    check(ok,"center, filtered hold, sequence wrap, control enabled");
    Plant s={.q.w=1};
    float worst=0, peak=0, drift=0, below=0, max_v=0;
    bool signs=true, steady=true;
    for (unsigned i=0;i<3500;++i) {
        center();
        if (i<125) r.adc[AX_LIFT]=4095;
        if (i>=400 && i<525) r.adc[AX_ROLL]=3072;
        if (i>=800 && i<925) r.adc[AX_PITCH]=3072;
        if (i>=1200 && i<1325) r.adc[AX_YAW]=4095;
        if (i>=1750 && i<1875) r.adc[AX_LIFT]=0;
        // Stress case: injected velocity jump not observed by the IMU.
        if (SCENARIO==4 && i==2200) s.vz-=.2f;
        if (i==2200) s.w.x+=25;
        Quat q=s.q;
        float f=1+s.accel/9.80665f;
        Sample imu={.a={2*f*(q.x*q.z-q.w*q.y),2*f*(q.y*q.z+q.w*q.x),
                         f*(1-2*(q.x*q.x+q.y*q.y))},.g=s.w};
        float pa=101325.f-12.01f*s.z+((int)(i%7)-3)*.1f;
        // Isolated pressure outlier and three missing packets while tracking.
        if (i>=600 && i<616) pa+=300;
        tick(imu,pa,0,(i>=970 && i<985)?DROP:0);
        // Normal case: a 100 ms pulse measured by the accelerometer.
        float pulse=(SCENARIO!=4 && i>=2200 && i<2225) ? -2.f : 0.f;
        advance(&s,gain,lag,pulse);
        float error=fabsf(s.z-r.p.vertical.z);
        if (error>worst) worst=error;
        if (s.z>peak) peak=s.z;
        if (-s.z>below) below=-s.z;
        if (fabsf(s.vz)>max_v) max_v=fabsf(s.vz);
        if (r.rc.safety!=RC_ARMED || !(r.mix.scale>0 && r.mix.scale<=1) ||
            !(fabsf(s.vz)<1.5f && s.z>-.15f && s.z<.65f && error<.1f)) ok=false;
        if (i==524) signs &= s.q.x>.03f;
        if (i==924) signs &= s.q.y>.03f;
        if (i==1550) signs &= s.q.z<-.20f;
        if ((i>=1500 && i<1750) || i>=3250) {
            float e=fabsf(s.z-(i<1750?.5f:0.f));
            if (e>drift) drift=e;
            Quat t=r.rc.target.q;
            float dot=s.q.w*t.w+s.q.x*t.x+s.q.y*t.y+s.q.z*t.z;
            steady &= e<.05f && fabsf(s.vz)<.06f && fabsf(dot)>.9998f;
        }
    }
    log_text(SCENARIO==4 ? "STRESS unobserved dv=-0.2 m/s lag_ms=" : "MODEL lag_ms=");
    number((unsigned)(lag*1000+.5f));
    log_text(" peak_mm="); number((unsigned)(peak*1000+.5f));
    log_text(" max_est_error_mm="); number((unsigned)(worst*1000+.5f));
    log_text(" max_hold_error_mm="); number((unsigned)(drift*1000+.5f));
    log_text(" below_mm="); number((unsigned)(below*1000+.5f));
    log_text(" max_speed_mm_s="); number((unsigned)(max_v*1000+.5f)); log_text("\n");
    check(ok,"bounded tracking through short dropouts");
    check(r.p.vertical.rejected>0,"baro spike rejected");
    check(!r.corrupt && r.telemetry>=140,"telemetry and protocol integrity");
    check(signs,"Mode 2 roll, pitch and yaw directions in plant");
    check(steady,"0 -> 0.5 -> 0 m hold and disturbance recovery");
}
static bool off(void)
{
    return !r.corrupt && motor.report.phase==DRIVE_OFF && zero() &&
           r.rc.safety!=RC_ARMED && !(motor.report.duty[0]|motor.report.duty[1]|
                                           motor.report.duty[2]|motor.report.duty[3]);
}

static bool ramp(void)
{
    if (!start() || motor.report.phase!=DRIVE_WAIT || motor.report.duty[0]) return false;
    r.adc[AX_LIFT]=3600;
    idle(45,0,0);
    if (motor.report.phase!=DRIVE_WAIT || motor.report.duty[0]) return false;
    idle(90,0,0);
    return !r.corrupt && motor.report.phase==DRIVE_RAMP &&
           motor.report.duty[0]>0 && motor.report.duty[0]<500;
}

static void drive_errors(void)
{
    use_drive=true;
    DriveProfile bad=fixture;
    bad.idle=bad.ceiling;
    check(!drive_profile_ok(NULL) && !drive_profile_ok(&bad) && !drive_profile_ok(&(DriveProfile){0}),
          "missing or reversed duty limits rejected");
    bad=fixture;
    bad.hover=0;
    check(!drive_profile_ok(&bad),"only altitude hold requires hover");
    reset();
    battery.reading.mv=fixture.arm_mv-1;
    idle(300,0,0);
    idle(550,KEY_ARM,0);
    check(off() && motor.report.reason==D_LOW,"low battery inhibits arming");
    bool ok=start();
    idle(1300,0,0);
    check(ok && off() && motor.report.reason==D_TIMEOUT,"arming alone cannot spin; wait expires");
    ok=ramp();
    tick((Sample){.a.z=1,.g={10.f,-10.f,0.f}},101325.f,0,0);
    check(ok && r.p.pid.x.derivative>0 && r.p.pid.y.derivative<0 &&
          !r.p.pid.x.integral && !r.p.pid.y.integral &&
          !r.p.pid.z.integral && !r.p.pid.vertical.integral,
          "ramp preserves gyro damping without accumulating ground bias");
    center(); idle(7,0,0);
    check(ok && off(),"release on ground zeros all motors");
    ok=ramp(); idle(7,KEY_STOP,0);
    check(ok && off(),"stop in ramp");
    ok=ramp(); idle(7,8,0);
    check(ok && off() && r.rc.safety==RC_ESTOP,"latched emergency in ramp");
    ok=ramp(); idle(40,0,DROP);
    center(); idle(90,0,0);
    check(ok && off(),"radio loss cuts ramp; reconnect does not resume");
    ok=ramp(); idle(66,0,STALE_VBAT);
    check(ok && off() && motor.report.reason==D_VBAT,"stale battery conversion");
    ok=ramp(); battery.reading.mv=fixture.cutoff_mv;
    idle(1,0,0);
    check(ok && off() && motor.report.reason==D_LOW,"automatic cutoff");
    ok=ramp(); idle(1,0,IMU_FAULT);
    check(ok && off(),"missing IMU inhibits same update");
    ok=ramp(); idle(700,0,0);
    check(ok && off() && motor.report.reason==D_NO_LIFT,"failed liftoff timeout");
}

static void flight_path(bool brownout)
{
    use_drive=true;
    bool ok=start();
    float h=0,v=0,acc=0,power=0,peak=0;
    bool flew=false,landed=false,descending=false;
    for (unsigned i=0;i<3400;++i) {
        center();
        if (i<475) r.adc[AX_LIFT]=3300;
        if (i>=1300 && i<1500) {
            if (brownout) battery.reading.mv=fixture.land_mv-50;
            else r.adc[AX_LIFT]=0;
        } else battery.reading.mv=4000;
        tick((Sample){.a.z=1+acc/9.80665f},101325.f-12.01f*h,0,0);
        const DriveReport *out=&motor.report;
        float duty=.25f*(out->duty[0]+out->duty[1]+out->duty[2]+out->duty[3]);
        // Independent vertical plant with actuator lag and unilateral floor.
        power+=dt/(dt+.045f)*(duty/500.f-power);
        acc=9.80665f*(power-1)-.45f*v;
        v+=dt*acc;
        h+=dt*v;
        if (h<=0 && v<=0) { h=0; v=0; acc=0; }
        if (h>peak) peak=h;
        if (out->phase==DRIVE_TRACK && h>.2f) flew=true;
        if (out->phase==DRIVE_LAND) descending=true;
        if (descending && out->phase==DRIVE_TRACK) ok=false;
        if (out->reason==D_LANDED && off()) {
            landed=h<.01f && fabsf(v)<.05f;
            break;
        }
        if (!isfinite(h) || h>1.5f || (flew && out->phase==DRIVE_OFF)) ok=false;
    }
    log_text(brownout ? "DRIVE low battery" : "DRIVE pilot");
    log_text(" peak_mm="); number((unsigned)(peak*1000+.5f));
    log_text(" phase="); number(motor.report.phase);
    log_text(" reason="); number(motor.report.reason); log_text("\n");
    check(ok && flew && !r.corrupt,"full ADC-to-duty simulated liftoff and hold");
    check(descending && landed && off(),brownout ? "low battery descent latched to touchdown" :
                                                  "pilot descent, settled touchdown then zero duty");
}

int main(void)
{
    switch (SCENARIO) {
    case 0: safety(); break;
    case 1: run_model(.30f,.080f); break;
    case 2: run_model(.60f,.045f); break;
    case 3: run_model(.90f,.020f); break;
    case 4: run_model(.30f,.080f); break;
    case 5: drive_errors(); break;
    case 6: flight_path(false); break;
    case 7: flight_path(true); break;
    }
    *(volatile uint32_t *)0x50000004=failures;
    for (;;) {}
}
