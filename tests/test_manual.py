"""Mode 2 packets -> real three-state manual controller. No board, ADC1 or PWM output."""
from arm_test import run_test

HARNESS = r"""
#include "drive.h"
#include "pid_tuning.h"
#include "../../ToyRC/src/buttons.h"
#include "../../ToyRC/src/tx_frame.h"
#include <math.h>

static Drive motor;
static Allocation mix;
static Remote rc;
static Pipeline p;
static Buttons buttons;
static Calibration cal;
static uint16_t adc[AX_COUNT], seq;
static unsigned now, failed, invalid;
enum { EXPECTED_HOLD_MIN = 100, EXPECTED_HOLD_MAX = 800 };
enum { DROP = 1, NO_BARO = 2, NO_IMU = 4, TX_FAULT = 8, ROLL_RATE = 16, TUMBLE = 32 };
static const Sample level = {.a.z = 1.f};

static void check(bool ok, const char *msg)
{
    volatile uint32_t *log = (volatile uint32_t *)0x50000000;
    const char *tag = ok && !invalid ? "PASS manual: " : "FAIL manual: ";
    if (!ok || invalid) failed++;
    while (*tag) *log = *tag++;
    while (*msg) *log = *msg++;
    *log = 10;
}

static bool equal(unsigned v)
{
    for (unsigned i = 0; i < 4; i++)
        if (motor.report.duty[i] != v) return false;
    return true;
}

static float mean_pwm(void)
{
    const uint32_t *d = motor.report.duty;
    return .25f * (d[0] + d[1] + d[2] + d[3]);
}

// Recover the three axes from the four TIM2 requests (level, after handoff).
static float applied_yaw(void)
{
    const uint32_t *m = motor.report.duty;
    return .25f * ((float)m[0] + m[2] - m[1] - m[3]);
}

static bool direct_pwm(float base)
{
    Vec t = p.output.torque;
    float common = fmaxf(0.f, base + 1000.f*p.output.thrust_delta);
    float attitude[] = {-t.x-t.y+t.z, t.x-t.y-t.z, t.x+t.y+t.z, -t.x+t.y-t.z};
    const uint32_t *m = motor.report.duty;
    float r = .25f * ((float)m[1] + m[2] - m[0] - m[3]);
    float q = .25f * ((float)m[2] + m[3] - m[0] - m[1]);
    if (!(mix.scale >= 0.f && mix.scale <= 1.f) ||
        fabsf(mean_pwm() - common) > .51f ||
        fabsf(r - 1000.f*t.x*mix.scale) > .51f || fabsf(q - 1000.f*t.y*mix.scale) > .51f ||
        fabsf(applied_yaw() - 1000.f*t.z*mix.scale) > .51f ||
        applied_yaw()*t.z < 0.f || (t.z == 0.f && applied_yaw() != 0.f)) return false;
    bool fits = true, at_limit = false;
    for (unsigned i = 0; i < 4; ++i) {
        float duty = m[i], d = 1000.f*attitude[i];
        if (duty > 1000.f || fabsf(base + 1000.f*mix.delta[i] - duty) > .01f) return false;
        // Midpoint and difference each round within half a PWM permille.
        if (fabsf(duty - (common + d*mix.scale)) > 1.001f) return false;
        fits &= common + d >= 0.f && common + d <= 1000.f;
        at_limit |= duty == 0.f || duty == 1000.f;
    }
    return fits ? mix.scale == 1.f : at_limit;
}

static void center(void)
{
    for (unsigned i = 0; i < AX_COUNT; i++) adc[i] = 2048;
}

static void tick(uint8_t keys, unsigned faults)
{
    uint8_t filtered = 0;
    for (unsigned i = 0; i < 4; i++) filtered = buttons_tick(&buttons, keys);
    bool fresh = now % 64 == 0 && !(faults & NO_BARO);
    Sample imu = level;
    if (faults & ROLL_RATE) imu.g.x = 80.f; // deg/s: force one-sided saturation during release
    if (faults & TUMBLE) imu = (Sample){.g.x = 1000.f}; // 4 degrees per tick
    mix = drive_tick(&motor, &rc, &p, now, .004f, faults & NO_IMU ? NULL : &imu, fresh, 101325.f);
    if (rc.safety != RC_LOCKED && rc.safety != RC_ARMED && rc.safety != RC_ESTOP) invalid++;
    if (rc.safety != RC_ARMED && (!equal(0) || motor.trim || motor.collective ||
        motor.lift_started || motor.speed_requested || motor.handoff)) invalid++;
    if (motor.report.live != FW_MANUAL || motor.report.phase != (rc.safety == RC_ARMED ? 2u : 0u)) invalid++;
    if (rc.safety == RC_ARMED && !rc.target.manual_collective &&
        (DRIVE_hold_base_permille + 1000.f*p.output.thrust_delta > EXPECTED_HOLD_MAX + .01f ||
         DRIVE_hold_base_permille + 1000.f*p.output.thrust_delta < EXPECTED_HOLD_MIN - .01f ||
         motor.collective > EXPECTED_HOLD_MAX + .01f ||
         (!motor.handoff && motor.collective < EXPECTED_HOLD_MIN - .01f))) invalid++;
    for (unsigned i = 0; i < 4; i++) if (motor.report.duty[i] > DRIVE_ceiling) invalid++;
    // Same order as bench.c: service radio after the motor write.
    if (now % 20 == 0 && !(faults & DROP)) {
        uint8_t packet[RC_PACKET_BYTES];
        tx_frame(&cal, faults & TX_FAULT ? NULL : adc, filtered, seq++, packet);
        if (!remote_receive(&rc, packet, sizeof packet, now)) invalid++;
        if (motor.report.phase && rc.safety != RC_ARMED) drive_stop(&motor, &rc, &p, D_ABORT);
    }
    now += 4;
}
static void run(unsigned ms, uint8_t keys, unsigned faults)
{
    for (unsigned i = 0; i < ms; i += 4) tick(keys, faults);
}
static void reset(void)
{
    now = 0;
    seq = 65500;
    motor = (Drive){0};
    buttons = (Buttons){0};
    cal = (Calibration){0};
    center();
    remote_init(&rc);
    pipeline_reset(&p);
    run(1300, 0, 0);
}
static void arm(void)
{
    run(2120, KEY_ARM, 0);
    if (rc.safety != RC_LOCKED || !equal(0)) invalid++;
    run(300, 0, 0);
    if (rc.safety != RC_ARMED || !equal(DRIVE_armed_idle_permille)) invalid++;
}
static void release_lift(void)
{
    reset();
    arm();
    adc[AX_LIFT] = 2990;
    run(600, 0, 0);
    center();
}
static void fly(void)
{
    release_lift();
    run(200, 0, 0); // channel 73: 352 permille at 2.2/s takes 160 ms plus packet delivery
    if (!rc.tracking_height || !equal(DRIVE_hold_base_permille)) invalid++;
}

static void controls(void)
{
    Allocation a;
    check(allocate_corrections((ControlOut){.thrust_delta=.2f, .torque={.6f,.4f,.05f}}, &a)
          && a.scale == 1.f && fabsf(a.delta[0]+.75f)<1e-5f && fabsf(a.delta[1]-.35f)<1e-5f
          && fabsf(a.delta[2]-1.25f)<1e-5f && fabsf(a.delta[3]+.05f)<1e-5f,
          "M3 correction above 100 percent does not shrink M1/M2/M4");
    reset();
    run(1200, KEY_ARM, 0);
    run(320, 0, 0);
    check(rc.safety == RC_LOCKED && equal(0), "short AUX1 never arms");
    arm();
    run(11000, 0, 0);
    check(rc.safety == RC_ARMED && equal(50) && !rc.tracking_height,
          "idle beyond the old 5/10 s deadlines, no self-launch");
    for (unsigned i = 1; i <= 23; i++) {
        adc[AX_LIFT] = 2048 + i*41;
        run(300, 0, 0);
        if (rc.safety != RC_ARMED) invalid++;
    }
    run(6000, 0, 0);
    check(fabsf(p.output.vz_sp - .4f) < .0001f && !rc.tracking_height &&
          rc.safety == RC_ARMED && direct_pwm(300.f),
          "slow push to channel 73 commands +0.4 m/s before the first return");
    adc[AX_LIFT] = 4095;
    run(24, 0, 0);
    check(p.output.vz_sp == 1.f && direct_pwm(300.f) && equal(EXPECTED_HOLD_MAX),
          "full climb: 300 base plus 500 vertical increment");
    center();
    run(2600, 0, 0);
    check(rc.tracking_height && motor.trim == 300.f && direct_pwm(300.f) &&
          p.output.vz_sp == 0.f && rc.safety == RC_ARMED,
          "spring return holds height on the 30 percent base with the same vertical PID");
    adc[AX_ROLL] = adc[AX_PITCH] = adc[AX_YAW] = 3400;
    run(80, 0, 0);
    check(rc.safety == RC_ARMED && p.output.torque.x > 0 && p.output.torque.y > 0 &&
          p.output.torque.z < 0 && !equal(300) && direct_pwm(300.f),
          "simultaneous roll pitch yaw during hold preserve mean PWM");
    adc[AX_LIFT] = adc[AX_ROLL] = adc[AX_PITCH] = 4095;
    run(60, 0, 0);
    check(fabsf(mean_pwm() - EXPECTED_HOLD_MAX) <= .51f && direct_pwm(300.f) &&
          mix.scale > 0.f && p.output.torque.z < 0 && applied_yaw() < 0.f &&
          (motor.report.duty[1] == 1000 || motor.report.duty[3] == 1000) &&
          motor.report.duty[0] < motor.collective,
          "full climb: retain roll/pitch authority and protect requested yaw");
    center();
    adc[AX_LIFT] = 0;
    run(24, 0, 0);
    check(p.output.vz_sp == -1.f && direct_pwm(300.f), "full down sets speed on first frame");
    run(1176, 0, 0);
    check(rc.safety == RC_ARMED && p.output.vz_sp < 0 && direct_pwm(300.f) && mean_pwm() == EXPECTED_HOLD_MIN,
          "full down retains the collective floor for attitude before landing");
    adc[AX_LIFT] = 4095;
    run(24, 0, 0);
    check(rc.safety == RC_ARMED && p.output.vz_sp == 1.f && direct_pwm(300.f) && !equal(0),
          "descent remains reversible");
    center();
    run(60, 0, 0);
    float capture = rc.target.height_m;
    p.vertical.z += .2f;
    tick(0, NO_BARO);
    check(rc.tracking_height && rc.target.height_m == capture && p.output.vz_sp < 0,
          "center captures once, does not follow a disturbance");
}

static float vertical_pid_duty(void)
{
    return vz_pid.kp * (p.output.vz_sp - p.vertical.vz) +
           p.pid.vertical.integral - vz_pid.kd * p.pid.vertical.derivative;
}

// Recover the extra duty on unsaturated ticks, independently of the user's PID gains.
static float extra_height_duty(void)
{
    return p.output.thrust_delta - vertical_pid_duty();
}

static void height_response(void)
{
    float base = DRIVE_hold_base_permille;
    fly();
    p.vertical.vz = -.20f;
    rc.sticks.lift = 36; // -0.20 m/s
    tick(0, NO_BARO);
    check(fabsf(extra_height_duty()) < .00001f && !motor.brake_mps,
          "no feedforward on initial down-stick");
    rc.sticks.lift = 40;
    tick(0, NO_BARO);
    check(!rc.tracking_height && direct_pwm(base) &&
          fabsf(extra_height_duty() - fminf(.040f, vz_brake_ff * (4.f/45.f))) < .00001f,
          "braking starts before the stick reaches center");
    rc.sticks.lift = 50;
    tick(0, NO_BARO);
    float captured = rc.target.height_m, brake = extra_height_duty();
    check(rc.tracking_height && captured == p.vertical.z && p.output.vz_sp == 0.f &&
          brake >= 0.f && brake <= .04001f && direct_pwm(base),
          "recenter retains current altitude and adds bounded brake once");
    tick(0, NO_BARO);
    check(rc.target.height_m == captured && extra_height_duty() <= brake + .00001f,
          "brake decays without shifting the hold reference");
    p.vertical.vz = .01f;
    tick(0, NO_BARO);
    // The velocity step alone can drive D below the collective floor.
    float min_h = (EXPECTED_HOLD_MIN - base) * .001f;
    check(!motor.brake_mps && fabsf(p.output.thrust_delta - fmaxf(min_h, vertical_pid_duty())) < .00001f,
          "stop braking as soon as descent ends");

    fly();
    p.vertical.vz = -.2f;
    rc.sticks.lift = 36;
    tick(0, NO_BARO);
    rc.sticks.lift = 50;
    tick(0, NO_BARO);
    for (int i=0; i<125; ++i) {
        p.vertical.vz = -.02f;
        tick(0, 0);
    }
    rc.sticks.pitch = 90;
    Sample rising = {.a.z=1.10f};
    mix = drive_tick(&motor, &rc, &p, now, .004f, &rising, false, 0.f);
    check(p.vertical.vz < 0.f && !motor.brake_mps && motor.move_az > 0.f,
          "decayed brake cannot block lateral response with residual descent");

    fly();
    p.vertical.vz = -.7f;
    rc.sticks.lift = 0;
    tick(0, NO_BARO);
    rc.sticks.lift = 50;
    float integral = p.pid.vertical.integral;
    tick(0, NO_BARO);
    check(equal(EXPECTED_HOLD_MAX) && p.pid.vertical.integral == integral,
          "hard stop shares H cap and anti-windup");
    rc.sticks.lift = 0;
    tick(0, NO_BARO);
    check(!motor.brake_mps && equal(EXPECTED_HOLD_MIN), "renewed descent cancels brake immediately");
    rc.sticks.lift = 50;
    tick(0, NO_BARO);
    p.vertical.age = .51f;
    tick(0, NO_BARO);
    check(rc.target.manual_collective && !motor.brake_mps && !motor.move_az &&
          equal(DRIVE_hold_base_permille), "barometer fallback clears both corrections");

    for (int sign = -1; sign <= 1; sign += 2) {
        fly();
        rc.sticks.pitch = sign > 0 ? 90 : 10;
        tick(0, NO_BARO);
        check(fabsf(extra_height_duty()) < .00001f && direct_pwm(base),
              "pitch stick alone does not change collective");
        Sample imu = {.a.z=1.f + sign*.10f};
        for (int i=0; i<10; ++i) {
            rc.sticks.roll = sign > 0 ? 90 : 10;
            mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, false, 0.f);
            now += 4;
        }
        float extra = extra_height_duty();
        check(sign*motor.move_az > 0.f && sign*extra <= .00001f &&
              (xy_vz_lead_s == 0.f || vz_pid.kp == 0.f || sign*extra < 0.f) &&
              fabsf(extra) <= .02001f && direct_pwm(base),
              "lateral hold opposes upward and downward acceleration before mixing");
        drive_stop(&motor, &rc, &p, D_ABORT);
        check(!motor.move_az && !motor.brake_mps && equal(0),
              "stop clears lateral lead and motor output");
    }
}

// Simulated downward motion, centered yaw and a stationary 3 deg heading error.
// The collective may recover immediately; only the lost yaw margin should ramp.
static void yaw_recovery(void)
{
    const float base = DRIVE_hold_base_permille;
    for (int sign = -1; sign <= 1; sign += 2) {
        fly();
        p.attitude.q = (Quat){.w=.999657325f, .z=sign*.026176948f};
        // Start in steady descent, without a synthetic one-tick vertical D impulse.
        p.pid.vertical.previous = p.vertical.vz = -.60f;
        rc.sticks.lift = 0;
        tick(0, NO_BARO);
        float before = applied_yaw();
        check(mean_pwm() == EXPECTED_HOLD_MIN && sign*before == -EXPECTED_HOLD_MIN && direct_pwm(base),
              "descent: heading correction constrained by lower rail");
        rc.sticks.lift = 50;
        tick(0, NO_BARO);
        float first = applied_yaw();
        check(mean_pwm() == EXPECTED_HOLD_MAX && sign*first < -EXPECTED_HOLD_MIN &&
              fabsf(first-before) <= 32.5f && direct_pwm(base) && rc.heading.z == 0.f,
              "recovery: immediate collective, bounded yaw step, unchanged heading");
        bool gradual = true;
        for (int i=0; i<14; ++i) {
            float prev = applied_yaw();
            p.vertical.vz = -.60f;
            tick(0, NO_BARO);
            gradual &= sign*applied_yaw() <= sign*prev &&
                       fabsf(applied_yaw()-prev) <= 32.5f && direct_pwm(base);
        }
        // Zero gyro here: expect P plus the signed, bounded heading trim.
        float target = fminf(1000.f - EXPECTED_HOLD_MAX, 2000.f * yaw_pid.kp * yaw_p * .026176948f
                                   - sign * 1000.f * p.pid.z.integral);
        check(gradual && fabsf(sign*applied_yaw()+target) <= .51f,
              "recovery: both directions regain available heading authority");
    }
    for (int mode=0; mode<5; ++mode) {
        fly();
        p.attitude.q = (Quat){.w=.999048222f, .z=.043619387f}; // 5 deg
        p.pid.vertical.previous = p.vertical.vz = -.60f;
        rc.sticks.lift = 0;
        tick(0, NO_BARO);
        rc.sticks.lift = 50;
        tick(0, NO_BARO);
        if (mode == 0) rc.sticks.yaw = 100;
        if (mode == 1) p.attitude.q.z *= -1.f;
        if (mode == 2) p.attitude.q = (Quat){.w=1.f};
        if (mode == 3) rc.keys = KEY_ESTOP;
        if (mode == 4) {
            Sample spin = {.a.z=1.f, .g.z=90.f};
            mix = drive_tick(&motor, &rc, &p, now, .004f, &spin, false, 0.f);
            check(applied_yaw() <= -(1000.f - EXPECTED_HOLD_MAX) + 1.f && !motor.yaw_release && direct_pwm(base),
                  "actual spin takes priority over heading recovery");
            continue;
        }
        tick(0, NO_BARO);
        if (mode == 0) check(applied_yaw() == -(1000.f - EXPECTED_HOLD_MAX), "pilot yaw immediately takes priority");
        if (mode == 1) check(applied_yaw() == 1000.f - EXPECTED_HOLD_MAX, "opposite correction does not queue");
        if (mode == 2) check(applied_yaw() == 0.f, "no stored kick when heading error disappears");
        if (mode == 3) check(equal(0) && rc.safety != RC_ARMED, "stop bypasses yaw recovery");
    }
}

static void yaw_control(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        fly();
        // At the current gains 2 deg requests ~417 permille, over the 300 available.
        p.attitude.q = (Quat){.w=.999847695f, .z=sign*.017452406f}; // 2 deg
        tick(0, 0);
        const uint32_t *m = motor.report.duty;
        check(mix.scale < 1.f && p.pid.z.integral == 0.f && direct_pwm(300.f) &&
              m[0] == m[2] && m[1] == m[3] && (sign > 0 ? m[1] > m[0] : m[0] > m[1]),
              "saturated yaw: left error raises M2/M4, right raises M1/M3, no windup");
        // Learn trim at 1 deg, below the mixer rail in both directions.
        const float half_sine = .0087265355f;
        p.attitude.q = (Quat){.w=.999961923f, .z=sign*half_sine};
        run(80, 0, 0);
        float expected = fminf(yaw_pid.i_limit, .080f * yaw_pid.ki * 2.f * yaw_p * half_sine);
        check(mix.scale == 1.f && fabsf(p.pid.z.integral + sign * expected) < 1.e-6f && sign*applied_yaw() < 0.f,
              "centered yaw accumulates signed trim at the configured rate");
        float trim = p.pid.z.integral;
        rc.sticks.yaw = sign > 0 ? 100 : 0;
        tick(0, 0);
        check(p.pid.z.integral == trim, "pilot turn does not wind up heading trim");
        rc.sticks.yaw = 50;
        rc.heading = (Quat){.w=1.f};
        p.pid.z.integral = -sign * yaw_pid.i_limit;
        tick(0, 0);
        check(p.pid.z.integral == -sign * yaw_pid.i_limit, "heading trim respects its clamp");
        p.attitude.q.z *= -1.f;
        tick(0, 0);
        check(fabsf(p.pid.z.integral) < yaw_pid.i_limit, "opposite error unwinds heading trim");
        drive_stop(&motor, &rc, &p, D_ABORT);
        check(equal(0) && p.pid.z.integral == 0.f, "stop clears learned trim");

        fly();
        // 0.1 degree: above the PWM quantization threshold at low heading gain.
        p.attitude.q = (Quat){.w=1.f, .z=sign*.0008726645f};
        tick(0, NO_BARO);
        check(sign*p.output.rate_sp_dps.z < 0.f && sign*applied_yaw() < 0.f &&
              mix.scale == 1.f && direct_pwm(300.f),
              "small heading error: proportional braking, no saturation");
        // Centered yaw, no measured rate: only heading feedback can turn us back.
        p.attitude.q = (Quat){.w=.707106781f, .z=sign*.707106781f}; // 90 deg
        run(200, 0, 0);
        check(fabsf(rc.heading.z) < .00001f && sign*applied_yaw() < 0.f &&
              fabsf(rc.target.q.z - sign*.608761429f) < .0001f,
              "90 deg disturbance: bound this tick to 15 deg without moving the hold reference");
        p.attitude.q = (Quat){.w=.793353340f, .z=sign*.608761429f}; // 75 deg
        run(100, 0, 0);
        check(sign*p.output.rate_sp_dps.z < 0.f && sign*applied_yaw() < 0.f,
              "still recovering after the first 15 deg with stationary gyro");
        p.attitude.q = (Quat){.w=1.f};
        run(100, 0, 0);
        check(fabsf(p.output.rate_sp_dps.z) < .001f && applied_yaw() == 0.f,
              "yaw correction settles at the original heading");
        fly();
        adc[AX_YAW] = sign > 0 ? 4095 : 0;
        run(300, 0, 0);
        check(sign*applied_yaw() < 0.f && direct_pwm(300.f) && mean_pwm() == 300.f,
              "full yaw stick uses available differential without raising collective");
        center();
        run(100, 0, 0);
        check(fabsf(rc.heading.z + sign*.130526192f) < .0001f &&
              sign*applied_yaw() < 0.f, "stick release retains the bounded pilot heading");
        fly();
        bool braking = true;
        Sample imu = {.a.z=1.f, .g.x=2.f, .g.z=sign*10.f};
        for (unsigned i = 0; i < 25; ++i) {
            mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, false, 0.f);
            now += 4;
            braking &= rc.safety == RC_ARMED && sign*applied_yaw() < 0.f &&
                       motor.report.duty[0] > motor.report.duty[2] &&
                       motor.report.duty[3] > motor.report.duty[1] && direct_pwm(300.f);
        }
        check(braking, "25/25 combined roll and yaw samples retain both corrections");
        drive_stop(&motor, &rc, &p, D_ABORT);
        check(equal(0) && !p.pid.z.integral, "yaw cannot bypass disarm");
    }
}

// Vary the base to distinguish collective limits from fixed PID increments.
static void independent_height_and_yaw(void)
{
    const unsigned base = DRIVE_hold_base_permille;
    fly();
    adc[AX_LIFT] = 4095;
    run(120, 0, 0);
    check(fabsf(1000.f*p.output.thrust_delta + base - EXPECTED_HOLD_MAX) < .01f &&
          equal(EXPECTED_HOLD_MAX) && direct_pwm(base), "positive H respects the ceiling independent of base");
    adc[AX_LIFT] = 0;
    run(120, 0, 0);
    check(fabsf(1000.f*p.output.thrust_delta + base - EXPECTED_HOLD_MIN) < .01f &&
          equal(EXPECTED_HOLD_MIN) && direct_pwm(base), "negative H respects the floor independent of base");
    Sample imu;
    for (int sign = -1; sign <= 1; sign += 2) {
        imu = (Sample){.a.z=1.f, .g.z=sign*10.f};
        mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, false, 0.f);
        now += 4;
        check(rc.safety == RC_ARMED && mean_pwm() == EXPECTED_HOLD_MIN && sign*applied_yaw() < 0.f &&
              direct_pwm(base) && !motor.land_since_ms,
              "full descent: bidirectional braking survives, spin cancels landing");
    }
    // Force real rail contact at the current deg/s gains, not a sub-degree nudge.
    imu = (Sample){.a.z=1.f, .g={100.f,50.f,10.f}};
    mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, false, 0.f);
    check(mean_pwm() == EXPECTED_HOLD_MIN && applied_yaw() < 0.f && motor.report.duty[2] == 0 &&
          mix.scale > 0.f && direct_pwm(base), "descent reserve is not a per-motor floor");

    for (int sign = -1; sign <= 1; sign += 2) {
        fly();
        imu = (Sample){.a.z=1.f, .g.z=sign*30.f};
        mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, false, 0.f);
        check(sign*applied_yaw() < -.50f*base && direct_pwm(base),
              "pure yaw braking can use more than half the available PWM");
        fly();
        imu = (Sample){.a.z=1.f, .g={100.f,50.f,sign*10.f}};
        mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, false, 0.f);
        check(mix.scale > 0.f && mix.scale < 1.f && sign*applied_yaw() < 0.f &&
              direct_pwm(base), "saturated roll and pitch cannot reverse yaw braking");
    }
    fly();
    imu = (Sample){.a.z=1.f, .g={100.f,50.f,0.f}};
    mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, false, 0.f);
    check(mix.scale < 1.f && applied_yaw() == 0.f && direct_pwm(base),
          "unequal roll and pitch cannot invent yaw at saturation");
    for (int sign = -1; sign <= 1; ++sign) {
        fly();
        adc[AX_LIFT] = 1434; // channel 35: fractional common duty
        run(100, 0, 0);
        imu = (Sample){.a.z=1.f, .g={-5.f,-.25f,sign*.02f}};
        mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, false, 0.f);
        check(rc.sticks.lift == 35 && sign*applied_yaw() <= 0.f && direct_pwm(base),
              "paired PWM rounding cannot invent or reverse sub-permille yaw");
    }
}

static void manual_tilt(void)
{
    // Release with the previous estimate at 12 degrees and the new one at 16.
    reset();
    run(2120, KEY_ARM, 0);
    run(12, KEY_ARM, TUMBLE);
    uint8_t packet[RC_PACKET_BYTES];
    bool release = rc.pressing && rc_pack(packet, rc.sticks, 0, seq++) &&
                   remote_receive(&rc, packet, sizeof packet, now);
    tick(0, TUMBLE);
    check(release && p.attitude.R[2][2] < .966f && rc.safety == RC_LOCKED && equal(0),
          "release tick still requires a level attitude");
    fly();
    run(60, 0, TUMBLE | NO_BARO);
    check(fabsf(p.attitude.R[2][2] - .5f) < .01f && rc.safety == RC_ARMED &&
          motor.report.reason == D_OK && fabsf(mean_pwm() - 654.f) < 1.f &&
          motor.report.duty[0] > motor.report.duty[1], "60 degrees: cap mean, keep roll");
    run(32, 0, TUMBLE | NO_BARO);
    check(p.attitude.R[2][2] < 0 && rc.tracking_height && p.output.thrust_delta == .5f &&
          mean_pwm() == 300.f && mix.scale > 0.f && motor.report.duty[0] > motor.report.duty[1],
          "92 degrees: falling height no longer forces four full motors");
    run(88, 0, TUMBLE | NO_BARO);
    check(p.attitude.R[2][2] < -.99f && rc.safety == RC_ARMED && p.control_valid &&
          mean_pwm() == 300.f && mix.scale > 0.f && motor.report.duty[0] > motor.report.duty[1],
          "inverted: differential remains available without disarming");
    run(60, KEY_STOP, 0);
    check(rc.safety == RC_LOCKED && equal(0) && motor.report.reason == D_ABORT,
          "inverted AUX2 still stops without a false tilt reason");
    run(120, 0, 0);
    run(2200, KEY_ARM, 0);
    run(120, 0, 0);
    check(p.attitude.R[2][2] < -.99f && rc.safety == RC_LOCKED && equal(0),
          "cannot arm inverted");
    fly();
    run(60, 0, TUMBLE);
    run(60, 4, 0);
    check(rc.safety == RC_ESTOP && equal(0), "emergency still stops at high tilt");
}

static void stops(void)
{
    fly();
    run(40, KEY_STOP, 0);
    check(rc.safety == RC_LOCKED && equal(0) && !motor.trim && !p.pid.vertical.integral,
          "AUX2 clears duty and height memory");
    run(1000, 0, 0);
    arm();
    check(equal(50) && !rc.tracking_height, "deliberate rearm starts at idle");
    for (unsigned key = 4; key <= 8; key *= 2) {
        fly();
        run(40, key, 0);
        buttons = (Buttons){0}; // even a transmitter reset must not clear the latch
        run(400, 0, 0);
        run(2200, KEY_ARM, 0);
        run(80, 0, 0);
        check(rc.safety == RC_ESTOP && equal(0), key == 4 ? "AUX3 latched" : "AUX4 latched");
    }
    fly();
    run(200, 0, DROP);
    run(500, 0, 0);
    check(rc.safety == RC_LOCKED && equal(0) && motor.report.reason == D_LINK,
          "real radio loss locks, recovery cannot restart");
    fly();
    run(40, 0, TX_FAULT);
    check(rc.safety == RC_LOCKED && equal(0), "transmitter stop still works");
    fly();
    tick(0, NO_IMU);
    check(rc.safety == RC_LOCKED && equal(0), "invalid IMU blocks PWM immediately");
    fly();
    now += 16;
    tick(0, 0);
    check(rc.safety == RC_LOCKED && equal(0) && motor.report.reason == D_TIMING,
          "missed control deadline remains fail-closed");
}

static void gaps(void)
{
    reset();
    run(1800, KEY_ARM, 0);
    run(100, KEY_ARM, DROP);
    run(500, KEY_ARM, 0);
    run(300, 0, 0);
    check(rc.safety == RC_LOCKED && equal(0), "no arming across missing key frames");
    fly();
    run(700, 0, NO_BARO);
    check(rc.safety == RC_ARMED && !rc.tracking_height && !p.height_valid && equal(300),
          "barometer outage keeps level trim without stale PID");
    adc[AX_ROLL] = 3500;
    adc[AX_LIFT] = 3200;
    run(120, 0, NO_BARO);
    check(rc.safety == RC_ARMED && p.output.torque.x > 0 && motor.collective > 300,
          "throttle and attitude available without height");
    center();
    run(240, 0, 0);
    check(rc.safety == RC_ARMED && rc.tracking_height && p.height_valid,
          "height reacquisition does not rearm or replay stale target");
    unsigned count = rc.valid;
    uint8_t wire[RC_PACKET_BYTES] = {0};
    check(!remote_receive(&rc, wire, sizeof wire, now) && rc.valid == count && rc.safety == RC_ARMED,
          "single malformed packet does not lock or refresh link");
    reset();
    run(2200, KEY_ARM, 0);
    adc[AX_LIFT] = 3400;
    run(200, 0, 0);
    center();
    run(300, 0, 0);
    check(rc.safety == RC_LOCKED && equal(0), "release with throttle high does not start motors");
}

// Reproduce a real spring return: multiple stick packets, not 73 -> 50 in one tick.
static void handoff(void)
{
    reset();
    arm();
    adc[AX_LIFT] = 2990;
    run(600, 0, 0);
    const unsigned returning[] = {2810, 2660, 2500, 2376, 2294, 2048};
    bool steady = direct_pwm(300.f) && !rc.tracking_height;
    for (unsigned i = 0; i < sizeof(returning)/sizeof(returning[0]); ++i) {
        adc[AX_LIFT] = returning[i];
        run(60, 0, 0);
        steady &= direct_pwm(300.f) && p.output.vz_sp == remote_lift(&rc);
    }
    // At rest P and D vanish. Commanded climb must not be learned as trim.
    float hold = 300.f + 1000.f*p.pid.vertical.integral;
    check(steady && rc.tracking_height && rc.safety == RC_ARMED && motor.trim == 300.f &&
          p.output.vz_sp == 0.f && hold == 300.f && equal(300),
          "multi-frame release cannot pull hover down to idle");
    release_lift();
    tick(0, NO_BARO); // deliver centered frame before the feedback sample
    float before = motor.collective;
    p.vertical.vz = .10f;
    tick(0, NO_BARO | ROLL_RATE);
    float step = 4.f * vz_release_per_s;
    check(rc.safety == RC_ARMED && rc.tracking_height && p.output.thrust_delta < 0.f &&
          motor.climb_release && fabsf(mean_pwm() - (before-step)) < .51f &&
          mix.scale > 0.f && mix.scale < 1.f && motor.report.duty[0] == 1000 &&
          motor.report.duty[0] > motor.report.duty[1] && applied_yaw() == 0.f,
          "recenter: saturated roll still acts immediately around the ramped mean");
    release_lift();
    tick(0, NO_BARO); // deliver centered frame, then inject upward momentum
    before = motor.collective;
    p.vertical.vz = .8f;
    tick(0, NO_BARO);
    check(rc.tracking_height && rc.target.height_m == p.vertical.z && p.output.vz_sp == 0.f,
          "center captures this tick's new altitude, not the previous sample");
    check(motor.climb_release && p.output.thrust_delta < 0 && mean_pwm() > EXPECTED_HOLD_MIN,
          "capture at +0.8 m/s: signed H immediately, no abrupt motor cut");
    run(116, 0, NO_BARO); // 120 ms including the capture tick
    check(motor.climb_release && mean_pwm() > EXPECTED_HOLD_MIN &&
          fabsf(mean_pwm() - (before - 30.f*step)) < .51f && !p.pid.vertical.integral,
          "sustained climb: smooth release over multiple frames without winding up trim");
    run(200, 0, NO_BARO); // 320 ms total covers 800 -> 100 at 2.2/s
    check(rc.safety == RC_ARMED && !motor.climb_release && direct_pwm(300.f) && equal(EXPECTED_HOLD_MIN),
          "sustained climb: release ends at the collective floor");
    p.vertical.vz = -.8f;
    tick(0, NO_BARO);
    check(rc.tracking_height && p.output.thrust_delta > 0.f && direct_pwm(300.f) &&
          mean_pwm() <= EXPECTED_HOLD_MAX, "sinking above captured height restores positive duty");
    p.vertical.vz = -1.2f; // exceed the new ceiling even with the height loop still asking to descend
    tick(0, NO_BARO);
    check(rc.safety == RC_ARMED && rc.tracking_height && direct_pwm(300.f) &&
          equal(EXPECTED_HOLD_MAX), "sinking at center: recovery respects collective limit");
    reset();
    arm();
    adc[AX_LIFT] = 3300;
    run(600, 0, 0);
    center();
    run(300, 0, 0);
    check(rc.tracking_height && equal(300), "do not learn climb power as hover");
    reset();
    arm();
    adc[AX_LIFT] = 2660;
    run(120, 0, 0);
    adc[AX_LIFT] = 2500;
    run(120, 0, 0);
    check(!rc.tracking_height && !rc.target.manual_collective && direct_pwm(300.f) &&
          fabsf(p.output.vz_sp - 6.f/45.f) < .0001f,
          "after entry, dropping below 20 percent still commands positive vertical speed");
    center();
    tick(0, NO_BARO); // centered packet
    p.vertical.z = .37f;
    tick(0, NO_BARO);
    check(rc.safety == RC_ARMED && rc.tracking_height && rc.target.height_m == p.vertical.z &&
          motor.trim == 300 && motor.climb_release, "capture is immediate even while reducing duty");
    run(60, 0, NO_BARO);
    check(!motor.climb_release && equal(300), "release ends when the live request catches up");
    p.vertical.z = .32f;
    tick(0, NO_BARO);
    check(rc.target.height_m == .37f && p.output.thrust_delta > 0 && direct_pwm(300.f),
          "center holds the captured height, not the disturbed measurement");
    adc[AX_LIFT] = 0;
    run(40, 0, NO_BARO);
    check(!rc.tracking_height && p.output.vz_sp < 0, "down stick leaves height hold");
    center();
    p.vertical.z = .19f;
    run(40, 0, NO_BARO);
    check(rc.tracking_height && rc.target.height_m == .19f && direct_pwm(300.f),
          "return after descent captures the new height on the same base");
    reset();
    arm();
    adc[AX_LIFT] = 2294; // channel 56: above deadband, duty still at 5% idle
    run(60, 0, 0);
    check(equal(50) && motor.lift_started, "stick movement detected even at idle duty");
    center();
    run(60, 0, 0);
    check(!rc.tracking_height && equal(50) && !motor.speed_requested && !motor.lift_started,
          "a small nudge and release returns to idle, not hover");
}

static void hover_trim(void)
{
    fly();
    rc.sticks.lift = 100;
    tick(0, NO_BARO);
    float high = mean_pwm();
    rc.sticks.lift = 43; // recorded spring overshoot
    tick(0, NO_BARO);
    rc.sticks.lift = 50;
    tick(0, NO_BARO);
    check(rc.tracking_height && motor.climb_release &&
          fabsf(mean_pwm() - (high - 8.f*vz_release_per_s)) < .51f,
          "100 -> 43 -> 50: short spring rebound does not cut to the floor");
    rc.sticks.lift = 0;
    tick(0, NO_BARO);
    check(!motor.climb_release && equal(EXPECTED_HOLD_MIN), "deliberate descent bypasses release");
    rc.sticks.lift = 100;
    tick(0, NO_BARO);
    rc.sticks.lift = 50;
    tick(0, NO_BARO);
    p.vertical.vz = -.6f;
    tick(0, NO_BARO);
    check(!motor.climb_release && mean_pwm() == high, "sinking can add power immediately");

    fly();
    p.vertical.z -= .1f;
    run(320, 0, NO_BARO);
    float trim = p.pid.vertical.integral;
    check(fabsf(trim - vz_pid.ki * .1f * height_p * .32f) < .00001f && direct_pwm(300.f),
          "steady height error builds hover trim at the configured rate");
    rc.sticks.lift = 60;
    tick(0, NO_BARO);
    check(p.pid.vertical.integral == trim, "pilot command holds trim without accumulating");
    rc.sticks.lift = 50;
    tick(0, NO_BARO);
    run(60, 0, NO_BARO); // 60 -> 50 removes 98 permille in 12 control ticks
    check(!motor.climb_release && p.pid.vertical.integral == trim && fabsf(mean_pwm()-300.f-1000.f*trim) < .51f,
          "zero error retains learned duty after recenter");
    p.vertical.z -= .5f;
    tick(0, NO_BARO);
    check(equal(EXPECTED_HOLD_MAX) && p.pid.vertical.integral == trim, "upper H clamp prevents windup");
    p.vertical.z = rc.target.height_m + .02f;
    tick(0, NO_BARO);
    check(vz_pid.ki == 0.f || p.pid.vertical.integral < trim, "opposite error unwinds trim");
    p.vertical.age = .5f;
    tick(0, NO_BARO);
    check(!p.pid.vertical.integral && equal(300), "loss of feedback clears hover trim");
}

static void takeoff(void)
{
    reset();
    arm();
    adc[AX_LIFT] = 2581; // 63: 8/45
    run(80, 0, 0);
    check(rc.sticks.lift == 63 && equal(178) && rc.target.manual_collective &&
          !motor.speed_requested && !p.pid.vertical.initialized, "63: direct throttle only");
    adc[AX_LIFT] = 2622; // 64: 9/45
    tick(0, 0); // deliver the threshold packet after the motor write
    tick(0, 0);
    check(rc.sticks.lift == 64 && motor.speed_requested && !rc.target.manual_collective &&
          p.pid.vertical.initialized && fabsf(p.output.vz_sp - .2f) < .0001f &&
          !rc.tracking_height && motor.trim == 300.f && motor.handoff && equal(178),
          "64: speed PID runs immediately but common duty does not jump");
    bool smooth = true;
    for (unsigned i = 0; i < 60; ++i) {
        unsigned last = motor.report.duty[0];
        tick(0, 0);
        unsigned duty = motor.report.duty[0];
        smooth &= equal(duty) && duty >= last && duty <= last + 8;
    }
    check(smooth && !motor.handoff && direct_pwm(300.f) && motor.report.duty[0] > 300,
          "transfer rises at most 8 permille/tick then returns to direct signed mixing");
    adc[AX_LIFT] = 2581;
    run(60, 0, 0);
    check(!rc.target.manual_collective && !motor.handoff && !rc.tracking_height &&
          p.output.vz_sp > 0.f && direct_pwm(300.f), "63 again: no threshold chatter");
    center();
    run(100, 0, 0);
    check(rc.tracking_height && !motor.handoff && p.output.vz_sp == 0.f &&
          direct_pwm(300.f), "only center engages the height outer loop");

    reset();
    arm();
    adc[AX_LIFT] = 4095;
    tick(0, 0);
    tick(0, 0);
    check(motor.handoff && equal(50) && p.output.vz_sp == 1.f,
          "jump straight from idle to full stick keeps prior duty on the first tick");
    adc[AX_ROLL] = 2294;
    run(120, 0, 0); // attitude can already be limited by the lower PWM rail
    float available = fminf(motor.collective, 1000.f - motor.collective);
    check(motor.handoff && p.output.torque.x > 0.f &&
          motor.report.duty[1] > motor.report.duty[0] &&
          fabsf(motor.report.duty[1] - motor.collective -
                fminf(available, 1000.f*p.output.torque.x)) < .51f,
          "attitude correction is not ramped with the common duty");
    run(60, KEY_STOP, 0);
    check(rc.safety == RC_LOCKED && equal(0) && !motor.handoff && !motor.speed_requested,
          "AUX2 bypasses transfer and resets the threshold latch");

    reset();
    arm();
    run(700, 0, NO_BARO);
    adc[AX_LIFT] = 2622;
    run(100, 0, NO_BARO);
    check(!p.height_valid && rc.target.manual_collective && equal(200) &&
          !p.pid.vertical.initialized, "no height: threshold alone cannot run vertical PID");
    for (unsigned i = 0; i < 20 && !p.height_valid; i++) tick(0, 0);
    check(p.height_valid && motor.handoff && equal(200) && !rc.tracking_height &&
          p.output.vz_sp > 0.f, "height recovery starts from the actual manual duty");
    center();
    run(80, 0, 0);
    check(rc.tracking_height && !motor.handoff && equal(300),
          "recenter during transfer follows live target rather than finishing a climb");

    reset();
    arm();
    run(700, 0, NO_BARO);
    adc[AX_LIFT] = 2990;
    run(60, 0, NO_BARO);
    check(equal(400) && !motor.trim && rc.target.manual_collective,
          "without height, the first push remains direct above 20 percent");
    adc[AX_LIFT] = 2500;
    run(60, 0, NO_BARO);
    check(equal(300) && !rc.tracking_height, "manual spring return does not dip below hover");
    center();
    run(60, 0, NO_BARO);
    check(equal(300) && !rc.tracking_height && !p.pid.vertical.initialized,
          "manual fallback is not a height lock");
    run(120, 0, 0);
    check(rc.tracking_height && equal(300), "valid height at center engages hold");
    adc[AX_LIFT] = 2990;
    run(60, 0, 0);
    p.vertical.age = .5f;
    tick(0, NO_BARO);
    check(!p.height_valid && !motor.handoff && rc.target.manual_collective &&
          !p.pid.vertical.initialized && equal(580),
          "loss of feedback returns directly to manual without stale PID");
    adc[AX_LIFT] = 4095;
    run(80, 0, NO_BARO);
    check(rc.target.manual_collective && equal(1000), "manual fallback has no vertical PID limit");
    adc[AX_ROLL] = 4095;
    run(80, 0, NO_BARO);
    check(rc.target.manual_collective && mean_pwm() == 900.f && mix.scale > 0.f &&
          motor.report.duty[1] == 1000 && motor.report.duty[0] == 800,
          "manual at full throttle still gives up 10 points for attitude");
    center();
    adc[AX_LIFT] = 4095;
    run(80, 0, NO_BARO);
    for (unsigned i = 0; i < 20 && !p.height_valid; ++i) tick(0, 0);
    check(p.height_valid && !rc.target.manual_collective && motor.handoff &&
          motor.collective == EXPECTED_HOLD_MAX && mean_pwm() == EXPECTED_HOLD_MAX,
          "first feedback tick cannot carry manual throttle above the hold ceiling");
}

static void landing(void)
{
    fly();
    run(3400, 0, 0);
    check(rc.safety == RC_ARMED && rc.tracking_height && !motor.land_since_ms,
          "stationary center hold never starts landing timer");
    adc[AX_LIFT] = 0;
    tick(0, 0); // receiver delivers the down frame after this tick
    run(3000, 0, 0);
    check(rc.safety == RC_ARMED && motor.land_since_ms && now - motor.land_since_ms == 3000,
          "still armed at 2996 ms of continuous ground contact");
    tick(0, 0);
    check(rc.safety == RC_LOCKED && motor.report.reason == D_LANDED && equal(0) &&
          !mix.scale && !motor.land_since_ms && !motor.ground_valid && !p.pid.vertical.integral,
          "3000 ms: LAND disarms and clears PWM, PID and takeoff reference on this tick");
    adc[AX_LIFT] = 4095;
    run(300, 0, 0);
    center();
    run(400, 0, 0);
    check(rc.safety == RC_LOCKED && equal(0) && motor.report.reason == D_LANDED,
          "throttle and recenter cannot restart after landing");
    arm();
    check(equal(50) && !motor.lift_started && motor.report.reason == D_OK,
          "fresh AUX1 hold and release required after landing");
}

static void landing_cancel(void)
{
    fly();
    adc[AX_LIFT] = 0;
    run(2400, 0, 0);
    center();
    run(80, 0, 0);
    check(!motor.land_since_ms && rc.tracking_height, "recenter cancels landing");
    adc[AX_LIFT] = 0;
    run(1000, 0, 0);
    check(rc.safety == RC_ARMED && motor.land_since_ms, "separate contact times never add up");
    p.vertical.z = .60f;
    tick(0, NO_BARO);
    check(!motor.land_since_ms && equal(EXPECTED_HOLD_MIN), "descent floor above launch band is not a landing");
    p.vertical.z = 0.f;
    tick(0, NO_BARO);
    check(motor.land_since_ms != 0, "return to launch height restarts confirmation");
    p.vertical.vz = -.20f;
    tick(0, NO_BARO);
    check(!motor.land_since_ms && rc.safety == RC_ARMED, "ongoing descent resets timer");
    fly();
    adc[AX_LIFT] = 0;
    run(2600, 0, 0);
    run(1000, 0, NO_BARO);
    check(!p.height_valid && !motor.land_since_ms && rc.safety == RC_ARMED,
          "stale barometer prevents landing lock even with down stick");
    run(500, 0, 0);
    run(40, KEY_STOP, 0);
    check(rc.safety == RC_LOCKED && motor.report.reason == D_ABORT && equal(0),
          "AUX2 remains immediate during landing confirmation");
}

// Prescribed motion, not a thrust model. Keep the receiver fresh and the
// pressure rate at 50 Hz while driving the real 250 Hz manual control path.
static void xy_sample(Sample imu, int i, float dp)
{
    rc.last_ms = now;
    mix = drive_tick(&motor, &rc, &p, now, .004f, &imu, i%5 == 0, 101325.f+dp);
    now += 4;
    if (rc.safety != RC_ARMED || !p.control_valid) invalid++;
}

static void recenter(void)
{
    fly();
    for (int i=1; i<=250; i++) xy_sample(level, i, 0.f);
    const Drive start = motor;
    const Pipeline initial = p;
    const Remote neutral = rc;
    const unsigned t0 = now;
    const float base = DRIVE_hold_base_permille;
    bool pulse = true, recovery = true, clean = true;
    for (int pitch=0; pitch<=1; pitch++) for (int sign=-1; sign<=1; sign+=2)
    for (int dp=-1; dp<=1; dp++) {
        motor=start; p=initial; rc=neutral; now=t0;
        if (pitch) rc.sticks.pitch=50+sign*28;
        else rc.sticks.roll=50+sign*28;
        remote_rotation(&rc,&p,.004f,1.f);
        Quat q = p.attitude.q = rc.target.q;
        float lean = 2.f*asinf(pitch ? q.y : q.x);
        // Hold ~15 degrees with no horizontal acceleration. Return to
        // level in 200 ms. Pressure deviates only during those 200 ms.
        for (int i=-149; i<=500; ++i) {
            if (i==1) rc.sticks.roll=rc.sticks.pitch=50;
            float angle = i<=0 ? lean : i>=50 ? 0.f : lean*(50-i)/50.f;
            float rate = i>0 && i<=50 ? -lean*57.29577951f/.2f : 0.f;
            Sample imu = {.a.z=cosf(angle)};
            if (pitch) { imu.a.x=-sinf(angle); imu.g.y=rate; }
            else { imu.a.y=sinf(angle); imu.g.x=rate; }
            xy_sample(imu,i,i>0 && i<=50 ? dp : 0.f);
            float change = fabsf(mean_pwm()-base);
            clean &= p.height_valid && rc.tracking_height && rc.target.height_m==neutral.target.height_m &&
                     p.vertical.lateral==0.f && !p.vertical.rejected;
            if (i<=0 || !dp) clean &= change<=1.f;
            if (i<=0 || i>151) recovery &= p.vertical.recenter==0.f;
            if (i==125) recovery &= fabsf(p.vertical.recenter-.52f)<.01f;
            if (i>0 && i<=100) pulse &= p.vertical.recenter==1.f;
            if (i==50 && dp) pulse &= dp*(mean_pwm()-base)>0.f;
            // Include the entire fade and 1.4 s after it, not just the pulse.
            if (i>0) pulse &= change<=35.f;
            if (i==500) recovery &= change<=5.f;
        }
    }
    check(clean, "XY release: both axes, both signs, fixed target and no spurious collective");
    check(pulse, "XY release: +/-1 Pa for 200 ms, peak including rebound <=35 permille");
    check(recovery, "XY release: finite fade, residual <=5 permille after 2 s");

    // Check cancellation, early disturbances, and real inertial acceleration.
    motor=start; p=initial; rc=neutral; now=t0;
    rc.sticks.roll=78;
    p.attitude.q=(Quat){.w=.98480775f,.x=.17364818f};
    Sample tilted={.a={0,.34202014f,.93969262f}};
    for (int i=1; i<=50; ++i) xy_sample(tilted,i,0.f);
    rc.sticks.roll=50;
    Drive held=motor; Pipeline before=p; Remote centered=rc;
    const unsigned released_at=now;
    for (int sign=-1; sign<=1; sign+=2) {
        motor=held; p=before; rc=centered; now=released_at;
        Sample rising=tilted;
        rising.a.y*=1.f+.1f*sign;
        rising.a.z*=1.f+.1f*sign;
        xy_sample(rising,1,0.f);
        check(p.vertical.recenter==1.f && sign*p.vertical.vz>.003f && sign*(mean_pwm()-base)<0.f,
              "XY release: genuine vertical acceleration acts on first tick");
        rc.sticks.lift=50+sign*30;
        xy_sample(tilted,2,0.f);
        check(!p.vertical.recenter && !rc.tracking_height && sign*p.output.vz_sp>0.f,
              "XY release: lift command immediately restores ordinary weighting");
        motor=held; p=before; rc=centered; now=released_at;
        p.vertical.z+=sign*.1f;
        xy_sample(tilted,1,0.f);
        check(!p.vertical.recenter, "XY release: preserve feedback for pre-existing height error");
    }
    motor=held; p=before; rc=centered; now=released_at;
    for (int i=1; i<=130; ++i) xy_sample(tilted,1,0.f); // no fresh pressure
    check(!p.height_valid && !p.vertical.recenter && rc.target.manual_collective,
          "XY release: no extension of barometer timeout");
}

int main(void)
{
    switch (CASE) {
    case 0: controls(); break;
    case 1: stops(); break;
    case 2: gaps(); break;
    case 3: handoff(); hover_trim(); break;
    case 4: landing(); break;
    case 5: landing_cancel(); break;
    case 6: takeoff(); break;
    case 7: manual_tilt(); break;
    case 8: yaw_control(); break;
    case 9: independent_height_and_yaw(); break;
    case 10: height_response(); break;
    case 11: yaw_recovery(); break;
    case 12: recenter(); break;
    }
    *(volatile uint32_t*)0x50000004 = failed + invalid;
    for (;;) {}
}
"""
if __name__ == "__main__":
    for case, base in [(i, 300) for i in range(9)] + [(9, 280), (9, 350), (9, 370), (10, 280), (11, 280), (12, 350)]:
        status = run_test(f"#define CASE {case}\n" + HARNESS, "../../ToyRC/src/sticks",
                          "control_tick", "remote", "pipeline", "attitude", "vertical", "cascade",
                          "drive", defines=("MANUAL_THROTTLE=1", "ENABLE_MOTORS=1", "DRIVE_idle=0",
                                            "DRIVE_ceiling=1000", f"DRIVE_hold_base_permille={base}", "DRIVE_armed_idle_permille=50"))
        if status:
            raise SystemExit(status)
