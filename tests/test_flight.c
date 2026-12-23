#include <stdint.h>
#include <stdbool.h>
#include "actuator.h"
#include "flight.h"

static int s_failures;

#ifdef TEST_MMIO
/* Unicorn test harness: test-only MMIO at 0x50000000 (char) / 0x50000004 (exit). */
static void test_putc(char c)
{
    *(volatile uint32_t *)0x50000000u = (uint32_t)(uint8_t)c;
}

static void log_text(const char *s)
{
    while (*s != '\0') {
        test_putc(*s++);
    }
}

__attribute__((noreturn))
static void finish(int code)
{
    *(volatile uint32_t *)0x50000004u = (uint32_t)code;
    for (;;) {
    }
}
#else
static int semihost(int op, const void *arg)
{
    register uint32_t r0 __asm("r0") = (uint32_t)op;
    register uint32_t r1 __asm("r1") = (uint32_t)arg;
    __asm volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory");
    return (int)r0;
}

static void log_text(const char *s)
{
    (void)semihost(0x04, s); /* SYS_WRITE0 */
}

__attribute__((noreturn))
static void finish(int code)
{
    uint32_t block[2] = {0x20026u, (uint32_t)code};
    (void)semihost(0x20, block); /* SYS_EXIT_EXTENDED */
    for (;;) {
    }
}
#endif

#define CHECK(cond, message) do { \
    if (!(cond)) { \
        s_failures++; \
        log_text("FAIL: " message "\r\n"); \
    } \
} while (0)

static void make_packet(uint8_t p[PACKET_SIZE], uint8_t seq, uint8_t throttle,
                        int8_t roll, int8_t pitch, int8_t yaw, bool arm)
{
    p[0] = 0xA5u;
    p[1] = 0x51u;
    p[2] = seq;
    p[3] = throttle;
    p[4] = (uint8_t)roll;
    p[5] = (uint8_t)pitch;
    p[6] = (uint8_t)yaw;
    p[7] = arm ? 1u : 0u;
    p[8] = crc8(p, 8);
}

static Sample level_sample(void)
{
    Sample s = {{0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}};
    return s;
}

typedef struct {
    FC fc;
    uint32_t now;
    uint8_t seq;
} Rig;

static void rig_send(Rig *r, uint8_t throttle, int8_t roll, int8_t pitch,
                     int8_t yaw, bool arm)
{
    uint8_t p[PACKET_SIZE];
    make_packet(p, r->seq++, throttle, roll, pitch, yaw, arm);
    CHECK(receive(&r->fc, p, r->now), "test packet should be accepted");
}

static void rig_tick(Rig *r, Sample s, bool healthy)
{
    update(&r->fc, s, healthy, r->now, LOOP_US);
}

static void rig_arm(Rig *r)
{
    r->fc = (FC){0};
    r->now = 0u;
    r->seq = 1u;
    rig_send(r, 0u, 0, 0, 0, false);
    rig_tick(r, level_sample(), true);
    CHECK(r->fc.mode == READY, "neutral disarmed command reaches READY");
    rig_send(r, 0u, 0, 0, 0, true);
    rig_tick(r, level_sample(), true);
    CHECK(r->fc.mode == HOLD, "neutral arm command enters HOLD");
    while (r->fc.mode != ARMED && r->now < 1200000u) {
        r->now += LOOP_US;
        if ((r->now % 32000u) == 0u) {
            rig_send(r, 0u, 0, 0, 0, true);
        }
        rig_tick(r, level_sample(), true);
    }
    CHECK(r->fc.mode == ARMED, "one-second neutral hold arms");
    CHECK(r->fc.motor[0] == 0u && r->fc.motor[1] == 0u &&
          r->fc.motor[2] == 0u && r->fc.motor[3] == 0u,
          "armed at zero throttle keeps all motors stopped");
}

static void test_crc_and_packet_validation(void)
{
    log_text("crc and packets\r\n");
    const uint8_t check[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc8(check, 9) == 0xF4u, "CRC-8/SMBUS check vector");

    FC f = {0};
    uint8_t p[PACKET_SIZE];
    make_packet(p, 10u, 0u, 0, 0, 0, false);
    CHECK(receive(&f, p, 100u), "valid packet accepted");
    CHECK(f.have_rx && f.cmd.seq == 10u && !f.cmd.arm, "packet fields decoded");

    make_packet(p, 11u, 0u, 0, 0, 0, false);
    p[0] = 0u;
    CHECK(!receive(&f, p, 200u), "bad header rejected");
    make_packet(p, 11u, 0u, 0, 0, 0, false);
    p[8] ^= 1u;
    CHECK(!receive(&f, p, 200u), "bad CRC rejected");
    make_packet(p, 11u, 101u, 0, 0, 0, false);
    CHECK(!receive(&f, p, 200u), "throttle >100 rejected");
    make_packet(p, 11u, 0u, 101, 0, 0, false);
    CHECK(!receive(&f, p, 200u), "roll >100 rejected");
    make_packet(p, 11u, 0u, 0, -101, 0, false);
    CHECK(!receive(&f, p, 200u), "pitch <-100 rejected");
    make_packet(p, 11u, 0u, 0, 0, 0, false);
    p[6] = (uint8_t)-101;
    p[8] = crc8(p, 8);
    CHECK(!receive(&f, p, 200u), "yaw <-100 rejected");
    make_packet(p, 11u, 0u, 0, 0, 0, false);
    p[7] = 2u;
    p[8] = crc8(p, 8);
    CHECK(!receive(&f, p, 200u), "nonzero arm flag >1 rejected");
    CHECK(f.cmd.seq == 10u && f.last_rx == 100u, "invalid packets do not update command");

    make_packet(p, 9u, 0u, 0, 0, 0, false);
    CHECK(!receive(&f, p, 200u), "old sequence rejected");
    make_packet(p, 10u, 0u, 0, 0, 0, false);
    CHECK(!receive(&f, p, 200u), "duplicate sequence rejected");
    make_packet(p, 11u, 0u, 0, 0, 0, false);
    CHECK(receive(&f, p, 200u), "next sequence accepted");

    f = (FC){0};
    make_packet(p, 254u, 0u, 0, 0, 0, false);
    CHECK(receive(&f, p, 0u), "seq 254 accepted");
    make_packet(p, 255u, 0u, 0, 0, 0, false);
    CHECK(receive(&f, p, 40000u), "seq 255 accepted");
    make_packet(p, 0u, 0u, 0, 0, 0, false);
    CHECK(receive(&f, p, 80000u), "seq wrap to 0 accepted");
    make_packet(p, 1u, 0u, 0, 0, 0, false);
    CHECK(receive(&f, p, 120000u), "seq 1 after wrap accepted");
}

static void test_arming_and_disarm(void)
{
    log_text("arming and disarming\r\n");
    Rig r;
    rig_arm(&r);

    r.now += LOOP_US;
    rig_send(&r, 30u, 0, 0, 0, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.mode == ARMED, "throttle above deadband keeps armed mode");
    CHECK(r.fc.motor[0] > 0u && r.fc.motor[1] > 0u &&
          r.fc.motor[2] > 0u && r.fc.motor[3] > 0u,
          "positive throttle produces torque on all motors");

    r.now += LOOP_US;
    rig_send(&r, 0u, 0, 0, 0, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.mode == ARMED, "zero throttle while armed stays armed");
    CHECK(r.fc.motor[0] == 0u && r.fc.motor[3] == 0u,
          "throttle deadband stops motors and resets integrators");
    CHECK(r.fc.integral.x == 0.0f && r.fc.integral.y == 0.0f && r.fc.integral.z == 0.0f,
          "integrators are cleared at low throttle");

    r.now += LOOP_US;
    rig_send(&r, 0u, 0, 0, 0, false);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.mode == READY, "disarm with neutral sticks returns to READY");
    CHECK(r.fc.motor[0] == 0u && r.fc.motor[1] == 0u &&
          r.fc.motor[2] == 0u && r.fc.motor[3] == 0u,
          "disarm stops all motors");

    /* Cannot bypass the arming hold with non-neutral sticks or throttle. */
    Rig bad;
    bad.fc = (FC){0};
    bad.now = 0u;
    bad.seq = 1u;
    rig_send(&bad, 0u, 0, 0, 0, false);
    rig_tick(&bad, level_sample(), true);
    bad.now += LOOP_US;
    rig_send(&bad, 10u, 0, 0, 0, true);
    rig_tick(&bad, level_sample(), true);
    CHECK(bad.fc.mode == LOCKED && bad.fc.motor[0] == 0u,
          "arming refused with non-zero throttle");
}

static void test_failsafes(void)
{
    log_text("failsafes\r\n");
    Rig r;
    rig_arm(&r);
    r.now += LOOP_US;
    rig_send(&r, 40u, 0, 0, 0, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.mode == ARMED && r.fc.motor[0] > 0u, "armed before timeout");

    uint32_t last_good = r.fc.last_rx;
    while ((uint32_t)(r.now - last_good) < RX_TIMEOUT_US - LOOP_US) {
        r.now += LOOP_US;
        rig_tick(&r, level_sample(), true);
    }
    CHECK(r.fc.mode == ARMED, "still armed just before RX timeout");
    r.now += LOOP_US;
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.mode == LOCKED && !r.fc.have_rx, "RX timeout disarms");
    CHECK(r.fc.motor[0] == 0u && r.fc.motor[1] == 0u &&
          r.fc.motor[2] == 0u && r.fc.motor[3] == 0u,
          "RX timeout zeroes all motors");

    /* Even if the next packet asks to arm, a timeout requires fresh arming. */
    r.now += LOOP_US;
    rig_send(&r, 40u, 0, 0, 0, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.mode == LOCKED && r.fc.motor[0] == 0u,
          "fresh arm request after timeout cannot skip arming hold");

    rig_arm(&r);
    r.now += LOOP_US;
    rig_tick(&r, level_sample(), false);
    CHECK(r.fc.mode == LOCKED && r.fc.motor[0] == 0u, "unhealthy IMU disarms");
    rig_arm(&r);
    r.now += LOOP_US;
    update(&r.fc, level_sample(), true, r.now, 9000u);
    CHECK(r.fc.mode == LOCKED && r.fc.motor[0] == 0u, "late control tick disarms");
    rig_arm(&r);
    r.now += LOOP_US;
    update(&r.fc, level_sample(), true, r.now, 1000u);
    CHECK(r.fc.mode == LOCKED && r.fc.motor[0] == 0u, "short control tick disarms");

    Sample bad = {{0.0f, 0.0f, 0.5f}, {700.0f, 0.0f, 0.0f}};
    rig_arm(&r);
    r.now += LOOP_US;
    rig_tick(&r, bad, true);
    CHECK(r.fc.mode == LOCKED && r.fc.motor[0] == 0u, "gyro saturation disarms");
}

static void test_attitude_filter_signs(void)
{
    log_text("attitude filter signs\r\n");
    FC f = {0};
    /* Right side down by 20 degrees: specific force has +Y component. */
    Sample right = {{0.0f, 0.3420201f, 0.9396926f}, {0.0f, 0.0f, 0.0f}};
    for (uint32_t i = 0; i < 300u; i++) {
        update(&f, right, true, i * LOOP_US, LOOP_US);
    }
    CHECK(f.roll > 18.0f && f.roll < 21.0f, "right-side-down gives positive roll");
    CHECK(f.pitch > -0.5f && f.pitch < 0.5f, "pure roll leaves pitch near zero");

    f = (FC){0};
    /* Nose up by 20 degrees: specific force has -X component. */
    Sample nose_up = {{-0.3420201f, 0.0f, 0.9396926f}, {0.0f, 0.0f, 0.0f}};
    for (uint32_t i = 0; i < 300u; i++) {
        update(&f, nose_up, true, i * LOOP_US, LOOP_US);
    }
    CHECK(f.pitch > 18.0f && f.pitch < 21.0f, "nose-up gives positive pitch");
    CHECK(f.roll > -0.5f && f.roll < 0.5f, "pure pitch leaves roll near zero");

    /* Positive sensor Y is nose-down in the right-handed X-forward/Y-left/Z-up frame. */
    f = (FC){0};
    Sample nose_down_rate = {{0.0f, 0.0f, 1.0f}, {0.0f, 20.0f, 0.0f}};
    update(&f, nose_down_rate, true, 4000u, LOOP_US);
    CHECK(f.pitch < -0.05f, "positive gyro Y integrates nose-down");

    /* Positive gyro Z turns the nose left. */
    f = (FC){0};
    Sample nose_left_rate = {{0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 45.0f}};
    update(&f, nose_left_rate, true, 4000u, LOOP_US);
    CHECK(f.pitch > -0.5f && f.pitch < 0.5f, "yaw rate does not disturb pitch");
}

static void test_mixer_directions(void)
{
    log_text("mixer directions\r\n");
    Rig r;

    rig_arm(&r);
    r.now += LOOP_US;
    rig_send(&r, 40u, 100, 0, 0, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.motor[0] > r.fc.motor[1] && r.fc.motor[3] > r.fc.motor[2],
          "roll right raises left motors and lowers right motors");
    CHECK(r.fc.motor[0] == r.fc.motor[3] && r.fc.motor[1] == r.fc.motor[2],
          "pure roll has symmetric diagonal pairs");
    CHECK(r.fc.motor[1] > 0u, "roll right does not stop inside motors at mid throttle");

    rig_arm(&r);
    r.now += LOOP_US;
    rig_send(&r, 40u, 0, 100, 0, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.motor[0] > r.fc.motor[2] && r.fc.motor[1] > r.fc.motor[3],
          "pitch nose-up raises front motors and lowers rear motors");
    CHECK(r.fc.motor[0] == r.fc.motor[1] && r.fc.motor[2] == r.fc.motor[3],
          "pure pitch has symmetric left/right pairs");

    rig_arm(&r);
    r.now += LOOP_US;
    rig_send(&r, 40u, 0, 0, 100, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.motor[1] > r.fc.motor[0] && r.fc.motor[3] > r.fc.motor[2],
          "yaw right raises CCW motors and lowers CW motors");
    CHECK(r.fc.motor[1] == r.fc.motor[3] && r.fc.motor[0] == r.fc.motor[2],
          "pure yaw has symmetric opposite pairs");

    rig_arm(&r);
    r.now += LOOP_US;
    rig_send(&r, 100u, 100, 100, 100, true);
    rig_tick(&r, level_sample(), true);
    bool in_range = true;
    bool at_limit = false;
    for (int i = 0; i < 4; i++) {
        if (r.fc.motor[i] > 800u) {
            in_range = false;
        }
        if (r.fc.motor[i] == 800u) {
            at_limit = true;
        }
    }
    CHECK(in_range, "mixer saturation never exceeds 800 permille");
    CHECK(at_limit, "full command reaches but does not exceed output cap");
}

static void test_instability_guards(void)
{
    log_text("instability guards\r\n");
    Rig r;
    rig_arm(&r);
    r.fc.roll = 60.0f;
    r.now += LOOP_US;
    rig_send(&r, 40u, 0, 0, 0, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.mode == LOCKED && r.fc.motor[0] == 0u, "excessive roll estimate disarms");

    rig_arm(&r);
    r.fc.pitch = -60.0f;
    r.now += LOOP_US;
    rig_send(&r, 40u, 0, 0, 0, true);
    rig_tick(&r, level_sample(), true);
    CHECK(r.fc.mode == LOCKED && r.fc.motor[0] == 0u, "excessive pitch estimate disarms");

    Rig upside_down;
    upside_down.fc = (FC){0};
    upside_down.now = 0u;
    upside_down.seq = 1u;
    Sample inverted = {{0.0f, 0.0f, -1.0f}, {0.0f, 0.0f, 0.0f}};
    rig_send(&upside_down, 0u, 0, 0, 0, false);
    rig_tick(&upside_down, inverted, true);
    CHECK(upside_down.fc.mode == LOCKED, "inverted airframe cannot reach READY");
    upside_down.now += LOOP_US;
    rig_send(&upside_down, 0u, 0, 0, 0, true);
    rig_tick(&upside_down, inverted, true);
    CHECK(upside_down.fc.mode == LOCKED && upside_down.fc.motor[0] == 0u,
          "inverted airframe cannot arm");
}

static void test_actuator_output(void)
{
    log_text("actuator mapping and duty\r\n");
    FC fc = {0};
    fc.motor[0] = 100u;
    fc.motor[1] = 200u;
    fc.motor[2] = 300u;
    fc.motor[3] = 400u;

    uint16_t hw[4] = {0u, 0u, 0u, 0u};
    // Independent PCB order: MOTOR1=FR, MOTOR2=FL, MOTOR3=RL, MOTOR4=RR.
    const uint16_t expected[4] = {200u, 100u, 400u, 300u};
    actuator_map_motors(&fc, hw);
    CHECK(hw[0] == expected[0] && hw[1] == expected[1] &&
          hw[2] == expected[2] && hw[3] == expected[3],
          "motor mixer outputs map to the configured PWM channels");

    CHECK(actuator_duty_counts(0u) == 0u, "0 permille gives 0 PWM counts");
    CHECK(actuator_duty_counts(100u) == PWM_COUNTS / 10u, "10% of the PWM period");
    CHECK(actuator_duty_counts(800u) == PWM_COUNTS * 4u / 5u, "80% of the PWM period");
    CHECK(actuator_duty_counts(1000u) == PWM_COUNTS, "100% gives a full PWM period");
    CHECK(actuator_duty_counts(1500u) == PWM_COUNTS, "duty conversion clamps to 100%");
}

int main(void)
{
    log_text("ToyFC flight logic tests\r\n");
    test_actuator_output();
    test_crc_and_packet_validation();
    test_arming_and_disarm();
    test_failsafes();
    test_attitude_filter_signs();
    test_mixer_directions();
    test_instability_guards();
    if (s_failures == 0) {
        log_text("PASS: all flight logic checks\r\n");
        finish(0);
    }
    log_text("FAIL: flight logic checks failed\r\n");
    finish(1);
}

