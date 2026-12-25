#include "pid_trace.h"

#if RF_PID_TRACE
#include "pid_tuning.h"
// 375 * 34 = 12750 bytes. Keep the existing 4 KiB stack on the C8.
// Store only fixed-point samples in flight. No RF writes or text formatting.
typedef struct { uint8_t b[34]; } SampleBytes;
static SampleBytes ring[PID_TRACE_SAMPLES], preview;
static unsigned head, count, cursor, passes, after_center;
static uint32_t session;
static bool was_armed, preview_half;
static uint32_t preview_id;
static unsigned interval_us, skipped;
#if RF_PID_HEIGHT
enum { STRIDE = 5, MOVE_US = 80000, AFTER_CENTER = 150 }; // 3 s after the release sample
static enum { BEFORE_HOLD, IN_HOLD, LEFT_HOLD, AFTER_RELEASE } window;
static unsigned move_us;
static bool moving;
#else
enum { STRIDE = 1, AFTER_CENTER = 313 };
static bool triggered;
#endif
enum { HALF = 1u << 9, LAST = 1u << 10, LIVE = 1u << 11, REPEATS = 3 };
_Static_assert(PID_TRACE_SAMPLES < HALF && CONTROL_HZ == 250, "check PID trace timing");

static void put16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)x;
    p[1] = (uint8_t)(x >> 8);
}

static uint8_t fixed(uint8_t *p, float value)
{
    // Reject nonfinite floats even when built with finite-math optimizations.
    union { float f; uint32_t u; } v = {value};
    uint8_t clipped = 0;
    if ((v.u & 0x7f800000u) == 0x7f800000u) { value = 0.f; clipped = 128; }
    if (value > 32767.f) { value = 32767.f; clipped = 128; }
    if (value < -32768.f) { value = -32768.f; clipped = 128; }
    put16(p, (uint16_t)(int32_t)(value + (value < 0.f ? -.5f : .5f)));
    return clipped;
}

#if RF_PID_HEIGHT
// '#': <H12h2H4B, 34 bytes. All values are from ONE control tick, not
// averages. dt_us spans the recorded interval, including the skipped ticks.
static void sample(SampleBytes *out, const Pipeline *p, Vec gyro, const Drive *drive,
                   const Remote *rc, float mix_scale, uint32_t dt_us)
{
    (void)gyro;
    uint8_t *b = out->b;
    const Vertical *v = &p->vertical;
    bool armed = rc->safety == RC_ARMED;
    bool closed = armed && p->height_valid && !rc->target.manual_collective;
    bool hold = closed && rc->tracking_height;
    float h = closed ? p->output.thrust_delta : 0.f;
    float req = closed ? drive->height_trace.request : 0.f;
    uint8_t flags = (p->height_valid ? 1 : 0) | (closed ? 2 : 0) | (hold ? 4 : 0)
                  | (armed && (drive->handoff || drive->climb_release) ? 8 : 0)
                  | (req > h ? 16 : 0) | (req < h ? 32 : 0)
                  | (closed && drive->height_trace.used_i != p->pid.vertical.integral ? 64 : 0);
    put16(b, dt_us > 65535u ? 65535u : (uint16_t)dt_us);
    flags |= fixed(b+2, hold ? rc->target.height_m * 1000.f : 0.f);
    flags |= fixed(b+4, v->z * 1000.f);
    flags |= fixed(b+6, v->baro_z * 1000.f);
    flags |= fixed(b+8, closed ? p->output.vz_sp * 1000.f : 0.f);
    flags |= fixed(b+10, v->vz * 1000.f);
    flags |= fixed(b+12, v->az * 100.f);
    // Signed duty in 0.1 permille. The I used for PWM may have been rolled
    // back for the NEXT tick. Do not recompute D from decimated samples.
    float prop = closed ? vz_pid.kp * (p->output.vz_sp - v->vz) : 0.f;
    float deriv = closed ? -vz_pid.kd * p->pid.vertical.derivative : 0.f;
    flags |= fixed(b+14, prop * 10000.f);
    flags |= fixed(b+16, closed ? drive->height_trace.used_i * 10000.f : 0.f);
    flags |= fixed(b+18, deriv * 10000.f);
    flags |= fixed(b+20, closed ? drive->height_trace.pid * 10000.f : 0.f);
    flags |= fixed(b+22, req * 10000.f);
    flags |= fixed(b+24, h * 10000.f);
    if (hold) {
        // The closed-loop base is an integer permille. Use the other 6 bits
        // for tilt >5 deg, completed tilt dwell, lateral cue and release.
        unsigned base = (unsigned)drive->height_trace.base_pm;
        unsigned tilt = p->attitude.R[2][2] < .9961947f;
        unsigned dwell = drive->lean_s >= .080f;
        unsigned lateral = (unsigned)(v->lateral * 7.f + .5f);
        unsigned release = window == AFTER_RELEASE && after_center == 0;
        put16(b+26, (uint16_t)(base | (tilt << 10) | (dwell << 11) |
                               (lateral << 12) | (release << 15)));
    } else {
        flags |= fixed(b+26, armed ? drive->height_trace.base_pm * 10.f : 0.f);
    }
    const uint32_t *m = drive->report.duty;
    // Sum <= 4000. High nibble: two bits per axis, 1/2/3 = -/0/+, 0 = legacy.
    unsigned roll = 2 + stick_direction(rc->sticks.roll);
    unsigned pitch = 2 + stick_direction(rc->sticks.pitch);
    unsigned sum = m[0]+m[1]+m[2]+m[3];
    put16(b+28, (uint16_t)(sum | (roll << 12) | (pitch << 14)));
    b[30] = rc->sticks.lift | (v->recenter > 0.f ? 128u : 0u);
    b[31] = v->age >= 1.02f ? 255u : (uint8_t)(v->age * 250.f + .5f);
    b[32] = (uint8_t)(mix_scale * 255.f + .5f);
    b[33] = flags;
}
#else
static void vector(uint8_t *p, Vec v, float scale)
{
    fixed(p, v.x * scale);
    fixed(p + 2, v.y * scale);
    fixed(p + 4, v.z * scale);
}

static void sample(SampleBytes *out, const Pipeline *p, Vec gyro, const Drive *drive,
                   const Remote *rc, float mix_scale, uint32_t dt_us)
{
    (void)rc;
    uint8_t *b = out->b;
    Quat q = p->attitude.q;
    fixed(b, q.w * 32767.f);
    vector(b + 2, (Vec){q.x, q.y, q.z}, 32767.f);
    vector(b + 8, gyro, 16.f);                      // controller input, deg/s
    put16(b + 14, dt_us > 65535u ? 65535u : (uint16_t)dt_us);
    b[16] = (uint8_t)(mix_scale * 255.f + .5f);
    vector(b + 17, p->output.rate_sp_dps, 128.f);    // outer loop, deg/s
    vector(b + 23, p->output.torque, 32767.f);       // signed duty before mixing
    b[33] = 0;
    for (unsigned i = 0; i < 4; ++i) {
        unsigned duty = drive->report.duty[i];        // TIM2 M1..M4, 0..1000
        b[29 + i] = (uint8_t)duty;
        b[33] |= (uint8_t)((duty >> 8) << (2 * i));
    }
}
#endif

// Each half: marker + base64(3B tag, 17B data, CRC8) + CRLF.
// Even if packets are lost the PC never splices two different samples.
static void encode(uint8_t *line, const SampleBytes *s, uint32_t tag)
{
    static const char alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    uint8_t raw[21];
    put16(raw, (uint16_t)tag);
    raw[2] = (uint8_t)(tag >> 16);
    unsigned offset = tag & HALF ? 17 : 0;
    for (unsigned i = 0; i < 17; ++i) raw[3 + i] = s->b[offset + i];
    uint8_t crc = RF_PID_HEIGHT ? '#' : 0;
    for (unsigned i = 0; i < 20; ++i) {
        crc ^= raw[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint8_t)((crc << 1) ^ ((crc & 128u) ? 7u : 0u));
    }
    raw[20] = crc;
    *line++ = RF_PID_HEIGHT ? '#' : '!';
    for (unsigned i = 0; i < sizeof(raw); i += 3) {
        unsigned v = (raw[i] << 16) | (raw[i+1] << 8) | raw[i+2];
        *line++ = alphabet[v >> 18];
        *line++ = alphabet[(v >> 12) & 63u];
        *line++ = alphabet[(v >> 6) & 63u];
        *line++ = alphabet[v & 63u];
    }
    *line++ = '\r';
    *line = '\n';
}

static void reset_capture(void)
{
    head = count = after_center = interval_us = skipped = 0;
#if RF_PID_HEIGHT
    window = BEFORE_HOLD;
    move_us = 0;
    moving = false;
#else
    triggered = false;
#endif
}

bool pid_trace_tick(uint8_t line[PID_TRACE_LINE], uint32_t tick, uint32_t dt_us,
                    const Drive *drive, const Remote *rc, const Pipeline *p,
                    Vec gyro, float mix_scale)
{
    if (rc->safety == RC_ARMED) {
        if (!was_armed) {
            reset_capture();
            passes = 0;
            preview_half = false;
            session = (tick & 4095u) << 12;
            was_armed = true;
        }
        if (!drive->lift_started || !p->control_valid || !p->attitude_valid) {
            // Discard a sub-threshold nudge; never concatenate across an idle gap.
            reset_capture();
            return false;
        }
#if RF_PID_HEIGHT
        // Track the actual stick edge at 250 Hz even when the controller's
        // pressure guard did not activate. Capture its aftermath in any mode.
        bool edge = false;
        if (window == AFTER_RELEASE) {
            if (after_center >= AFTER_CENTER) return false;
        } else if (rc->tracking_height && p->height_valid && !rc->target.manual_collective) {
            // A resumed hold starts a new contiguous segment, never splice in a gap.
            if (window == LEFT_HOLD) reset_capture();
            edge = window == BEFORE_HOLD;
            window = IN_HOLD;
            bool deflected = stick_direction(rc->sticks.roll) || stick_direction(rc->sticks.pitch);
            // dt_us describes the interval spent at the PREVIOUS stick value.
            if (moving && move_us < MOVE_US) move_us += dt_us;
            if (!deflected) {
                if (move_us >= MOVE_US) {
                    window = AFTER_RELEASE;
                    edge = true;
                }
                move_us = 0;
            }
            moving = deflected;
        } else if (window != BEFORE_HOLD) {
            // No release: retain the last hover through the descent and landing.
            window = LEFT_HOLD;
            return false;
        }
        interval_us += dt_us;
        if (count && !edge && ++skipped < STRIDE) return false;
        if (window == AFTER_RELEASE && !edge) ++after_center;
#else
        // Attitude traces still freeze on the first centered hover.
        if (count == PID_TRACE_SAMPLES && after_center >= AFTER_CENTER) return false;
        interval_us += dt_us;
        bool edge = !triggered && rc->tracking_height;
        if (count && !edge && ++skipped < STRIDE) return false;
        if (rc->tracking_height) triggered = true;
        if (triggered) ++after_center;
#endif
        sample(&ring[head], p, gyro, drive, rc, mix_scale, interval_us);
        interval_us = skipped = 0;
        head = (head + 1) % PID_TRACE_SAMPLES;
        if (count < PID_TRACE_SAMPLES) ++count;
        return false;
    }
    if (was_armed) {
        was_armed = false;
        cursor = 0;
        passes = count ? REPEATS : 0;
    }
    // One 31-byte payload every 40 ms = 775 bytes/s on the 9600 8N1 bridge.
    if (rc->pressing || tick % 10u) return false;
    if (passes) {
        unsigned i = cursor / 2u;
        unsigned slot = (head + PID_TRACE_SAMPLES - count + i) % PID_TRACE_SAMPLES;
        encode(line, &ring[slot], session | i | (cursor & 1u ? HALF : 0u) |
               (i + 1u == count ? LAST : 0u));
        if (++cursor == 2u * count) {
            cursor = 0;
            --passes;
        }
    } else {
        if (!p->attitude_valid) return false;
        if (!preview_half) {
            sample(&preview, p, gyro, drive, rc, mix_scale, dt_us);
            unsigned n = tick / 20u;
            preview_id = LIVE | (n & 511u) | ((n >> 9) << 12);
        }
        encode(line, &preview, preview_id | (preview_half ? HALF : 0u));
        preview_half = !preview_half;
    }
    return true;
}
#endif
