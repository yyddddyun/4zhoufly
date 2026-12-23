#include "attitude.h"
#include <math.h>

// Left multiplicative error: q_true = Exp(dtheta_world) * q.
// Both attitudes integrate the same calibrated body rate on the right, so
// F = I. Gravity observes only world X,Y error; discard unobservable Z.
// With isotropic gyro and direction noise, P = p I2 stays isotropic to
// first order (including error reset). One Riccati update serves both axes.
static const float gyro_q = 1.0e-4f; // rad^2/s, includes residual gyro drift
static const float accel_r = 1.6e-3f; // unit direction variance at rest
static const float max_var = 4.e-4f;

// ARMClang's default FP mode may assume finite operands. Check binary32
// magnitudes as integers before arithmetic, rejecting NaNs and infinities.
static bool within(float x, float limit)
{
    union { float f; uint32_t bits; } value = {x}, bound = {limit};
    return (value.bits & 0x7fffffffu) <= bound.bits;
}

void attitude_reset(Attitude *s)
{
    if (s) {
        *s = (Attitude){.q.w = 1.f, .R = {{1,0,0}, {0,1,0}, {0,0,1}}};
    }
}

static Quat multiply(Quat a, Quat b)
{
    return (Quat){
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
    };
}

static Quat predict(Quat q, Vec rate, float dt)
{
    const float k = 0.00872664626f * dt; // deg/s to half-angle radians
    float x = rate.x*k, y = rate.y*k, z = rate.z*k;
    float h2 = x*x + y*y + z*z;
    // |half-angle| <= 0.64 rad under the input limits. No trig at 250 Hz.
    float c = 1.f - h2*(0.5f - h2*(1.f/24.f - h2/720.f));
    float sinc = 1.f - h2*(1.f/6.f - h2*(1.f/120.f - h2/5040.f));
    return multiply(q, (Quat){c, x*sinc, y*sinc, z*sinc});
}

static void rotation(float R[3][3], Quat q)
{
    float xx = q.x*q.x, yy = q.y*q.y, zz = q.z*q.z;
    float xy = q.x*q.y, xz = q.x*q.z, yz = q.y*q.z;
    float wx = q.w*q.x, wy = q.w*q.y, wz = q.w*q.z;
    R[0][0] = 1.f - 2.f*(yy+zz);
    R[0][1] = 2.f*(xy-wz);
    R[0][2] = 2.f*(xz+wy);
    R[1][0] = 2.f*(xy+wz);
    R[1][1] = 1.f - 2.f*(xx+zz);
    R[1][2] = 2.f*(yz-wx);
    R[2][0] = 2.f*(xz-wy);
    R[2][1] = 2.f*(yz+wx);
    R[2][2] = 1.f - 2.f*(xx+yy);
}

static Vec rotate(Quat q, Vec a)
{
    // a + 2 u x (u x a + w a), u = vector part of q.
    float x = q.y*a.z - q.z*a.y + q.w*a.x;
    float y = q.z*a.x - q.x*a.z + q.w*a.y;
    float z = q.x*a.y - q.y*a.x + q.w*a.z;
    return (Vec){a.x + 2.f*(q.y*z - q.z*y),
                 a.y + 2.f*(q.z*x - q.x*z),
                 a.z + 2.f*(q.x*y - q.y*x)};
}

bool attitude_step(Attitude *s, Sample imu, float dt_s)
{
    Vec a = imu.a, g = imu.g;
    if (!s || !within(dt_s, 0.020f) || dt_s <= 0.f ||
        !within(g.x, 2100.f) || !within(g.y, 2100.f) || !within(g.z, 2100.f) ||
        !within(a.x, 16.f) || !within(a.y, 16.f) || !within(a.z, 16.f)) {
        return false;
    }

    float p = s->tilt_var;
    if (!within(p, max_var) || p < 0.f) return false;
    float n2 = a.x*a.x + a.y*a.y + a.z*a.z;
    bool gravity = n2 >= 0.81f && n2 <= 1.21f;
    if (gravity) {
        float inv = 1.f / sqrtf(n2);
        a = (Vec){a.x*inv, a.y*inv, a.z*inv};
    }

    Quat q;
    bool initializing = p == 0.f;
    if (initializing) {
        if (!gravity) return false;
        // Align a to +Z. Near the antipode first flip around X to avoid
        // cancellation in 1+z. Initial heading is arbitrary in either case.
        q = a.z > -0.999f ? (Quat){1.f+a.z, a.y, -a.x, 0.f}
                          : (Quat){a.y, 1.f-a.z, 0.f, a.x};
        p = 1.e-4f;
    } else {
        q = s->q;
        if (!within(q.w, 1.001f) || !within(q.x, 1.001f) ||
            !within(q.y, 1.001f) || !within(q.z, 1.001f)) return false;
        q = predict(q, g, dt_s);
        p += gyro_q * dt_s;
        if (p > max_var) p = max_var; // bound reacquisition gain after outages
        if (gravity) {
            Vec m = rotate(q, a);
            // (R*a) x up = [m.y, -m.x, 0] ~ dtheta_xy, hence H = I2.
            // Gate direction too: lateral thrust can leave |a| close to 1.
            if (m.z > 0.97f) {
                float norm_err = n2 - 1.f;
                float dir_err = 200.f * (m.x*m.x + m.y*m.y);
                float r = accel_r * (1.f + 100.f*norm_err*norm_err + dir_err*dir_err);
                float gain = p / (p + r);
                p *= 1.f - gain;
                float half = 0.5f * gain;
                q = multiply((Quat){1.f, half*m.y, -half*m.x, 0.f}, q);
            }
        }
    }

    float q2 = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
    // Only alignment constructs a non-unit quaternion. Don't silently
    // normalize grossly damaged state into an apparently valid attitude.
    if (initializing) {
        if (!(q2 > 0.001f && q2 < 4.01f)) return false;
    } else if (!(q2 > 0.99f && q2 < 1.01f && p > 0.f)) {
        return false;
    }
    float inv = 1.f / sqrtf(q2);
    s->q = (Quat){q.w*inv, q.x*inv, q.y*inv, q.z*inv};
    rotation(s->R, s->q);
    s->tilt_var = p;
    return true;
}
