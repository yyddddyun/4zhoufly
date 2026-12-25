#include "vertical.h"

enum { REFERENCE_SAMPLES = 16 };
static const float baro_var = 0.25f * 0.25f; // m^2 at the original 16 Hz tuning
static const float baro_ref_hz = 50.f;      // fusion weight, NOT the sensor rate
static const float height_psd = 0.002f;     // nominal position process variance (m^2/s)
static const float extra_psd_max = 0.24f;   // only when pressure persistently disagrees
static const float residual_tau_s = .030f; // filter the gain decision, not z or vz
static const float residual_m = .20f;       // start increasing position variance
static const float baro_jump_m = .20f;      // soften an isolated jump inside the hard gate
static const float accel_psd = 0.024f;       // velocity process variance / s
static const float bias_psd = 0.0001f;       // bias random walk variance / s

void vertical_reset(Vertical *s)
{
    if (s) *s = (Vertical){0};
}

// Integer comparison also rejects NaN/Inf under ARMClang finite-only math.
static bool within(float x, float limit)
{
    union { float f; uint32_t bits; } a = {x}, b = {limit};
    return (a.bits & 0x7fffffffu) <= b.bits;
}

static bool pressure_ok(float pa)
{
    return within(pa, 110000.f) && pa >= 30000.f;
}

static void start_track(Vertical *s, float z, float variance)
{
    s->baro_z = s->z = z;
    s->vz = s->age = s->baro_residual = s->lateral = s->recenter = 0.f;
    s->zz = variance;
    s->zv = s->zb = s->vb = 0.f;
    s->vv = 0.25f;
    s->bb = 0.25f;
    s->confirmations = 0;
}

static void predict(Vertical *s, float t)
{
    float h = 0.5f*t*t;
    s->z += t*s->vz + h*s->az;
    s->vz += t*s->az;

    // P <- F P F' + Q, F = [1 t -h; 0 1 -t; 0 0 1]. Update in dependency
    // order, integrating white acceleration noise over the whole interval.
    float dv = s->vv - s->zb;
    float qv = accel_psd*t;
    // Fast motion alone does not make the inertial prediction unreliable.
    // Increase baro authority only for a sustained signed discrepancy.
    if (s->age > residual_tau_s) s->baro_residual = 0.f;
    float extra = 6.f*(s->baro_residual*s->baro_residual - residual_m*residual_m);
    if (extra < 0.f) extra = 0.f;
    if (extra > extra_psd_max) extra = extra_psd_max;
    s->zz += (height_psd + extra)*t + 2.f*t*s->zv
           + h*(2.f*dv - 2.f*t*s->vb + h*s->bb + (2.f/3.f)*qv);
    s->zv += t*dv + h*(t*s->bb - 3.f*s->vb + accel_psd);
    s->zb += t*s->vb - h*s->bb;
    s->vv += t*(t*s->bb - 2.f*s->vb) + qv;
    s->vb -= t*s->bb;
    s->bb += bias_psd*t;
}

// Require BOTH tilt (5..15 deg) and horizontal acceleration (0.10..0.25 g).
// A tilted stationary board or an upright climb must retain normal weighting.
static void update_lateral(Vertical *s, float cos_tilt, Vec a, float up_g, float dt)
{
    const float cos5 = .9961947f, cos15 = .9659258f;
    float target = 0.f;
    if (cos_tilt < cos5) {
        float xy2 = a.x*a.x + a.y*a.y + a.z*a.z - up_g*up_g;
        float tilt = (cos5 - cos_tilt) / (cos5 - cos15);
        float accel = (xy2 - .10f*.10f) / (.25f*.25f - .10f*.10f);
        target = tilt < accel ? tilt : accel;
        if (target < 0.f) target = 0.f;
        if (target > 1.f) target = 1.f;
    }
    // Full attack in 20 ms; restore over up to 160 ms as the airflow settles.
    float rise = s->lateral + dt*50.f, fall = s->lateral - dt*6.25f;
    s->lateral = target > rise ? rise : (target < fall ? fall : target);
}

static bool observe(Vertical *s, float pa)
{
    // Local cubic of 44330*(1-(p/p0)^0.190295), avoiding pow and retaining
    // pressure resolution close to the reference.
    float x = (s->p0 - pa) / s->p0;
    float z = 8435.8f*x*(1.f + x*(0.40485f + 0.24422f*x));
    float innovation = z - s->z;
    // Keep the physical spike gate separate from rate weighting below.
    float limit2 = 25.f*(s->zz + baro_var);
    if (limit2 > 16.f) limit2 = 16.f;
    bool gated = innovation*innovation > limit2;
    if (s->age > 2.f) {
        // Prediction has stopped. Do not reuse stale velocity or allow a
        // permanently closed gate if the vehicle moved while pressure was
        // missing. Require three nearby readings for a large displacement.
        if (gated) {
            if (!within(z - s->baro_z, 1.f + 5.f*s->age)) return false;
            if (!s->confirmations || s->age - s->candidate_age > 0.25f ||
                !within(z - s->candidate_z, 1.f)) {
                s->candidate_z = z;
                s->candidate_age = s->age;
                s->confirmations = 1;
                return false;
            }
            if (++s->confirmations < 3) return false;
        }
        start_track(s, z, baro_var);
        return true;
    }
    if (gated) return false;

    // At 50 Hz each pressure carries full weight, at 200 Hz about 0.25.
    // Use actual elapsed time including polling jitter; never give a single
    // sample more than full weight after a gap. Equivalent to R = R0/weight.
    float weight = s->age * baro_ref_hz;
    if (weight > 1.f) weight = 1.f;
    // A jump away from BOTH the prediction and the last accepted pressure
    // gets less weight. A repeated, consistent reading regains normal weight.
    // Use the same confidence for the covariance and the residual history.
    float jump = z - s->baro_z;
    float soft2 = baro_jump_m*baro_jump_m + s->zz;
    float confidence = 1.f;
    if (innovation*innovation > soft2 && jump*jump > soft2)
        confidence = soft2 / (innovation*innovation);
    float span = weight / baro_ref_hz; // don't count an outage as repeated evidence
    // Forward Euler only for the gain decision. A 20 ms sample contributes
    // 2/3 of the 30 ms window before spike downweighting. Keep gaps bounded.
    float alpha = span < residual_tau_s ? span / residual_tau_s : 1.f;
    // Airflow can shift several consecutive pressure samples. Inflate R up to
    // 8x and prevent the same disturbance from triggering the fast gain path.
    // Keep the physical innovation intact for the actual Kalman correction.
    float trust = 1.f / (1.f + 7.f*s->lateral);
    // The two cues can describe the same airflow. Never stack their penalties.
    float release_trust = 1.f - .875f*s->recenter;
    if (release_trust < trust) trust = release_trust;
    s->baro_residual += confidence * alpha * (trust*innovation - s->baro_residual);
    weight *= confidence * trust;
    float inv = 1.f/(baro_var + weight*s->zz);
    float gain = weight*inv;
    float keep = baro_var*inv;
    // H = [1 0 0]. Keep the old first row until the other entries are done.
    float kz = s->zz*gain, kv = s->zv*gain, kb = s->zb*gain;
    s->z += kz*innovation;
    s->vz += kv*innovation;
    s->bias += kb*innovation;
    s->vv -= kv*s->zv;
    s->vb -= kv*s->zb;
    s->bb -= kb*s->zb;
    s->zz *= keep;
    s->zv *= keep;
    s->zb *= keep;
    s->baro_z = z;
    s->age = 0.f;
    return true;
}

static bool sane(const Vertical *s)
{
    return within(s->z, 5000.f) && within(s->vz, 150.f) && within(s->bias, 5.f) &&
           within(s->zz, 1.e5f) && within(s->vv, 1.e5f) && within(s->bb, 100.f) &&
           within(s->zv, 1.e5f) && within(s->zb, 1.e4f) && within(s->vb, 1.e4f) &&
           s->zz >= 0.f && s->vv >= 0.f && s->bb >= 0.f &&
           within(s->age, 1.e4f) && s->age >= 0.f && within(s->baro_z, 5000.f) &&
           within(s->baro_residual, 4.f) && within(s->lateral, 1.f) && s->lateral >= 0.f &&
           within(s->recenter, 1.f) && s->recenter >= 0.f;
}

bool vertical_step(Vertical *s, const Attitude *att, Vec a, float dt,
                   bool fresh, float pa)
{
    if (!s || !within(dt, 0.1f) || dt <= 0.f) return false;
    if (!sane(s) || s->ref_count > REFERENCE_SAMPLES ||
        !within(s->ref_sum, 110000.f*REFERENCE_SAMPLES) ||
        (s->ref_count == REFERENCE_SAMPLES && !pressure_ok(s->p0))) {
        vertical_reset(s);
        return false;
    }
    if (s->age < 3600.f) s->age += dt;
    if (!att || !within(a.x, 16.f) || !within(a.y, 16.f) || !within(a.z, 16.f))
        return false;
    const float *r = att->R[2];
    if (!within(r[0], 1.001f) || !within(r[1], 1.001f) || !within(r[2], 1.001f) ||
        !within(r[0]*r[0] + r[1]*r[1] + r[2]*r[2] - 1.f, 0.01f)) return false;

    float up_g = r[0]*a.x + r[1]*a.y + r[2]*a.z;
    float measured = 9.80665f*(up_g - 1.f);
    s->az = measured - s->bias;
    if (fresh && !pressure_ok(pa)) {
        ++s->rejected;
        fresh = false;
    }
    if (s->ref_count < REFERENCE_SAMPLES) {
        if (!fresh) return false;
        s->ref_sum += pa;
        s->age = 0.f;
        if (++s->ref_count < REFERENCE_SAMPLES) return false;
        s->p0 = s->ref_sum / REFERENCE_SAMPLES;
        start_track(s, 0.f, baro_var / REFERENCE_SAMPLES);
        return true;
    }

    // Continue inertial prediction through brief dropouts, but do not let
    // an absent sensor cause unbounded integration. Preserve the datum.
    update_lateral(s, r[2], a, up_g, dt);
    if (s->age <= 2.f) predict(s, dt);
    if (fresh) {
        if (!observe(s, pa)) ++s->rejected;
        s->az = measured - s->bias;
    }
    if (!sane(s)) {
        vertical_reset(s);
        return false;
    }
    return s->age <= 0.500001f; // allow float rounding at exactly 125 x 4 ms
}
