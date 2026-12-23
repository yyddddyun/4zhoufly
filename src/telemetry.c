#include "telemetry.h"

static bool in_range(float value, float bound)
{
    union { float f; uint32_t bits; } x = {value}, max = {bound};
    return (x.bits & 0x7fffffffu) <= max.bits;
}

// FireWater ASCII: qw,qx,qy,qz,z_m,vz_mps. The accepted ranges below
// bound each row to 4*8 + 9 + 8 + 5 commas + CRLF = 56 bytes.
uint32_t telemetry_encode(uint8_t line[ESTIMATE_LINE_CAPACITY], Quat q, float z, float vz)
{
    const float values[] = {q.w, q.x, q.y, q.z, z, vz};
    if (!line || !in_range(z, 5000.f) || !in_range(vz, 150.f)) return 0;
    uint32_t n = 0;
    for (unsigned i = 0; i < 6; ++i) {
        if (i < 4 && !in_range(values[i], 1.001f)) return 0;
        if (i) line[n++] = ',';
        uint32_t scale = i < 4 ? 100000u : 1000u;
        float v = values[i];
        uint32_t mag = (uint32_t)((v < 0.f ? -v : v) * (float)scale + .5f);
        if (v < 0.f && mag) line[n++] = '-';
        uint32_t divisor = scale;
        while (mag / divisor >= 10u) divisor *= 10u;
        for (; divisor; divisor /= 10u) {
            line[n++] = (uint8_t)('0' + mag / divisor);
            mag %= divisor;
            if (divisor == scale) line[n++] = '.';
        }
    }
    line[n++] = '\r';
    line[n++] = '\n';
    return n;
}
