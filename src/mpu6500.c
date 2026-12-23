#include "config.h"
#include "mpu6500.h"
#include "clock.h"
#include "i2c.h"

#define MPU_ADDR          0x68u
#define REG_SMPLRT_DIV    0x19u
#define REG_CONFIG        0x1Au
#define REG_GYRO_CONFIG   0x1Bu
#define REG_ACCEL_CONFIG  0x1Cu
#define REG_ACCEL_CFG2    0x1Du
#define REG_FIFO_EN       0x23u
#define REG_INT_PIN_CFG   0x37u
#define REG_INT_ENABLE    0x38u
#define REG_ACCEL_XOUT_H  0x3Bu
#define REG_USER_CTRL     0x6Au
#define REG_PWR_MGMT_1    0x6Bu
#define REG_PWR_MGMT_2    0x6Cu
#define REG_WHO_AM_I      0x75u

#define MPU_WHOAMI_VALUE  0x70u
#define ACCEL_LSB_PER_G   4096.0f  /* +/-8 g */
#define GYRO_LSB_PER_DPS  16.384f  /* +/-2000 deg/s */

#define CAL_SAMPLES       256u
#define CAL_PERIOD_US     LOOP_US
#define CAL_GYRO_SPAN_RAW  20      /* per axis, ~1.22 deg/s peak-to-peak */
#define CAL_ACCEL_SPAN_RAW 160     /* per axis, ~0.039 g peak-to-peak */
#define CAL_BIAS_DELTA_RAW 12.0f   /* three-axis distance, ~0.73 deg/s */
#define CAL_GRAVITY_MIN_G  0.94f
#define CAL_GRAVITY_MAX_G  1.06f

/* This board, sensor XYZ in raw counts. Average of two stationary runs:
 * (-33.65, 20.92, -15.19) and (-32.92, 20.84, -16.60).
 * A fixed acceptance reference, never updated by calibration retries. */
static const Vec gyro_ref_raw = {-33.285f, 20.88f, -15.895f};

static bool s_ready;
static Vec s_bias_raw;

static bool write_check(uint8_t reg, uint8_t value)
{
    uint8_t back = 0u;
    if (!i2c_write_reg(MPU_ADDR, reg, value)) {
        return false;
    }
    if (!i2c_read_regs(MPU_ADDR, reg, &back, 1u)) {
        return false;
    }
    return back == value;
}

static bool read_raw(int16_t accel[3], int16_t gyro[3])
{
    uint8_t b[14];
    if (!i2c_read_regs(MPU_ADDR, REG_ACCEL_XOUT_H, b, 14u)) {
        return false;
    }
    for (uint32_t i = 0; i < 3u; i++) {
        accel[i] = (int16_t)(((uint16_t)b[i * 2u] << 8) | b[i * 2u + 1u]);
        gyro[i] = (int16_t)(((uint16_t)b[8u + i * 2u] << 8) | b[9u + i * 2u]);
    }
    return true;
}

bool mpu6500_init(void)
{
    uint8_t who = 0u;
    s_ready = false;
    if (!i2c_read_regs(MPU_ADDR, REG_WHO_AM_I, &who, 1u) || who != MPU_WHOAMI_VALUE) {
        return false;
    }

    if (!i2c_write_reg(MPU_ADDR, REG_PWR_MGMT_1, 0x80u)) { /* device reset */
        return false;
    }
    delay_ms(100u);
    if (!write_check(REG_PWR_MGMT_1, 0x01u)) { /* wake, PLL from gyro X */
        return false;
    }
    delay_ms(20u);
    if (!write_check(REG_PWR_MGMT_2, 0x00u)) { /* accel + gyro on */
        return false;
    }
    if (!write_check(REG_USER_CTRL, 0x00u)) { /* FIFO/I2C master off */
        return false;
    }
    if (!write_check(REG_FIFO_EN, 0x00u)) {
        return false;
    }
    if (!write_check(REG_INT_ENABLE, 0x00u)) {
        return false;
    }
    if (!write_check(REG_INT_PIN_CFG, 0x00u)) {
        return false;
    }
    /* No divider: refresh at 1 kHz. The 250 Hz loop reads the latest frame. */
    if (!write_check(REG_SMPLRT_DIV, 0x00u)) {
        return false;
    }
    if (!write_check(REG_CONFIG, 0x01u)) { /* gyro DLPF: 184 Hz, 2.9 ms */
        return false;
    }
    if (!write_check(REG_GYRO_CONFIG, 0x18u)) { /* +/-2000 deg/s */
        return false;
    }
    if (!write_check(REG_ACCEL_CONFIG, 0x10u)) { /* +/-8 g */
        return false;
    }
    if (!write_check(REG_ACCEL_CFG2, 0x03u)) { /* accel DLPF: keep 41 Hz */
        return false;
    }
    delay_ms(60u);
    s_bias_raw = (Vec){0};
    s_ready = true;
    return true;
}

/* Remove only the measured offsets; retain gravity in any boot pose. */
static Vec accel_g(const int16_t a[3])
{
    return (Vec){
        (float)a[0] / ACCEL_LSB_PER_G - IMU_ACCEL_BIAS_X_G,
        (float)a[1] / ACCEL_LSB_PER_G - IMU_ACCEL_BIAS_Y_G,
        (float)a[2] / ACCEL_LSB_PER_G - IMU_ACCEL_BIAS_Z_G
    };
}

static float norm_sq(Vec v)
{
    return v.x * v.x + v.y * v.y + v.z * v.z;
}

typedef struct { int16_t min, max; } Range;

static bool within_span(Range *r, int16_t value, int32_t limit)
{
    if (value < r->min) r->min = value;
    if (value > r->max) r->max = value;
    return (int32_t)r->max - r->min <= limit;
}

bool mpu6500_calibrate(void)
{
    if (!s_ready) {
        return false;
    }
    int32_t sum[3] = {0};
    Range gyro[3], accel[3];
    for (uint32_t i = 0; i < 3u; i++) {
        gyro[i] = accel[i] = (Range){INT16_MAX, INT16_MIN};
    }

    delay_ms(100u); /* allow the filters to settle after configuration */
    for (uint32_t n = 0; n < CAL_SAMPLES; n++) {
        int16_t a[3], g[3];
        if (!read_raw(a, g)) {
            return false;
        }
        for (uint32_t i = 0; i < 3u; i++) {
            if (!within_span(&gyro[i], g[i], CAL_GYRO_SPAN_RAW) ||
                !within_span(&accel[i], a[i], CAL_ACCEL_SPAN_RAW)) {
                return false;
            }
            sum[i] += g[i];
        }
        float gravity_sq = norm_sq(accel_g(a));
        if (gravity_sq < CAL_GRAVITY_MIN_G * CAL_GRAVITY_MIN_G ||
            gravity_sq > CAL_GRAVITY_MAX_G * CAL_GRAVITY_MAX_G) {
            return false;
        }
        delay_us(CAL_PERIOD_US);
    }

    /* Steady rotation about gravity can pass both span checks. */
    Vec mean = {(float)sum[0] / CAL_SAMPLES, (float)sum[1] / CAL_SAMPLES,
                (float)sum[2] / CAL_SAMPLES};
    Vec delta = {mean.x - gyro_ref_raw.x, mean.y - gyro_ref_raw.y,
                 mean.z - gyro_ref_raw.z};
    if (norm_sq(delta) > CAL_BIAS_DELTA_RAW * CAL_BIAS_DELTA_RAW) {
        return false;
    }

    s_bias_raw = mean;
    return true;
}

Vec mpu6500_gyro_bias_dps(void)
{
    return (Vec){s_bias_raw.x / GYRO_LSB_PER_DPS,
                 s_bias_raw.y / GYRO_LSB_PER_DPS,
                 s_bias_raw.z / GYRO_LSB_PER_DPS};
}

bool mpu6500_read(Sample *out)
{
    int16_t a[3], g[3];
    if (!s_ready || !read_raw(a, g)) {
        return false;
    }

    Vec acc = accel_g(a);
    float gx = ((float)g[0] - s_bias_raw.x) / GYRO_LSB_PER_DPS;
    float gy = ((float)g[1] - s_bias_raw.y) / GYRO_LSB_PER_DPS;
    float gz = ((float)g[2] - s_bias_raw.z) / GYRO_LSB_PER_DPS;

    out->a.x = IMU_M00 * acc.x + IMU_M01 * acc.y + IMU_M02 * acc.z;
    out->a.y = IMU_M10 * acc.x + IMU_M11 * acc.y + IMU_M12 * acc.z;
    out->a.z = IMU_M20 * acc.x + IMU_M21 * acc.y + IMU_M22 * acc.z;
    out->g.x = IMU_M00 * gx + IMU_M01 * gy + IMU_M02 * gz;
    out->g.y = IMU_M10 * gx + IMU_M11 * gy + IMU_M12 * gz;
    out->g.z = IMU_M20 * gx + IMU_M21 * gy + IMU_M22 * gz;
    return true;
}

