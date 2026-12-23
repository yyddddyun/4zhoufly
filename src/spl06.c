#include "spl06.h"
#include "clock.h"
#include "i2c.h"

#define REG_DATA       0x00u
#define REG_PRS_CFG    0x06u
#define REG_TMP_CFG    0x07u
#define REG_MEAS_CFG   0x08u
#define REG_CFG        0x09u
#define REG_RESET      0x0Cu
#define REG_ID         0x0Du
#define REG_COEF       0x10u

#define SPA06_ID       0x11u
#define SPL06_ID       0x10u
#define BOOT_READY     0xC0u  /* COEF_RDY | SENSOR_RDY */
#define PRS_READY      0x10u
#define TMP_READY      0x20u
#define MODE_MASK      0x07u
#define CONTINUOUS_PT  0x07u

/* Pair each pressure rate with its oversampling scale. All presets use
 * <= 8x, so P_SHIFT stays clear. Temperature remains 16 Hz, 1x.
 * At 50 Hz, 50 * 14.8 + 16 * 3.6 = 797.6 ms of conversion time per second. */
#if SPA_PRESSURE_HZ == 50
#define SPA_PRS_CFG    0xD3u  /* 50 Hz, 8x */
#define SPA_INV_KP     (1.0f / 7864320.0f)
#elif SPA_PRESSURE_HZ == 100
#define SPA_PRS_CFG    0xE2u  /* 100 Hz, 4x */
#define SPA_INV_KP     (1.0f / 3670016.0f)
#elif SPA_PRESSURE_HZ == 200
#define SPA_PRS_CFG    0xF0u  /* 200 Hz, 1x */
#define SPA_INV_KP     (1.0f / 524288.0f)
#else
#error "SPA_PRESSURE_HZ must be 50, 100 or 200"
#endif
#define SPL_PRS_CFG    0x70u  /* 128 Hz, 1x */
#define TMP_CFG        0x40u
#define SPL_TMP_EXT    0x80u
#define INV_K_1X       (1.0f / 524288.0f)
#define TMP_MAX_US     250000u

static uint8_t s_addr, s_id;
static bool s_temp_valid;
static uint32_t s_temp_at;
static float s_temp_scaled;
static struct {
    float half_c0, c1;
    float c00, c10, c01, c11, c20, c21, c30, c31, c40;
} s_cal;

static int32_t be16(const uint8_t *b)
{
    return (b[0] << 8) | b[1];
}

static int32_t be24(const uint8_t *b)
{
    return (be16(b) << 8) | b[2];
}

/* Input is an unsigned field of at most 24 bits. */
static int32_t sign_extend(int32_t value, unsigned bits)
{
    int32_t sign = 1 << (bits - 1u);
    return (value ^ sign) - sign;
}

static bool blank(const uint8_t *b, unsigned len)
{
    if (b[0] != 0u && b[0] != 0xFFu) {
        return false;
    }
    for (unsigned i = 1; i < len; ++i) {
        if (b[i] != b[0]) {
            return false;
        }
    }
    return true;
}

static bool read_calibration(uint8_t addr, uint8_t id)
{
    uint8_t b[21] = {0};
    uint8_t len = id == SPA06_ID ? 21u : 18u;
    if (!i2c_read_regs(addr, REG_COEF, b, len) || blank(b, 18)) {
        return false;
    }
    /* Unpack once at boot, including the two shared nibble boundaries. */
    s_cal.half_c0 = 0.5f * (float)sign_extend(be16(b) >> 4, 12);
    s_cal.c1  = (float)sign_extend(be16(b + 1) & 0xFFF, 12);
    s_cal.c00 = (float)sign_extend(be24(b + 3) >> 4, 20);
    s_cal.c10 = (float)sign_extend(be24(b + 5) & 0xFFFFF, 20);
    s_cal.c01 = (float)sign_extend(be16(b + 8), 16);
    s_cal.c11 = (float)sign_extend(be16(b + 10), 16);
    s_cal.c20 = (float)sign_extend(be16(b + 12), 16);
    s_cal.c21 = (float)sign_extend(be16(b + 14), 16);
    s_cal.c30 = (float)sign_extend(be16(b + 16), 16);
    // SPA06-003: two additional signed 12-bit coefficients. The zero
    // initialized tail reduces the same polynomial to SPL06 for ID 0x10.
    s_cal.c31 = (float)sign_extend(be16(b + 18) >> 4, 12);
    s_cal.c40 = (float)sign_extend(be16(b + 19) & 0xFFF, 12);
    return true;
}

static bool reset_and_wait(uint8_t addr)
{
    if (!i2c_write_reg(addr, REG_RESET, 0x09u)) {
        return false;
    }
    for (unsigned i = 0; i < 5u; ++i) {
        uint8_t status;
        delay_ms(10u);
        if (i2c_read_regs(addr, REG_MEAS_CFG, &status, 1u) &&
            (status & BOOT_READY) == BOOT_READY && status != 0xFFu) {
            return true;
        }
    }
    return false;
}

static bool running(uint8_t status)
{
    return status != 0xFFu &&
           (status & (BOOT_READY | MODE_MASK)) == (BOOT_READY | CONTINUOUS_PT);
}

static bool configure(uint8_t addr, uint8_t id)
{
    uint8_t prs_cfg = id == SPA06_ID ? SPA_PRS_CFG : SPL_PRS_CFG;
    uint8_t tmp_cfg = id == SPA06_ID ? TMP_CFG : (TMP_CFG | SPL_TMP_EXT);
    uint8_t cfg[4];
    if (!i2c_write_reg(addr, REG_PRS_CFG, prs_cfg) ||
        !i2c_write_reg(addr, REG_TMP_CFG, tmp_cfg) ||
        !i2c_write_reg(addr, REG_CFG, 0u) ||
        !i2c_write_reg(addr, REG_MEAS_CFG, CONTINUOUS_PT) ||
        !i2c_read_regs(addr, REG_PRS_CFG, cfg, sizeof(cfg))) {
        return false;
    }
    return cfg[0] == prs_cfg && cfg[1] == tmp_cfg &&
           running(cfg[2]) && cfg[3] == 0u;
}

bool spl06_init(void)
{
    s_addr = s_id = 0u;
    s_temp_valid = false;
    /* flycontrolai's 0xEC is the write byte for 7-bit address 0x76. */
    for (uint8_t addr = 0x76u; addr <= 0x77u; ++addr) {
        uint8_t id;
        if (i2c_read_regs(addr, REG_ID, &id, 1u) && (id == SPL06_ID || id == SPA06_ID) &&
            reset_and_wait(addr) && read_calibration(addr, id) && configure(addr, id)) {
            s_addr = addr;
            s_id = id;
            return true;
        }
    }
    return false;
}

int spl06_poll(float *pressure_pa, float *temp_c)
{
    uint8_t status, b[6];
    if (!s_addr || !pressure_pa || !temp_c) return -1;
    if (!i2c_read_regs(s_addr, REG_MEAS_CFG, &status, 1u) || !running(status)) {
        s_temp_valid = false;
        return -1;
    }
    /* A temperature-only result stays latched until the next pressure.
     * Read just P between T updates so a newly arriving T is not cleared. */
    uint32_t now = time_cycles();
    if (s_temp_valid && now - s_temp_at >= TMP_MAX_US * time_cycles_per_us())
        s_temp_valid = false;
    bool new_temp = (status & TMP_READY) != 0u;
    if (!(status & PRS_READY) || (!new_temp && !s_temp_valid)) return 0;
    if (!i2c_read_regs(s_addr, REG_DATA, b, new_temp ? 6u : 3u)) {
        return -1;
    }
    if (new_temp) {
        s_temp_valid = false;
        if (blank(b, sizeof(b))) return -1;
        s_temp_scaled = (float)sign_extend(be24(b + 3), 24) * INV_K_1X;
        s_temp_at = now;
    }
    float inv_kp = s_id == SPA06_ID ? SPA_INV_KP : INV_K_1X;
    float p = (float)sign_extend(be24(b), 24) * inv_kp;
    float t = s_temp_scaled;
    float temp = s_cal.half_c0 + s_cal.c1 * t;
    if (!(temp >= -40.0f && temp <= 85.0f)) return -1;
    s_temp_valid = true;
    /* Compensation uses scaled raw temperature, not degrees Celsius. */
    float press = s_cal.c00 + p * (s_cal.c10 + p * (s_cal.c20 + p * (s_cal.c30 + p * s_cal.c40)))
                + t * (s_cal.c01 + p * (s_cal.c11 + p * (s_cal.c21 + p * s_cal.c31)));
    if (!(press >= 30000.0f && press <= 110000.0f)) {
        return -1;
    }
    *pressure_pa = press;
    *temp_c = temp;
    return 1;
}

uint8_t spl06_id(void)
{
    return s_id;
}

uint8_t spl06_address(void)
{
    return s_addr;
}
