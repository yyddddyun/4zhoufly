#include "i2c.h"
#include "clock.h"
#include "main.h"

/*
 * Software I2C on the CubeMX-configured PB6 (SCL) / PB7 (SDA) open-drain
 * GPIOs. CubeMX MX_GPIO_Init() sets both lines high and the pin modes.
 * Share each 4 ms tick between IMU, pressure and radio. Each data bit
 * has two low phases and one high phase (<=333 kHz before overhead).
 * Keep the longer start/stop timing and clock stretching timeout.
 */
#define I2C_HALF_US 2u
#define I2C_BIT_PHASE_US 1u
#define I2C_STRETCH_TIMEOUT_US 100u

static inline void scl_high(void)
{
    I2C_SCL_GPIO_Port->BSRR = (uint32_t)I2C_SCL_Pin;
}

static inline void scl_low(void)
{
    I2C_SCL_GPIO_Port->BSRR = ((uint32_t)I2C_SCL_Pin) << 16;
}

static inline void sda_high(void)
{
    I2C_SDA_GPIO_Port->BSRR = (uint32_t)I2C_SDA_Pin;
}

static inline void sda_low(void)
{
    I2C_SDA_GPIO_Port->BSRR = ((uint32_t)I2C_SDA_Pin) << 16;
}

static inline bool sda_read(void)
{
    return (I2C_SDA_GPIO_Port->IDR & I2C_SDA_Pin) != 0u;
}

static inline bool scl_read(void)
{
    return (I2C_SCL_GPIO_Port->IDR & I2C_SCL_Pin) != 0u;
}

static bool scl_release_and_wait(void)
{
    scl_high();
    for (uint32_t i = 0; i < I2C_STRETCH_TIMEOUT_US; i++) {
        if (scl_read()) {
            return true;
        }
        delay_us(1u);
    }
    return false;
}

static void i2c_stop(void)
{
    sda_low();
    delay_us(I2C_HALF_US);
    if (scl_release_and_wait()) {
        delay_us(I2C_HALF_US);
        sda_high();
        delay_us(I2C_HALF_US);
    }
}

void i2c_init(void)
{
    /* CubeMX already configured the pins; release the bus and recover a slave. */
    scl_high();
    sda_high();
    delay_us(10u);

    if (!sda_read()) {
        for (uint32_t i = 0; i < 9u; i++) {
            scl_low();
            delay_us(I2C_HALF_US);
            scl_high();
            delay_us(I2C_HALF_US);
        }
        i2c_stop();
    }
}

static bool i2c_start(void)
{
    /* Release SDA while SCL is low (if repeated start), then release SCL. */
    sda_high();
    delay_us(I2C_HALF_US);
    if (!scl_release_and_wait()) {
        return false;
    }
    delay_us(I2C_HALF_US);
    if (!sda_read()) {
        return false;
    }
    sda_low();
    delay_us(I2C_HALF_US);
    scl_low();
    delay_us(I2C_HALF_US);
    return true;
}

static bool i2c_write_bit(bool bit)
{
    if (bit) {
        sda_high();
    } else {
        sda_low();
    }
    delay_us(I2C_BIT_PHASE_US);
    if (!scl_release_and_wait()) {
        return false;
    }
    delay_us(I2C_BIT_PHASE_US);
    scl_low();
    delay_us(I2C_BIT_PHASE_US);
    return true;
}

/* Returns 0/1 for the sampled data bit, or -1 on a bus timeout. */
static int i2c_read_bit(void)
{
    sda_high();
    delay_us(I2C_BIT_PHASE_US);
    if (!scl_release_and_wait()) {
        return -1;
    }
    delay_us(I2C_BIT_PHASE_US);
    int bit = sda_read() ? 1 : 0;
    scl_low();
    delay_us(I2C_BIT_PHASE_US);
    return bit;
}

static bool i2c_write_byte(uint8_t value)
{
    for (int i = 7; i >= 0; i--) {
        if (!i2c_write_bit((value & (1u << i)) != 0u)) {
            return false;
        }
    }
    int ack = i2c_read_bit();
    return ack == 0;
}

static bool i2c_read_byte(bool ack, uint8_t *value)
{
    uint8_t v = 0u;
    sda_high();
    for (int i = 0; i < 8; i++) {
        int bit = i2c_read_bit();
        if (bit < 0) {
            return false;
        }
        v = (uint8_t)((v << 1) | (uint8_t)bit);
    }
    /* ACK (drive SDA low) when more bytes follow; NACK on the final byte. */
    if (!i2c_write_bit(!ack)) {
        return false;
    }
    *value = v;
    return true;
}

bool i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *out, uint8_t len)
{
    bool ok = false;
    if (len == 0u || !i2c_start()) {
        return false;
    }
    ok = i2c_write_byte((uint8_t)(addr7 << 1));
    if (ok) {
        ok = i2c_write_byte(reg);
    }
    if (ok) {
        ok = i2c_start(); /* repeated start */
    }
    if (ok) {
        ok = i2c_write_byte((uint8_t)((addr7 << 1) | 1u));
    }
    for (uint8_t i = 0; ok && i < len; i++) {
        ok = i2c_read_byte(i + 1u < len, &out[i]);
    }
    i2c_stop();
    return ok;
}

bool i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t value)
{
    bool ok = false;
    if (!i2c_start()) {
        return false;
    }
    ok = i2c_write_byte((uint8_t)(addr7 << 1));
    if (ok) {
        ok = i2c_write_byte(reg);
    }
    if (ok) {
        ok = i2c_write_byte(value);
    }
    i2c_stop();
    return ok;
}

