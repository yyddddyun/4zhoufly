#include "rf24.h"
#include "clock.h"
#include "main.h"
#include "telemetry.h"

/*
 * nRF24L01/+ connected to the CubeMX-configured GPIO pins:
 *   PB3=SCK, PB14=MISO, PB15=MOSI, PB8=CE, PB12=CSN
 * MX_GPIO_Init() sets the directions, pull-up on MISO, and initial levels.
 * SPI mode 0 is bit-banged here; PA8/IRQ is not needed because RX is polled.
 */
#define SPI_HALF_US 1u

#define REG_CONFIG      0x00u
#define REG_EN_AA       0x01u
#define REG_EN_RXADDR   0x02u
#define REG_SETUP_AW    0x03u
#define REG_SETUP_RETR  0x04u
#define REG_RF_CH       0x05u
#define REG_RF_SETUP    0x06u
#define REG_STATUS      0x07u
#define REG_OBSERVE_TX  0x08u
#define REG_RX_ADDR_P0  0x0Au
#define REG_RX_PW_P0    0x11u
#define REG_FIFO_STATUS 0x17u
#define REG_TX_ADDR     0x10u

#define CMD_R_RX_PAYLOAD 0x61u
#define CMD_FLUSH_TX     0xE1u
#define CMD_FLUSH_RX     0xE2u
#define CMD_NOP          0xFFu

static inline void line_high(GPIO_TypeDef *port, uint32_t mask)
{
    port->BSRR = mask;
}

static inline void line_low(GPIO_TypeDef *port, uint32_t mask)
{
    port->BSRR = mask << 16;
}

static inline bool line_read(GPIO_TypeDef *port, uint32_t mask)
{
    return (port->IDR & mask) != 0u;
}

static uint8_t spi_xfer(uint8_t out)
{
    uint8_t in = 0u;
    for (int bit = 7; bit >= 0; bit--) {
        if (out & (1u << bit)) {
            line_high(NRF_MOSI_GPIO_Port, NRF_MOSI_Pin);
        } else {
            line_low(NRF_MOSI_GPIO_Port, NRF_MOSI_Pin);
        }
        delay_us(SPI_HALF_US);
        line_high(NRF_SCK_GPIO_Port, NRF_SCK_Pin);
        delay_us(SPI_HALF_US);
        if (line_read(NRF_MISO_GPIO_Port, NRF_MISO_Pin)) {
            in |= (uint8_t)(1u << bit);
        }
        line_low(NRF_SCK_GPIO_Port, NRF_SCK_Pin);
        delay_us(SPI_HALF_US);
    }
    return in;
}

static void rf_read_buf(uint8_t reg, uint8_t *buf, uint32_t len)
{
    line_low(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    delay_us(SPI_HALF_US);
    (void)spi_xfer((uint8_t)(reg & 0x1Fu));
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = spi_xfer(CMD_NOP);
    }
    line_high(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    delay_us(SPI_HALF_US);
}

static void rf_write_buf(uint8_t reg, const uint8_t *buf, uint32_t len)
{
    line_low(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    delay_us(SPI_HALF_US);
    (void)spi_xfer((uint8_t)(0x20u | (reg & 0x1Fu)));
    for (uint32_t i = 0; i < len; i++) {
        (void)spi_xfer(buf[i]);
    }
    line_high(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    delay_us(SPI_HALF_US);
}

static uint8_t rf_read_reg(uint8_t reg)
{
    uint8_t v = 0u;
    rf_read_buf(reg, &v, 1u);
    return v;
}

static void rf_write_reg(uint8_t reg, uint8_t value)
{
    rf_write_buf(reg, &value, 1u);
}

static void rf_command(uint8_t cmd)
{
    line_low(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    delay_us(SPI_HALF_US);
    (void)spi_xfer(cmd);
    line_high(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    delay_us(SPI_HALF_US);
}

#if RF_TELEMETRY
/*
 * Half-duplex telemetry mode, matching the working flycontrolai AT-module
 * setup: channel 0, 2 Mbps, 0 dBm, 32-byte payload and Enhanced ShockBurst
 * auto-ACK. TX_ADDR is the module's local RX address (0x33x5), while
 * RX_ADDR_P0 keeps the reference module's target address. On this setup
 * MAX_RT can occur even when the remote receiver forwards the data.
 */
#define CMD_W_TX_PAYLOAD   0xA0u
#define RF_TLM_PAYLOAD     32u
#define RF_TLM_DATA_MAX    31u
#define RF_TLM_QUEUE_DEPTH 4u
#define RF_TLM_TX_ADDR     {0x33, 0x33, 0x33, 0x33, 0x33}
#define RF_TLM_RX_ADDR     {0x34, 0x43, 0x10, 0x10, 0x01}

static const uint8_t s_tlm_tx_addr[5] = RF_TLM_TX_ADDR;
static const uint8_t s_tlm_rx_addr[5] = RF_TLM_RX_ADDR;
static bool s_tlm_ready;
static bool s_tlm_busy;
static bool s_tlm_have_done;
static uint32_t s_tlm_started_us;
static uint32_t s_tlm_last_done_us;
static uint8_t s_tlm_queue[RF_TLM_QUEUE_DEPTH][RF_TLM_PAYLOAD];
static uint8_t s_tlm_q_head;
static uint8_t s_tlm_q_tail;

/*
 * Debug counters for bring-up, readable through ST-Link RAM:
 * [0] init ok, [1] TX started, [2] TX_DS, [3] MAX_RT, [4] timeouts,
 * [5] last OBSERVE_TX, [6] last STATUS, [7] queue drops.
 */
volatile uint32_t g_rf_tx_debug[8];

static void rf_write_payload(const uint8_t *buf, uint32_t len)
{
    line_low(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    delay_us(SPI_HALF_US);
    (void)spi_xfer(CMD_W_TX_PAYLOAD);
    for (uint32_t i = 0; i < len; i++) {
        (void)spi_xfer(buf[i]);
    }
    line_high(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    delay_us(SPI_HALF_US);
}

static void rf_tx_complete(bool ack, uint32_t status, uint32_t now_us)
{
    line_low(NRF_CE_GPIO_Port, NRF_CE_Pin);
    rf_command(CMD_FLUSH_TX);
    rf_write_reg(REG_STATUS, 0x70u);
    s_tlm_busy = false;
    g_rf_tx_debug[6] = status;
    g_rf_tx_debug[5] = rf_read_reg(REG_OBSERVE_TX);
    s_tlm_have_done = true;
    s_tlm_last_done_us = now_us;
    if (ack) {
        g_rf_tx_debug[2]++;
    } else {
        g_rf_tx_debug[3]++;
    }
    rf_write_reg(REG_CONFIG, 0x0Fu); /* return to PRX idle */
    line_high(NRF_CE_GPIO_Port, NRF_CE_Pin);
}

bool rf_tx_init(void)
{
    s_tlm_ready = false;
    s_tlm_busy = false;
    s_tlm_have_done = false;
    s_tlm_q_head = 0u;
    s_tlm_q_tail = 0u;
    for (uint32_t i = 0; i < 8u; i++) {
        g_rf_tx_debug[i] = 0u;
    }

    line_low(NRF_CE_GPIO_Port, NRF_CE_Pin);
    line_high(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
    line_low(NRF_SCK_GPIO_Port, NRF_SCK_Pin);
    line_low(NRF_MOSI_GPIO_Port, NRF_MOSI_Pin);
    delay_ms(20u);

    rf_write_reg(REG_CONFIG, 0x0Cu); /* CRC enabled, powered down */
    delay_ms(5u);
    rf_write_reg(REG_EN_AA, 0x01u); /* auto-ACK on pipe 0 */
    rf_write_reg(REG_EN_RXADDR, 0x01u);
    rf_write_reg(REG_SETUP_AW, 0x03u); /* 5-byte address */
    rf_write_reg(REG_SETUP_RETR, 0x1Au); /* 500 us, 10 retries */
    rf_write_reg(REG_RF_CH, 0u);        /* 2400 MHz */
    rf_write_reg(REG_RF_SETUP, 0x0Fu);  /* 2 Mbps, 0 dBm */
    rf_write_reg(REG_RX_PW_P0, RF_TLM_PAYLOAD);
    rf_write_buf(REG_RX_ADDR_P0, s_tlm_rx_addr, 5u);
    rf_write_buf(REG_TX_ADDR, s_tlm_tx_addr, 5u);
    rf_command(CMD_FLUSH_RX);
    rf_command(CMD_FLUSH_TX);
    rf_write_reg(REG_STATUS, 0x70u);
    rf_write_reg(REG_CONFIG, 0x0Fu); /* PRX idle, PWR_UP=1, CRC 2 bytes */
    delay_ms(5u);

    uint8_t tx_back[5] = {0u, 0u, 0u, 0u, 0u};
    uint8_t rx_back[5] = {0u, 0u, 0u, 0u, 0u};
    rf_read_buf(REG_TX_ADDR, tx_back, 5u);
    rf_read_buf(REG_RX_ADDR_P0, rx_back, 5u);
    uint8_t rf_setup = rf_read_reg(REG_RF_SETUP);
    bool ok = rf_read_reg(REG_CONFIG) == 0x0Fu &&
              rf_read_reg(REG_EN_AA) == 0x01u &&
              rf_read_reg(REG_EN_RXADDR) == 0x01u &&
              rf_read_reg(REG_SETUP_AW) == 0x03u &&
              rf_read_reg(REG_RF_CH) == 0u &&
              (rf_setup & 0x0Eu) == 0x0Eu &&
              rf_read_reg(REG_RX_PW_P0) == RF_TLM_PAYLOAD;
    for (uint32_t i = 0; i < 5u; i++) {
        if (tx_back[i] != s_tlm_tx_addr[i] || rx_back[i] != s_tlm_rx_addr[i]) {
            ok = false;
        }
    }
    s_tlm_ready = ok;
    g_rf_tx_debug[0] = ok ? 1u : 0u;
    if (ok) {
        line_high(NRF_CE_GPIO_Port, NRF_CE_Pin);
    }
    return ok;
}

void rf_tx_service(uint32_t now_us)
{
    if (!s_tlm_ready) {
        return;
    }
    if (s_tlm_busy) {
        uint8_t status = rf_read_reg(REG_STATUS);
        if ((status & 0x30u) != 0u) {
            rf_tx_complete((status & 0x20u) != 0u, status, now_us);
        } else if ((uint32_t)(now_us - s_tlm_started_us) >= 20000u) {
            g_rf_tx_debug[4]++;
            rf_tx_complete(false, status, now_us);
        }
        return;
    }

    if (s_tlm_q_tail == s_tlm_q_head) {
        return;
    }
    uint8_t frame_index = s_tlm_q_tail & (RF_TLM_QUEUE_DEPTH - 1u);
    /* Same sequence as the working flycontrolai driver: PRX -> PTX pulse -> payload -> CE high. */
    line_low(NRF_CE_GPIO_Port, NRF_CE_Pin);
    rf_write_reg(REG_CONFIG, 0x0Eu); /* PTX */
    line_high(NRF_CE_GPIO_Port, NRF_CE_Pin);
    delay_us(15u);
    line_low(NRF_CE_GPIO_Port, NRF_CE_Pin);
    rf_write_payload(s_tlm_queue[frame_index], RF_TLM_PAYLOAD);
    s_tlm_q_tail++;
    line_high(NRF_CE_GPIO_Port, NRF_CE_Pin);
    g_rf_tx_debug[1]++;
    s_tlm_started_us = now_us;
    s_tlm_busy = true;
}

_Static_assert(RC_PACKET_BYTES == RF_TLM_PAYLOAD, "RX and TX widths must match");

bool rf_bench_service(uint32_t now_us, uint8_t packet[RC_PACKET_BYTES])
{
    static bool tx_due;
    if (!s_tlm_ready) return false;
    if (!s_tlm_busy && !tx_due) {
        // Poll FIFO, not RX_DR: clearing IRQ after one read must not hide
        // queued packets. Budget just one 32-byte SPI transaction per tick.
        uint8_t fifo = rf_read_reg(REG_FIFO_STATUS);
        if (!(fifo & 1u)) {
            line_low(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
            delay_us(SPI_HALF_US);
            (void)spi_xfer(CMD_R_RX_PAYLOAD);
            for (unsigned i = 0; i < RC_PACKET_BYTES; ++i)
                packet[i] = spi_xfer(CMD_NOP);
            line_high(NRF_CSN_GPIO_Port, NRF_CSN_Pin);
            delay_us(SPI_HALF_US);
            rf_write_reg(REG_STATUS, 0x40u);
            tx_due = s_tlm_q_head != s_tlm_q_tail;
            return true;
        }
    }
    tx_due = false;
    rf_tx_service(now_us);
    return false;
}

bool rf_tx_link_ok(uint32_t now_us)
{
    return s_tlm_have_done && ((uint32_t)(now_us - s_tlm_last_done_us) < 1000000u);
}

/*
 * Same framing as the working flycontrolai wireless_printf():
 *   frame[0]    = chunk length (1..31)
 *   frame[1..]  = ASCII data bytes
 *   rest        = zero padding to 32 bytes
 * Lines longer than 31 characters are split into consecutive RF packets.
 */
static bool rf_tlm_enqueue(const uint8_t *data, uint32_t len)
{
    /* Reserve a whole line. A truncated CSV prefix would corrupt the next row. */
    uint8_t used = (uint8_t)(s_tlm_q_head - s_tlm_q_tail);
    if (len > (RF_TLM_QUEUE_DEPTH - used) * RF_TLM_DATA_MAX) {
        g_rf_tx_debug[7]++;
        return false;
    }
    uint32_t offset = 0u;
    while (offset < len) {
        uint8_t *frame = s_tlm_queue[s_tlm_q_head & (RF_TLM_QUEUE_DEPTH - 1u)];
        for (uint32_t i = 0; i < RF_TLM_PAYLOAD; i++) {
            frame[i] = 0u;
        }
        uint32_t remain = len - offset;
        uint8_t chunk = (remain > RF_TLM_DATA_MAX)
                            ? (uint8_t)RF_TLM_DATA_MAX
                            : (uint8_t)remain;
        frame[0] = chunk;
        for (uint32_t i = 0; i < chunk; i++) {
            frame[1u + i] = data[offset + i];
        }
        s_tlm_q_head++;
        offset += chunk;
    }
    return true;
}

void rf_tx_drop_queued(void)
{
    s_tlm_q_tail = s_tlm_q_head; // no SPI here; service finishes any in-flight packet
}

void rf_tx_send_trace(const uint8_t *line, uint32_t len)
{
    if (s_tlm_ready && len <= RF_TLM_DATA_MAX) (void)rf_tlm_enqueue(line, len);
}

void rf_tx_send_estimate(Quat q, float z, float vz)
{
    if (!s_tlm_ready) return;
    uint8_t line[ESTIMATE_LINE_CAPACITY];
    uint32_t len = telemetry_encode(line, q, z, vz);
    if (len) (void)rf_tlm_enqueue(line, len);
}
#endif
