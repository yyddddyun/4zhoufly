#include "uart.h"
#include "config.h"
#include "usart.h"
#include <stddef.h>

/*
 * Interrupt-driven UART queues built on the CubeMX-generated HAL handles.
 * Telemetry is queued non-blockingly for both USART1 and USART3. USART1 can
 * additionally receive the 9-byte binary RC frames when RC_SOURCE_UART=1.
 */
#define TX_BUF_SIZE 256u
#define TX_BUF_MASK (TX_BUF_SIZE - 1u)
#define RX_BUF_SIZE 128u
#define RX_BUF_MASK (RX_BUF_SIZE - 1u)

typedef struct {
    UART_HandleTypeDef *huart;
    uint8_t buf[TX_BUF_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint8_t busy;
    uint8_t byte;
    IRQn_Type irq;
} UartTx;

static UartTx s_tx1 = {&huart1, {0u}, 0u, 0u, 0u, 0u, USART1_IRQn};
static UartTx s_tx3 = {&huart3, {0u}, 0u, 0u, 0u, 0u, USART3_IRQn};

static uint8_t s_rx1[RX_BUF_SIZE];
static volatile uint16_t s_rx1_head;
static volatile uint16_t s_rx1_tail;
static uint8_t s_rx1_byte;

static inline void memory_barrier(void)
{
    __asm volatile("" ::: "memory");
}

/* Called either with the UART IRQ masked (main) or from its own IRQ callback. */
static void tx_start_locked(UartTx *u)
{
    if (u->busy != 0u) {
        return;
    }
    uint16_t tail = u->tail;
    if (tail == u->head) {
        return;
    }

    u->byte = u->buf[tail & TX_BUF_MASK];
    if (HAL_UART_Transmit_IT(u->huart, &u->byte, 1u) == HAL_OK) {
        memory_barrier();
        u->tail = (uint16_t)(tail + 1u);
        u->busy = 1u;
    }
}

static void tx_kick(UartTx *u)
{
    HAL_NVIC_DisableIRQ(u->irq);
    tx_start_locked(u);
    HAL_NVIC_EnableIRQ(u->irq);
}

void uart_init(void)
{
    s_tx1.head = s_tx1.tail = 0u;
    s_tx1.busy = 0u;
    s_tx3.head = s_tx3.tail = 0u;
    s_tx3.busy = 0u;
    s_rx1_head = s_rx1_tail = 0u;
#if RC_SOURCE_UART
    /* The generated USART1_IRQHandler feeds the HAL UART state machine. */
    (void)HAL_UART_Receive_IT(&huart1, &s_rx1_byte, 1u);
#endif
}

static void tx_enqueue(UartTx *u, const uint8_t *data, uint32_t len)
{
    if (len == 0u) {
        return;
    }
    HAL_NVIC_DisableIRQ(u->irq);
    uint16_t head = u->head;
    uint16_t tail = u->tail;
    uint32_t used = (uint16_t)(head - tail);
    uint32_t free_space = TX_BUF_SIZE - used;
    if (len > free_space) {
        len = free_space;
    }
    for (uint32_t i = 0; i < len; i++) {
        u->buf[(uint16_t)(head + i) & TX_BUF_MASK] = data[i];
    }
    memory_barrier();
    u->head = (uint16_t)(head + len);
    tx_start_locked(u);
    HAL_NVIC_EnableIRQ(u->irq);
}

void uart_write_all(const uint8_t *data, uint32_t len)
{
    tx_enqueue(&s_tx1, data, len);
    tx_enqueue(&s_tx3, data, len);
}

void uart_puts_all(const char *s)
{
    uint32_t len = 0u;
    while (s[len] != '\0') {
        len++;
    }
    uart_write_all((const uint8_t *)s, len);
}

void uart_put_u32_all(uint32_t value)
{
    char tmp[10];
    uint32_t n = 0u;
    do {
        tmp[n++] = (char)('0' + (value % 10u));
        value /= 10u;
    } while (value != 0u);
    char out[10];
    for (uint32_t i = 0; i < n; i++) {
        out[i] = tmp[n - 1u - i];
    }
    uart_write_all((const uint8_t *)out, n);
}

void uart_put_i32_all(int32_t value)
{
    if (value < 0) {
        uart_write_all((const uint8_t *)"-", 1u);
        uint32_t mag = (uint32_t)(-(value + 1)) + 1u;
        uart_put_u32_all(mag);
    } else {
        uart_put_u32_all((uint32_t)value);
    }
}

void uart_service(void)
{
    tx_kick(&s_tx1);
    tx_kick(&s_tx3);
}

bool uart1_read_byte(uint8_t *out)
{
    uint16_t tail = s_rx1_tail;
    if (tail == s_rx1_head) {
        return false;
    }
    *out = s_rx1[tail & RX_BUF_MASK];
    memory_barrier();
    s_rx1_tail = (uint16_t)(tail + 1u);
    return true;
}

/* HAL callbacks: one-byte transfers let us reuse the ring buffers above. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    UartTx *u = NULL;
    if (huart == &huart1) {
        u = &s_tx1;
    } else if (huart == &huart3) {
        u = &s_tx3;
    }
    if (u != NULL) {
        u->busy = 0u;
        memory_barrier();
        tx_start_locked(u);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1) {
        return;
    }
    uint16_t head = s_rx1_head;
    uint16_t tail = s_rx1_tail;
    if ((uint16_t)(head - tail) < RX_BUF_SIZE) {
        s_rx1[head & RX_BUF_MASK] = s_rx1_byte;
        memory_barrier();
        s_rx1_head = (uint16_t)(head + 1u);
    }
    (void)HAL_UART_Receive_IT(&huart1, &s_rx1_byte, 1u);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        if (huart->RxState == HAL_UART_STATE_READY) {
            (void)HAL_UART_Receive_IT(huart, &s_rx1_byte, 1u);
        }
    }
}

