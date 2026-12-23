#include "rc_uart.h"
#include "uart.h"

static uint8_t s_frame[PACKET_SIZE];
static uint8_t s_index;

bool rc_uart_poll(FC *fc, uint32_t now_us)
{
    bool got_valid = false;
    uint8_t b = 0u;

    /* Limit work per control tick; at 115200 baud a full frame takes ~0.8 ms. */
    for (uint32_t n = 0; n < 64u && uart1_read_byte(&b); n++) {
        if (s_index == 0u) {
            if (b == 0xA5u) {
                s_frame[0] = b;
                s_index = 1u;
            }
        } else if (s_index == 1u) {
            if (b == 0x51u) {
                s_frame[1] = b;
                s_index = 2u;
            } else if (b != 0xA5u) {
                s_index = 0u;
            }
        } else {
            s_frame[s_index++] = b;
            if (s_index == PACKET_SIZE) {
                if (receive(fc, s_frame, now_us)) {
                    got_valid = true;
                }
                s_index = 0u;
            }
        }
    }
    return got_valid;
}

