#pragma once
#include "config.h"
#include "attitude.h"
#include "rc_packet.h"

// Half-duplex radio: at most one payload transfer per service call.
bool rf_tx_init(void);
bool rf_bench_service(uint32_t now_us, uint8_t packet[RC_PACKET_BYTES]);
void rf_tx_send_estimate(Quat q, float z, float vz);
void rf_tx_send_trace(const uint8_t *line, uint32_t len);
void rf_tx_drop_queued(void);
void rf_tx_service(uint32_t now_us);
bool rf_tx_link_ok(uint32_t now_us);
