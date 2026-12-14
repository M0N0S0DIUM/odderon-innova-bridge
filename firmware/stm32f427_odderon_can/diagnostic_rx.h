#ifndef DIAGNOSTIC_RX_H
#define DIAGNOSTIC_RX_H
#include "usb_cdc.h"
#include <diagnostic_contract.generated.h>

typedef struct { uint32_t tx, rx; uint8_t extended; } diag_route_t;
typedef enum { DIAG_RX_PENDING, DIAG_RX_TRANSFER, DIAG_RX_DONE } diag_rx_phase_t;
typedef struct {
    uint32_t id, expires;
    uint16_t length, received;
    uint8_t sequence, block, pending, status, phase, nrc;
    uint8_t data[DIAG_MAX_PAYLOAD];
} diag_rx_peer_t;

typedef struct {
    diag_rx_peer_t peer[DIAG_MAX_RESPONDERS];
    uint32_t initial_deadline, deadline;
    uint8_t used, overflow, extended;
} diag_rx_t;

void diag_rx_begin(diag_rx_t *state, uint8_t extended, uint32_t now, uint32_t p2_ms);
int diag_rx_wait(diag_rx_t *state, uint32_t now, int physical);
int diag_rx_on_frame(diag_rx_t *state, uint32_t id, uint8_t extended, const uint8_t *frame, uint8_t dlc,
                    uint32_t now, const uint8_t *request, uint8_t request_length);
diag_status_t diag_classify_dtcs(const uint8_t *data, uint16_t length, uint8_t service, uint8_t mask);
uint32_t diag_functional_tx(uint32_t reply, uint8_t extended);
uint32_t diag_route_fc(const diag_route_t *route, uint32_t reply, uint8_t extended);
#endif
