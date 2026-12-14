#include "diagnostic_rx.h"

static int expired(uint32_t now, uint32_t until) {
    return now - until < 0x80000000U;
}

void diag_rx_begin(diag_rx_t *state, uint8_t extended, uint32_t now, uint32_t p2_ms) {
    state->used = 0;
    state->overflow = 0;
    state->extended = extended;
    state->initial_deadline = now + p2_ms;
    state->deadline = now + DIAG_DEADLINE_MS;
}

static void expire_peer(diag_rx_peer_t *peer, uint32_t now) {
    if (peer->phase == DIAG_RX_DONE || !expired(now, peer->expires)) return;
    peer->status = peer->phase == DIAG_RX_PENDING ? DIAG_RESPONSE_TIMEOUT : DIAG_COMMUNICATION_ERROR;
    peer->phase = DIAG_RX_DONE;
}

int diag_rx_wait(diag_rx_t *state, uint32_t now, int physical) {
    if (expired(now, state->deadline)) {
        for (uint8_t i = 0; i < state->used; i++) expire_peer(&state->peer[i], state->deadline + DIAG_DEADLINE_MS);
        return 0;
    }
    int awaiting = 0;
    for (uint8_t i = 0; i < state->used; i++) {
        expire_peer(&state->peer[i], now);
        if (state->peer[i].phase != DIAG_RX_DONE) awaiting = 1;
    }
    return awaiting || ((!physical || !state->used) && !expired(now, state->initial_deadline));
}

static int matches(const uint8_t *data, uint8_t length, const uint8_t *req, uint8_t req_len) {
    if (!length) return 0;
    if (data[0] == 0x7FU) return length >= 2U && data[1] == req[0];
    if (data[0] != req[0] + 0x40U) return 0;
    uint8_t echo = (req[0] == 0x19U) ? 2U : ((req[0] == 1U || req[0] == 2U || req[0] == 6U ||
                   req[0] == 9U || req[0] == 0x22U) ? req_len : 1U);
    if (length < echo || req_len < echo) return 0;
    for (uint8_t i = 1; i < echo; i++) if (data[i] != req[i]) return 0;
    return 1;
}

static diag_status_t classify_nrc(uint8_t nrc) {
    switch (nrc) {
    case 0x11: case 0x12:
        return DIAG_SERVICE_UNSUPPORTED;
    case 0x33: case 0x34: case 0x38: case 0x7E: case 0x7F:
        return DIAG_ACCESS_RESTRICTED;
    default:
        return DIAG_REQUEST_REJECTED;
    }
}

static void done(diag_rx_peer_t *peer, diag_status_t status) {
    peer->status = status;
    peer->phase = DIAG_RX_DONE;
}

int diag_rx_on_frame(diag_rx_t *state, uint32_t id, uint8_t extended, const uint8_t *frame, uint8_t dlc,
                    uint32_t now, const uint8_t *request, uint8_t request_length) {
    if (extended != state->extended || !dlc || dlc > 8U || expired(now, state->deadline)) return 0;
    uint8_t kind = frame[0] >> 4, low = frame[0] & 15U;
    uint8_t i = 0;
    while (i < state->used && state->peer[i].id != id) i++;
    diag_rx_peer_t *peer = &state->peer[i];
    if (i < state->used) {
        expire_peer(peer, now);
        if (peer->phase == DIAG_RX_DONE) return 0;
        if (kind == 2U && peer->phase == DIAG_RX_TRANSFER) {
            uint16_t left = peer->length - peer->received;
            uint8_t copy = left > 7U ? 7U : (uint8_t)left;
            if (dlc <= copy || low != peer->sequence) {
                done(peer, DIAG_COMMUNICATION_ERROR);
                return 0;
            }
            for (uint8_t byte = 1; byte <= copy; byte++) peer->data[peer->received++] = frame[byte];
            peer->sequence = (low + 1U) & 15U;
            peer->expires = now + DIAG_N_CR_MS;
            if (peer->received == peer->length) done(peer, DIAG_RESPONDED);
            else if (++peer->block == DIAG_BLOCK_SIZE) {
                peer->block = 0;
                return 1;
            }
            return 0;
        }
    } else if (expired(now, state->initial_deadline)) return 0;

    if (kind > 1U || dlc <= kind + 1U) return 0;
    const uint8_t *data = frame + kind + 1U;
    uint8_t available = dlc - kind - 1U;
    if (!matches(data, kind == 0U && low < available ? low : available, request, request_length)) return 0;
    if (i == state->used) {
        if (state->used == DIAG_MAX_RESPONDERS) {
            state->overflow = 1;
            return 0;
        }
        state->used++;
        peer->id = id;
        peer->pending = 0;
        peer->nrc = 0;
        peer->length = 0;
        peer->phase = DIAG_RX_PENDING;
    } else if (peer->phase == DIAG_RX_TRANSFER) {
        done(peer, DIAG_COMMUNICATION_ERROR);
        return 0;
    }

    if (kind == 0U) {
        if (!low || low > available || (data[0] == 0x7FU && low != 3U)) {
            done(peer, DIAG_COMMUNICATION_ERROR);
            return 0;
        }
        peer->length = low;
        for (uint8_t byte = 0; byte < low; byte++) peer->data[byte] = data[byte];
        if (data[0] != 0x7FU) done(peer, DIAG_RESPONDED);
        else if ((peer->nrc = data[2]) != 0x78U) done(peer, classify_nrc(data[2]));
        else if (++peer->pending > DIAG_MAX_PENDING) done(peer, DIAG_RESPONSE_TIMEOUT);
        else peer->expires = now + DIAG_P2_STAR_MS;
        return 0;
    }

    uint16_t length = ((uint16_t)low << 8) | frame[1];
    if (dlc != 8U || length < 8U || length > DIAG_MAX_PAYLOAD || data[0] == 0x7FU) {
        done(peer, DIAG_COMMUNICATION_ERROR);
        return 0;
    }
    peer->length = length;
    for (uint8_t byte = 0; byte < 6U; byte++) peer->data[byte] = data[byte];
    peer->phase = DIAG_RX_TRANSFER;
    peer->received = 6U;
    peer->sequence = 1U;
    peer->block = 0;
    peer->expires = now + DIAG_N_CR_MS;
    return 1;
}

diag_status_t diag_classify_dtcs(const uint8_t *data, uint16_t length, uint8_t service, uint8_t mask) {
    if (service == 0x19U) {
        if (length < 3U || (length - 3U) % 4U || data[0] != 0x59U || data[1] != 2U)
            return DIAG_COMMUNICATION_ERROR;
        mask &= data[2];
        if (!mask) return DIAG_SERVICE_UNSUPPORTED;
        for (uint16_t p = 3; p < length; p += 4U) {
            if (!(data[p + 3U] & mask) || !(data[p] | data[p + 1U] | data[p + 2U]))
                return DIAG_COMMUNICATION_ERROR;
        }
        return length > 3U ? DIAG_RESPONDED_DTCS_PRESENT : DIAG_RESPONDED_NO_DTCS;
    }
    if (length < 2U || data[0] != service + 0x40U || length != 2U + 2U * data[1])
        return DIAG_COMMUNICATION_ERROR;
    for (uint16_t p = 2; p < length; p += 2U) {
        if (!(data[p] | data[p + 1U])) return DIAG_COMMUNICATION_ERROR;
    }
    return data[1] ? DIAG_RESPONDED_DTCS_PRESENT : DIAG_RESPONDED_NO_DTCS;
}

uint32_t diag_functional_tx(uint32_t reply, uint8_t extended) {
    if (!extended) return reply >= 0x7E8U && reply <= 0x7EFU ? reply - 8U : 0;
    if ((reply & 0xFFFFFF00U) != 0x18DAF100U || (reply & 255U) == 0xF1U) return 0;
    return 0x18DA00F1U | ((reply & 255U) << 8);
}

uint32_t diag_route_fc(const diag_route_t *route, uint32_t reply, uint8_t extended) {
    if (extended != route->extended) return 0;
    if (route->tx == (extended ? 0x18DB33F1U : 0x7DFU)) return diag_functional_tx(reply, extended);
    return reply == route->rx ? route->tx : 0;
}
