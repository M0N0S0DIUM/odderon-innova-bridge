"""Compile and execute the production embedded ISO-TP and DTC core on a native host."""
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware/stm32f427_odderon_can"


def test_standalone_transport_and_dtc_contract(tmp_path):
    header = tmp_path / "diagnostic_contract.generated.h"
    subprocess.run([sys.executable, str(ROOT / "tools/generate_diagnostic_contract.py"),
                    "--output", str(header)], check=True)
    harness = tmp_path / "receiver.c"
    harness.write_text(r'''
#include <assert.h>
#include "diagnostic_rx.h"

static diag_rx_t rx;
static const uint8_t request[] = {0x19, 2, 255};
static int feed(uint32_t id, uint32_t now, const uint8_t *frame, uint8_t size) {
    return diag_rx_on_frame(&rx, id, 0, frame, size, now, request, sizeof(request));
}

int main(void) {
    uint8_t pending[] = {3, 0x7F, 0x19, 0x78};
    uint8_t unsupported[] = {3, 0x7F, 0x19, 0x12};
    uint8_t restricted[] = {3, 0x7F, 0x19, 0x33};
    uint8_t rejected[] = {3, 0x7F, 0x19, 0x22};
    uint8_t first[] = {0x10, 0x0B, 0x59, 2, 0x2B, 0x80, 1, 0x13};
    uint8_t final[] = {0x21, 0x29, 0x80, 2, 1, 0x20};
    uint8_t empty[] = {3, 0x59, 2, 255};
    uint8_t invalid_echo[] = {3, 0x59, 0x0A, 255};

    const diag_route_t srs_route = {0x741, 0x749, 0};
    assert(diag_route_fc(&srs_route, 0x749, 0) == 0x741);
    assert(diag_route_fc(&srs_route, 0x74A, 0) == 0);
    assert(diag_route_fc(&srs_route, 0x749, 1) == 0);
    assert(diag_functional_tx(0x749, 0) == 0);
    assert(diag_functional_tx(0x7E8, 0) == 0x7E0);
    assert(diag_functional_tx(0x18DAF110U, 1) == 0x18DA10F1U);
    assert(diag_functional_tx(0x18DAA110U, 1) == 0);
    diag_rx_begin(&rx, 0, 0, DIAG_P2_MS);
    assert(!feed(0x749, 20, invalid_echo, sizeof(invalid_echo)) && rx.used == 0);
    assert(!diag_rx_on_frame(&rx, 0x749, 1, pending, sizeof(pending), 21, request, 3));
    assert(rx.used == 0);
    assert(!feed(0x749, 40, pending, sizeof(pending)));
    assert(feed(0x74A, 70, first, sizeof(first)));
    assert(!feed(0x74B, 80, unsupported, sizeof(unsupported)));
    assert(!feed(0x74C, 90, restricted, sizeof(restricted)));
    assert(!feed(0x74D, 91, rejected, sizeof(rejected)));
    assert(!feed(0x74A, 100, final, 3));  /* DLC too short */
    assert(diag_rx_wait(&rx, 600, 0));    /* Only 0x749 is waiting for P2* */
    assert(feed(0x749, 650, first, sizeof(first)));
    assert(!feed(0x749, 800, final, sizeof(final)));
    assert(!diag_rx_wait(&rx, 801, 0));
    assert(rx.peer[0].status == DIAG_RESPONDED && rx.peer[0].received == 11);
    const uint8_t *p = rx.peer[0].data;
    assert(p[3] == 0x80 && p[4] == 1 && p[5] == 0x13 && p[10] == 0x20);
    assert(diag_classify_dtcs(p, 11, 0x19, 255) == DIAG_RESPONDED_DTCS_PRESENT);
    assert(diag_classify_dtcs(p, 11, 0x19, 0x8F) == DIAG_COMMUNICATION_ERROR);
    assert(rx.peer[1].status == DIAG_COMMUNICATION_ERROR);
    assert(rx.peer[2].status == DIAG_SERVICE_UNSUPPORTED);
    assert(rx.peer[3].status == DIAG_ACCESS_RESTRICTED);
    assert(rx.peer[4].status == DIAG_REQUEST_REJECTED);
    assert(diag_classify_dtcs(empty + 1, 3, 0x19, 255) == DIAG_RESPONDED_NO_DTCS);
    assert(diag_classify_dtcs(unsupported + 1, 3, 0x19, 255) == DIAG_COMMUNICATION_ERROR);

    diag_rx_begin(&rx, 0, 0, DIAG_P2_MS);
    assert(!feed(0x749, 40, pending, sizeof(pending)));
    assert(!diag_rx_wait(&rx, 40 + DIAG_P2_STAR_MS, 1));
    assert(rx.peer[0].status == DIAG_RESPONSE_TIMEOUT);

    uint8_t oversized[] = {0x12, 0x01, 0x59, 2, 255, 0x80, 1, 0x13};
    diag_rx_begin(&rx, 0, 0, DIAG_P2_MS);
    assert(!feed(0x749, 40, oversized, sizeof(oversized)));
    assert(rx.peer[0].status == DIAG_COMMUNICATION_ERROR);

    uint8_t long_first[] = {0x10, 126, 0x59, 2, 255, 1, 1, 1};
    uint8_t cf[] = {0, 1, 2, 3, 4, 5, 6, 7};
    diag_rx_begin(&rx, 0, 0, DIAG_P2_MS);
    assert(feed(0x749, 20, long_first, sizeof(long_first)));
    uint8_t blocks = 0;
    for (uint8_t i = 1; i <= 18; i++) {
        cf[0] = 0x20U | (i & 15U);
        blocks += feed(0x749, 20 + 6 * i, cf, sizeof(cf));
    }
    assert(rx.peer[0].length == 126 && rx.peer[0].received == 126);
    assert(blocks == 2 && rx.peer[0].status == DIAG_RESPONDED);
    return 0;
}
''')
    executable = tmp_path / "receiver"
    subprocess.run([shutil.which("cc"), "-std=c99", "-Wall", "-Wextra", "-Werror",
                    "-I", str(tmp_path), "-I", str(FIRMWARE), str(harness),
                    str(FIRMWARE / "diagnostic_rx.c"), "-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
