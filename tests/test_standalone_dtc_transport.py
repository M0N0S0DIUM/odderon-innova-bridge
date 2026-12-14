"""Execute the firmware receiver against a deterministic mock CAN FIFO."""
from pathlib import Path
import shutil
import subprocess

from test_diagnostic_hold import function

ROOT = Path(__file__).resolve().parents[1]


def test_standalone_interleaves_responses_and_rejects_truncation(tmp_path):
    firmware = ROOT / "firmware/stm32f427_odderon_can"
    source = (firmware / "main.c").read_text()
    typedef_start = source.index("typedef struct {", source.index("static uint32_t isotp_fc_id_for_reply"))
    typedef_end = source.index("} obd_resp_t;", typedef_start) + len("} obd_resp_t;")
    harness = r'''
#include <assert.h>
#include <stdint.h>
#include "lcd.h"
static dtc_state_t g_dtcs;
static int g_diagnostic_hold;
static uint32_t g_ms, g_tx_frames, g_rx_frames, CAN1_RF0R;
static uint32_t CAN1_RI0R, CAN1_RDT0R, CAN1_RDL0R, CAN1_RDH0R;
static struct { uint32_t IDR; } gpio = { 1 };
#define GPIOG (&gpio)
static int is_std_diag_can_id(uint32_t id, int ext) { return id && ext; }
static int is_allowed_readonly_payload(const uint8_t *p, uint8_t n) { return p && n; }
static int is_pro_write_active(void) { return 0; }
static void snoop_obd_mode01(uint32_t id, int ext, uint8_t dlc, const uint8_t *d) {
    (void)id; (void)ext; (void)dlc; (void)d;
}
static int can1_tx_raw(uint32_t id, int ext, uint8_t dlc, const uint8_t *d) {
    assert(ext && dlc == 8U);
    if (d[0] == 0x30U) assert(id == 0x18DA10F1U || id == 0x18DA11F1U);
    else assert(id == 0x18DB33F1U && d[1] == 0x03U);
    return 1;
}

void usb_cdc_poll(void) {
    g_ms++;
    CAN1_RF0R = 1U;
    CAN1_RDT0R = 8U;
    CAN1_RDH0R = 0x02030103U;
    switch (g_ms) {
    case 1:
        CAN1_RI0R = (0x18DAF110U << 3) | 4U;
        CAN1_RDL0R = 0x03430810U;
        break;
    case 2:
        CAN1_RI0R = (0x18DAF111U << 3) | 4U;
        CAN1_RDL0R = 0x03430810U;
        break;
    case 3:
        CAN1_RI0R = (0x18DAF110U << 3) | 4U;
        CAN1_RDL0R = 0x00030321U;
        CAN1_RDT0R = 3U;
        break;
    case 4:
        CAN1_RI0R = (0x18DAF111U << 3) | 4U;
        CAN1_RDL0R = 0x00040321U;
        CAN1_RDT0R = 2U;  /* Final record would be fabricated if DLC were ignored. */
        break;
    case 5:
        CAN1_RI0R = (0x18DAA110U << 3) | 4U; /* Wrong tester address. */
        CAN1_RDL0R = 0x00004302U;
        break;
    default:
        CAN1_RF0R = 0U;
        break;
    }
}
''' + source[typedef_start:typedef_end] + "\n" + "\n".join(
        function(source, name) for name in ("is_allowed_pro_payload", "isotp_fc_id_for_reply", "obd_query_id_sync")
    ) + r'''
int main(void) {
    g_dtcs.scanning = 1;
    const uint8_t request = 3;
    obd_resp_t out[4];
    int n = obd_query_id_sync(0x18DB33F1U, 1, &request, 1, out, 4, 20);
    assert(n == 1);
    assert(g_tx_frames == 3 && g_rx_frames == 5);
    assert(out[0].ecu_id == 0x18DAF110U);
    assert(out[0].len == 8 && out[0].payload[7] == 3);
    return 0;
}
'''
    source_path = tmp_path / "receiver.c"
    source_path.write_text(harness)
    executable = tmp_path / "receiver"
    subprocess.run([shutil.which("cc"), "-std=c99", "-Wall", "-Wextra", "-Werror",
                    "-I", str(firmware), str(source_path), "-o", str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
