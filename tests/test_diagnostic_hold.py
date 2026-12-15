"""Execute actual firmware guard functions against native fake registers; no device I/O."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def function(source, name):
    start = source.rfind('static ', 0, source.index(name+'('))
    brace = source.index('{', start)
    depth = 1
    end = brace+1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


class DiagnosticHoldTests(unittest.TestCase):
    def test_actual_firmware_guards_link_loss_and_all_transmit_paths(self):
        compiler = shutil.which('cc')
        self.assertIsNotNone(compiler, 'native C compiler required')
        source = (ROOT/'firmware/stm32f427_odderon_can/main.c').read_text()
        names = ('is_pro_write_active', 'can1_close', 'is_std_diag_can_id',
                 'is_allowed_readonly_payload', 'is_allowed_readonly_obd_tx',
                 'can1_tx_raw', 'enter_diagnostic_hold', 'diagnostic_hold_blocks_standalone')
        harness = '''
#include <stdint.h>
#include <assert.h>
static int g_diagnostic_hold, g_diagnostic_usb_tx, g_auto_obd, g_host_control, g_can_open;
static uint32_t g_ms, CAN1_TSR, CAN1_MCR, CAN1_MSR, CAN1_ESR, CAN1_BTR, CAN1_TDT0R, CAN1_TDL0R, CAN1_TDH0R, CAN1_TI0R;
static struct {int pro_unlocked; uint32_t pro_expire_ms;} g_svc;
static int configured=1, wireless=1;
static int usb_cdc_is_configured(void) {return configured;}
static void esp32_set_enabled(int on,uint32_t now) {(void)now; wireless=on;}
'''+ '\n'.join(function(source, name) for name in names)+'''
int main(void) {
    uint8_t request[8]={2,1,0x5B,0x55,0x55,0x55,0x55,0x55};
    assert(!diagnostic_hold_blocks_standalone());
    g_can_open=2; g_auto_obd=1; g_svc.pro_unlocked=1; g_svc.pro_expire_ms=9999;
    enter_diagnostic_hold();
    assert(g_diagnostic_hold && !g_can_open && !g_auto_obd && g_host_control);
    assert(!wireless && !g_svc.pro_unlocked);
    g_svc.pro_unlocked=1; assert(!is_pro_write_active());
    g_can_open=2; CAN1_TSR=1U<<26; CAN1_MCR=0;
    assert(!can1_tx_raw(0x18DB33F1,1,8,request)); /* Internal callers cannot send. */
    g_diagnostic_usb_tx=1;
    assert(can1_tx_raw(0x18DB33F1,1,8,request));
    assert(!can1_tx_raw(0x18DB33F1,1,8,request));
    g_ms=1000; assert(can1_tx_raw(0x18DB33F1,1,8,request));
    g_ms=2000;
    assert(!can1_tx_raw(0x123,0,8,request));
    assert(!can1_tx_raw(0x800,0,8,request));
    assert(!can1_tx_raw(0x18DAF1F1,1,8,request));
    assert(!can1_tx_raw(0x749,0,8,request));
    CAN1_ESR=4; assert(!can1_tx_raw(0x18DB33F1,1,8,request)); CAN1_ESR=0;
    CAN1_MCR=1; assert(!can1_tx_raw(0x18DB33F1,1,8,request)); CAN1_MCR=0;
    CAN1_MSR=1; assert(!can1_tx_raw(0x18DB33F1,1,8,request)); CAN1_MSR=0;
    CAN1_BTR=0x80000000U; assert(!can1_tx_raw(0x18DB33F1,1,8,request)); CAN1_BTR=0;
    g_diagnostic_hold=0; assert(!can1_tx_raw(0x18DB33F1,1,8,request)); g_diagnostic_hold=1;
    const uint8_t forbidden[]={4,0x10,0x11,0x14,0x27,0x2E,0x2F,0x31,0x3E};
    for (unsigned i=0;i<sizeof(forbidden);i++) {
        request[1]=forbidden[i];
        assert(!can1_tx_raw(0x18DB33F1,1,8,request));
    }
    request[1]=1;
    request[0]=3; assert(!can1_tx_raw(0x18DB33F1,1,8,request)); request[0]=2;
    const uint8_t fc[8]={0x30,0,0};
    assert(!can1_tx_raw(0x18DB33F1,1,8,fc));
    assert(!can1_tx_raw(0x18DA10F1,1,2,fc));
    assert(can1_tx_raw(0x18DA10F1,1,8,fc));
    g_can_open=1; assert(!can1_tx_raw(0x18DB33F1,1,8,request));
    g_can_open=2; configured=0;
    assert(!can1_tx_raw(0x18DB33F1,1,8,request));
    assert(diagnostic_hold_blocks_standalone() && !g_can_open && g_diagnostic_hold);
    configured=1;
    assert(diagnostic_hold_blocks_standalone() && !g_can_open); /* No reconnect resume. */
    g_can_open=2; CAN1_MCR=0;
    assert(diagnostic_hold_blocks_standalone() && g_can_open==2); /* Explicit USB reads allowed. */
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path/'guard.c').write_text(harness)
            subprocess.run([compiler, '-std=c99', '-Wall', '-Wextra', '-Werror',
                            str(path/'guard.c'), '-o', str(path/'guard')], check=True)
            subprocess.run([str(path/'guard')], check=True)


if __name__ == '__main__':
    unittest.main()
