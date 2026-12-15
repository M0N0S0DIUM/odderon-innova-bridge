/* Bare-metal STM32F427 USB_OTG_HS (PB14/PB15 internal Full-Speed PHY) CDC-ACM driver.
 * Polling-driven (called from main loop at 168 MHz) for deterministic zero-race behavior.
 */

#include "usb_cdc.h"

#define USB_HS_BASE     0x40040000UL
#define REG32(off)      (*(volatile uint32_t *)(USB_HS_BASE + (off)))

/* Core global registers */
#define GAHBCFG         REG32(0x008)
#define GUSBCFG         REG32(0x00C)
#define GRSTCTL         REG32(0x010)
#define GINTSTS         REG32(0x014)
#define GINTMSK         REG32(0x018)
#define GRXSTSP         REG32(0x020)
#define GRXFSIZ         REG32(0x024)
#define DIEPTXF0        REG32(0x028)
#define GCCFG           REG32(0x038)
#define DIEPTXF(n)      REG32(0x100 + 4U * (n)) /* n = 1..5 */

/* Device registers */
#define DCFG            REG32(0x800)
#define DCTL            REG32(0x804)
#define DSTS            REG32(0x808)
#define DIEPMSK         REG32(0x810)
#define DOEPMSK         REG32(0x814)
#define DAINT           REG32(0x818)
#define DAINTMSK        REG32(0x81C)

#define DIEPCTL(n)      REG32(0x900 + 0x20U * (n))
#define DIEPINT(n)      REG32(0x908 + 0x20U * (n))
#define DIEPTSIZ(n)     REG32(0x910 + 0x20U * (n))
#define DTXFSTS(n)      REG32(0x918 + 0x20U * (n))

#define DOEPCTL(n)      REG32(0xB00 + 0x20U * (n))
#define DOEPINT(n)      REG32(0xB08 + 0x20U * (n))
#define DOEPTSIZ(n)     REG32(0xB10 + 0x20U * (n))

#define PCGCCTL         REG32(0xE00)
#define FIFO(n)         (*(volatile uint32_t *)(USB_HS_BASE + 0x1000UL + 0x1000UL * (n)))

/* Descriptors */
static const uint8_t DEV_DESC[] = {
    18, 0x01,           /* bLength, DEVICE */
    0x00, 0x02,         /* USB 2.00 */
    0x02, 0x00, 0x00,   /* CDC class */
    64,                 /* EP0 MPS = 64 */
    0x09, 0x12,         /* VID 0x1209 (pid.codes) */
    0x53, 0x0D,         /* PID 0x0D53 (Odderon 5310) */
    0x00, 0x01,         /* bcdDevice 1.00 */
    1, 2, 3,            /* iManufacturer, iProduct, iSerial */
    1                   /* bNumConfigurations */
};

static const uint8_t CFG_DESC[] = {
    /* Configuration Descriptor (9) */
    9, 0x02, 67, 0, 2, 1, 0, 0x80, 250,
    /* Interface 0: CDC Comm (9) */
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    /* Header Functional Descriptor (5) */
    5, 0x24, 0x00, 0x10, 0x01,
    /* Call Management Functional Descriptor (5) */
    5, 0x24, 0x01, 0x00, 1,
    /* ACM Functional Descriptor (4) */
    4, 0x24, 0x02, 0x02,
    /* Union Functional Descriptor (5) */
    5, 0x24, 0x06, 0, 1,
    /* EP2 IN Interrupt (7) */
    7, 0x05, 0x82, 0x03, 8, 0, 255,
    /* Interface 1: CDC Data (9) */
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    /* EP1 OUT Bulk (7) */
    7, 0x05, 0x01, 0x02, 64, 0, 0,
    /* EP1 IN Bulk (7) */
    7, 0x05, 0x81, 0x02, 64, 0, 0
};

static const uint8_t STR0_LANG[] = { 4, 0x03, 0x09, 0x04 };
static const uint8_t STR1_MFR[]  = {
    24, 0x03,
    'O',0,'d',0,'d',0,'e',0,'r',0,'o',0,'n',0,' ',0,'L',0,'a',0,'b',0
};
static const uint8_t STR2_PROD[] = {
    48, 0x03,
    'O',0,'d',0,'d',0,'e',0,'r',0,'o',0,'n',0,' ',0,'5',0,'3',0,'1',0,'0',0,
    ' ',0,'C',0,'A',0,'N',0,' ',0,'B',0,'r',0,'i',0,'d',0,'g',0,'e',0
};
static const uint8_t STR3_SER[]  = {
    18, 0x03,
    '5',0,'3',0,'1',0,'0',0,'0',0,'0',0,'0',0,'1',0
};

/* State */
static volatile int g_configured = 0;
static uint8_t  g_line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 }; /* 115200 8N1 */
static uint8_t  g_setup_pkt[8];
static int      g_ep0_expect_line_coding = 0;

static const uint8_t *g_ep0_tx_ptr = 0;
static uint32_t g_ep0_tx_rem = 0;
static int      g_ep0_tx_zlp = 0;

/* Bulk RX/TX ring buffers */
#define RX_MASK 1023
#define TX_MASK 4095
static uint8_t  g_rx_buf[1024];
static uint32_t g_rx_wr = 0, g_rx_rd = 0;
static uint8_t  g_tx_buf[4096];
static uint32_t g_tx_wr = 0, g_tx_rd = 0;
static int      g_ep1_tx_busy = 0;
static int      g_ep1_need_zlp = 0;
static uint32_t g_link_epoch;

static void invalidate_bulk_stream(void) {
    g_rx_rd = g_rx_wr = 0;
    g_tx_rd = g_tx_wr = 0;
    g_link_epoch++;
}

static void delay_loops(volatile uint32_t n) { while (n--) __asm__ volatile("nop"); }

static void flush_tx_fifo(uint32_t num) {
    GRSTCTL = (num << 6) | (1UL << 5);
    while (GRSTCTL & (1UL << 5)) {}
}
static void flush_rx_fifo(void) {
    GRSTCTL = (1UL << 4);
    while (GRSTCTL & (1UL << 4)) {}
}

static void ep0_arm_out(void) {
    /* STUPCNT=3 (bits 30:29), PKTCNT=1 (bit 19), XFRSIZ=64 */
    DOEPTSIZ(0) = (3UL << 29) | (1UL << 19) | 64U;
    DOEPCTL(0) |= (1UL << 31) | (1UL << 26); /* EPENA | CNAK */
}

static void ep1_arm_out(void) {
    DOEPTSIZ(1) = (1UL << 19) | 64U;
    DOEPCTL(1) |= (1UL << 31) | (1UL << 26); /* EPENA | CNAK */
}

static void write_fifo(uint32_t ep, const uint8_t *src, uint32_t len) {
    uint32_t words = (len + 3U) / 4U;
    for (uint32_t i = 0; i < words; i++) {
        uint32_t w = 0;
        uint32_t idx = i * 4U;
        if (idx + 0U < len) w |= (uint32_t)src[idx + 0U];
        if (idx + 1U < len) w |= (uint32_t)src[idx + 1U] << 8;
        if (idx + 2U < len) w |= (uint32_t)src[idx + 2U] << 16;
        if (idx + 3U < len) w |= (uint32_t)src[idx + 3U] << 24;
        FIFO(ep) = w;
    }
}

static void read_fifo(uint8_t *dst, uint32_t len) {
    uint32_t words = (len + 3U) / 4U;
    for (uint32_t i = 0; i < words; i++) {
        uint32_t w = FIFO(0);
        uint32_t idx = i * 4U;
        if (dst) {
            if (idx + 0U < len) dst[idx + 0U] = (uint8_t)(w & 0xFF);
            if (idx + 1U < len) dst[idx + 1U] = (uint8_t)((w >> 8) & 0xFF);
            if (idx + 2U < len) dst[idx + 2U] = (uint8_t)((w >> 16) & 0xFF);
            if (idx + 3U < len) dst[idx + 3U] = (uint8_t)((w >> 24) & 0xFF);
        }
    }
}

static void ep0_send_chunk(void) {
    uint32_t n = g_ep0_tx_rem > 64U ? 64U : g_ep0_tx_rem;
    DIEPTSIZ(0) = (1UL << 19) | n;
    DIEPCTL(0) |= (1UL << 31) | (1UL << 26); /* EPENA | CNAK */
    if (n > 0U) {
        write_fifo(0, g_ep0_tx_ptr, n);
        g_ep0_tx_ptr += n;
        g_ep0_tx_rem -= n;
    }
    if (g_ep0_tx_rem == 0U && n < 64U) {
        g_ep0_tx_zlp = 0;
    }
}

static void ep0_start_in(const uint8_t *data, uint32_t len, uint32_t req_len) {
    if (len > req_len) len = req_len;
    g_ep0_tx_ptr = data;
    g_ep0_tx_rem = len;
    g_ep0_tx_zlp = (len > 0U && (len % 64U) == 0U && len < req_len);
    ep0_send_chunk();
}

static void ep0_send_zlp(void) {
    g_ep0_tx_ptr = 0;
    g_ep0_tx_rem = 0;
    g_ep0_tx_zlp = 0;
    DIEPTSIZ(0) = (1UL << 19) | 0U;
    DIEPCTL(0) |= (1UL << 31) | (1UL << 26);
}

static void ep0_stall(void) {
    DIEPCTL(0) |= (1UL << 21); /* STALL */
    DOEPCTL(0) |= (1UL << 21);
    ep0_arm_out();
}

static void configure_endpoints(void) {
    /* EP1 OUT: Bulk (EPTYP=2 << 18), USBAEP (1<<15), SD0PID (1<<28), MPS=64 */
    DOEPCTL(1) = (1UL << 28) | (2UL << 18) | (1UL << 15) | 64U;
    /* EP1 IN: Bulk (EPTYP=2 << 18), TXFNUM=1 (1<<22), USBAEP (1<<15), SD0PID (1<<28), MPS=64 */
    DIEPCTL(1) = (1UL << 28) | (1UL << 22) | (2UL << 18) | (1UL << 15) | 64U;
    /* EP2 IN: Interrupt (EPTYP=3 << 18), TXFNUM=2 (2<<22), USBAEP (1<<15), SD0PID (1<<28), MPS=8 */
    DIEPCTL(2) = (1UL << 28) | (2UL << 22) | (3UL << 18) | (1UL << 15) | 8U;
    g_ep1_tx_busy = 0;
    g_ep1_need_zlp = 0;
    ep1_arm_out();
}

static void handle_setup(void) {
    uint8_t  bmReq  = g_setup_pkt[0];
    uint8_t  bReq   = g_setup_pkt[1];
    uint16_t wValue = (uint16_t)g_setup_pkt[2] | ((uint16_t)g_setup_pkt[3] << 8);
    uint16_t wLen   = (uint16_t)g_setup_pkt[6] | ((uint16_t)g_setup_pkt[7] << 8);
    g_ep0_expect_line_coding = 0;

    if ((bmReq & 0x60U) == 0x00U) { /* Standard request */
        if (bReq == 0x06U) { /* GET_DESCRIPTOR */
            uint8_t dtype = (uint8_t)(wValue >> 8);
            uint8_t didx  = (uint8_t)(wValue & 0xFF);
            if (dtype == 0x01U) {
                ep0_start_in(DEV_DESC, sizeof(DEV_DESC), wLen);
                return;
            } else if (dtype == 0x02U) {
                ep0_start_in(CFG_DESC, sizeof(CFG_DESC), wLen);
                return;
            } else if (dtype == 0x03U) {
                if (didx == 0)      { ep0_start_in(STR0_LANG, sizeof(STR0_LANG), wLen); return; }
                else if (didx == 1) { ep0_start_in(STR1_MFR,  sizeof(STR1_MFR),  wLen); return; }
                else if (didx == 2) { ep0_start_in(STR2_PROD, sizeof(STR2_PROD), wLen); return; }
                else if (didx == 3) { ep0_start_in(STR3_SER,  sizeof(STR3_SER),  wLen); return; }
            }
            ep0_stall();
            return;
        } else if (bReq == 0x05U) { /* SET_ADDRESS */
            DCFG = (DCFG & ~(0x7FUL << 4)) | (((uint32_t)(wValue & 0x7FU)) << 4);
            ep0_send_zlp();
            return;
        } else if (bReq == 0x09U) { /* SET_CONFIGURATION */
            invalidate_bulk_stream();
            g_configured = (wValue != 0);
            if (g_configured) configure_endpoints();
            ep0_send_zlp();
            return;
        } else if (bReq == 0x08U) { /* GET_CONFIGURATION */
            static uint8_t cfg;
            cfg = (uint8_t)g_configured;
            ep0_start_in(&cfg, 1, wLen);
            return;
        } else if (bReq == 0x00U) { /* GET_STATUS */
            static const uint8_t zero[2] = {0, 0};
            ep0_start_in(zero, 2, wLen);
            return;
        } else if (bReq == 0x01U || bReq == 0x03U) { /* CLEAR/SET_FEATURE */
            ep0_send_zlp();
            return;
        }
    } else if ((bmReq & 0x60U) == 0x20U) { /* CDC Class request */
        if (bReq == 0x20U) { /* SET_LINE_CODING (7 bytes OUT) */
            g_ep0_expect_line_coding = 1;
            ep0_arm_out();
            return;
        } else if (bReq == 0x21U) { /* GET_LINE_CODING */
            ep0_start_in(g_line_coding, 7, wLen);
            return;
        } else if (bReq == 0x22U) { /* SET_CONTROL_LINE_STATE */
            ep0_send_zlp();
            return;
        }
    }
    ep0_stall();
}

static void handle_usb_reset(void) {
    invalidate_bulk_stream();
    g_configured = 0;
    g_ep1_tx_busy = 0;
    g_ep1_need_zlp = 0;
    g_ep0_tx_rem = 0;
    g_ep0_tx_zlp = 0;
    DCFG &= ~(0x7FUL << 4); /* DAD = 0 */
    flush_tx_fifo(0x10U);
    flush_rx_fifo();
    /* Clear all EP interrupts */
    for (uint32_t i = 0; i < 4; i++) {
        DIEPINT(i) = 0xFFFFFFFFUL;
        DOEPINT(i) = 0xFFFFFFFFUL;
    }
    /* EP0 MPS = 64 bytes (bits 1:0 = 0b00) */
    DIEPCTL(0) &= ~3UL;
    DOEPCTL(0) &= ~3UL;
    ep0_arm_out();
}

static void kick_ep1_tx(void) {
    if (!g_configured || g_ep1_tx_busy) return;
    uint32_t avail = (g_tx_wr - g_tx_rd) & TX_MASK;
    if (avail == 0U) {
        if (g_ep1_need_zlp) {
            g_ep1_need_zlp = 0;
            g_ep1_tx_busy = 1;
            DIEPTSIZ(1) = (1UL << 19) | 0U;
            DIEPCTL(1) |= (1UL << 31) | (1UL << 26);
        }
        return;
    }
    uint32_t n = avail > 64U ? 64U : avail;
    uint8_t pkt[64];
    for (uint32_t i = 0; i < n; i++) {
        pkt[i] = g_tx_buf[g_tx_rd];
        g_tx_rd = (g_tx_rd + 1U) & TX_MASK;
    }
    g_ep1_tx_busy = 1;
    g_ep1_need_zlp = (n == 64U && g_tx_rd == g_tx_wr);
    DIEPTSIZ(1) = (1UL << 19) | n;
    DIEPCTL(1) |= (1UL << 31) | (1UL << 26);
    write_fifo(1, pkt, n);
}

void usb_cdc_init(void) {
    /* Disconnect first while configuring */
    DCTL |= (1UL << 1); /* SDIS */

    /* Select internal Full-Speed PHY (PHYSEL=bit6) BEFORE core reset */
    GUSBCFG |= (1UL << 6);
    delay_loops(50000);

    /* Core soft reset */
    while (!(GRSTCTL & (1UL << 31))) {} /* AHBIDL */
    GRSTCTL |= (1UL << 0); /* CSRST */
    while (GRSTCTL & (1UL << 0)) {}
    delay_loops(50000);

    /* Force Device mode + internal FS PHY + TRDT=6 (for 168 MHz AHB) */
    GUSBCFG = (GUSBCFG & ~((1UL << 29) | (0xFUL << 10))) | (1UL << 30) | (1UL << 6) | (6UL << 10);
    delay_loops(200000);

    /* Power up internal FS transceiver + disable VBUS sensing (NOVBUSSENS=bit21, PWRDWN=bit16) */
    GCCFG = (1UL << 21) | (1UL << 16);
    PCGCCTL = 0;

    /* Full-Speed device mode (DSPD = 0b11) */
    DCFG = (DCFG & ~3UL) | 3UL;

    /* FIFO sizes (words) */
    GRXFSIZ    = 128U;
    DIEPTXF0   = (64UL << 16) | 128U;
    DIEPTXF(1) = (128UL << 16) | 192U;
    DIEPTXF(2) = (64UL << 16) | 320U;

    flush_tx_fifo(0x10U);
    flush_rx_fifo();

    GINTSTS = 0xFFFFFFFFUL;
    /* Clear SDIS to attach 1.5k pull-up on D+ */
    DCTL &= ~(1UL << 1);
}

void usb_cdc_poll(void) {
    uint32_t sts = GINTSTS;

    if (sts & (1UL << 12)) { /* USBRST */
        GINTSTS = (1UL << 12);
        handle_usb_reset();
    }
    if (sts & (1UL << 13)) { /* ENUMDNE */
        GINTSTS = (1UL << 13);
        DIEPCTL(0) &= ~3UL; /* 64-byte MPS */
        ep0_arm_out();
    }

    /* Drain RX FIFO */
    while (GINTSTS & (1UL << 4)) { /* RXFLVL */
        uint32_t grx = GRXSTSP;
        uint32_t ep  = grx & 0xFU;
        uint32_t cnt = (grx >> 4) & 0x7FFU;
        uint32_t pktsts = (grx >> 17) & 0xFU;

        if (pktsts == 6U && ep == 0U && cnt == 8U) {
            /* SETUP packet received */
            read_fifo(g_setup_pkt, 8U);
        } else if (pktsts == 2U) {
            /* OUT data packet received */
            if (ep == 0U) {
                uint8_t tmp[64];
                read_fifo(tmp, cnt > 64U ? 64U : cnt);
                if (g_ep0_expect_line_coding && cnt >= 7U) {
                    for (int i = 0; i < 7; i++) g_line_coding[i] = tmp[i];
                    g_ep0_expect_line_coding = 0;
                    ep0_send_zlp();
                }
            } else if (ep == 1U) {
                uint8_t tmp[64];
                uint32_t n = cnt > 64U ? 64U : cnt;
                read_fifo(tmp, n);
                for (uint32_t i = 0; i < n; i++) {
                    uint32_t next = (g_rx_wr + 1U) & RX_MASK;
                    if (next != g_rx_rd) {
                        g_rx_buf[g_rx_wr] = tmp[i];
                        g_rx_wr = next;
                    } else {
                        invalidate_bulk_stream();
                        break;
                    }
                }
            } else if (cnt > 0U) {
                read_fifo(0, cnt);
            }
        }
    }

    /* EP0 OUT events */
    uint32_t o0 = DOEPINT(0);
    if (o0) {
        DOEPINT(0) = o0;
        if (o0 & (1UL << 3)) { /* STUP */
            handle_setup();
        } else if (o0 & (1UL << 0)) { /* XFRC */
            ep0_arm_out();
        }
    }

    /* EP0 IN events */
    uint32_t i0 = DIEPINT(0);
    if (i0) {
        DIEPINT(0) = i0;
        if (i0 & (1UL << 0)) { /* XFRC */
            if (g_ep0_tx_rem > 0U || g_ep0_tx_zlp) {
                if (g_ep0_tx_rem == 0U) g_ep0_tx_zlp = 0;
                ep0_send_chunk();
            } else {
                ep0_arm_out();
            }
        }
    }

    /* EP1 OUT events */
    uint32_t o1 = DOEPINT(1);
    if (o1) {
        DOEPINT(1) = o1;
        if (o1 & (1UL << 0)) ep1_arm_out();
    }

    /* EP1 IN events */
    uint32_t i1 = DIEPINT(1);
    if (i1) {
        DIEPINT(1) = i1;
        if (i1 & (1UL << 0)) g_ep1_tx_busy = 0;
    }

    kick_ep1_tx();
}

int usb_cdc_is_configured(void) {
    /* VBUS sensing is disabled. The core suspends when USB stops sending frames. */
    return g_configured && !(DSTS & 1UL); /* SUSPSTS */
}

uint32_t usb_cdc_link_epoch(void) { return g_link_epoch; }

int usb_cdc_read_byte(uint8_t *out) {
    if (g_rx_rd == g_rx_wr) return 0;
    *out = g_rx_buf[g_rx_rd];
    g_rx_rd = (g_rx_rd + 1U) & RX_MASK;
    return 1;
}

void usb_cdc_write(const uint8_t *data, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        uint32_t next = (g_tx_wr + 1U) & TX_MASK;
        if (next == g_tx_rd) break;
        g_tx_buf[g_tx_wr] = data[i];
        g_tx_wr = next;
    }
}

void usb_cdc_puts(const char *s) {
    while (*s) {
        uint32_t next = (g_tx_wr + 1U) & TX_MASK;
        if (next == g_tx_rd) break;
        g_tx_buf[g_tx_wr] = (uint8_t)*s++;
        g_tx_wr = next;
    }
}

void usb_cdc_flush(void) { kick_ep1_tx(); }
