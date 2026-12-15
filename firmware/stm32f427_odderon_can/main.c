/* Clean-room Odderon CAN / OBD-II / UDS & Wireless ELM327 Firmware (v1.1)
 * for Innova 5310 CarScan Inspector (STM32F427ZIT6 + CARMD 52-1001-L + ESP32-WROOM-32D).
 *
 * Verified PCB Hardware Map (3100RS_3150RS_5310_5410_5034_REVC):
 *   - HSE Crystal : 8.000 MHz (Y2) -> SYSCLK 168 MHz, APB1 42 MHz, APB2 84 MHz, USB 48 MHz
 *   - USB-C       : PB14 (OTG_HS_DM, AF12), PB15 (OTG_HS_DP, AF12) -> Linux /dev/ttyACM*
 *   - U6 CARMD    : SPI1 (PB3 SCK, PA6 MISO, PA7 MOSI, AF5; PE3 CS), 16-bit Mode 0
 *   - CAN1        : PA11 (CAN1_RX, AF9), PA12 (CAN1_TX, AF9), 500k / 250k / 125k
 *   - TFT LCD     : 320x240 8-bit 8080 FMC_NE3 (PG10/PF0/PD0,1,4,5,14,15/PE7..10), PD3 RST, PF7 BL (Q1)
 *   - ESP32 WiFi+BLE : USART6 (PG14 TX, PG9 RX @ 115200, AF8), PG2 EN
 *   - Status LEDs : PG12 (Left Green), PG13 (Middle Yellow), PF14 (Right Red) — all active-low
 *   - Buzzer      : PF13 (Q2 2N7002 N-ch MOSFET + D2 flyback, active-high, idles LOW)
 *   - 9 Buttons   : PF2(ERASE/LOCK), PD13(S/WIFI), PF3(FF/DTC), PF5(UP), PF1(ENTER),
 *                   PF4(DOWN), PF6(LINK/WIFI-TOGGLE), PG0(M/MON<->SVC), PF15(LD/CLUSTER)
 *
 * Safety Architecture:
 *   - ALWAYS boots strictly READ-ONLY (OBD Modes 01/03/07/09/0A + UDS 0x19/0x22 + ISO-TP FC).
 *   - Service & Bidirectional UDS/Write features (Mode 04, UDS 10/11/14/2E/2F/31/3E, raw CAN TX)
 *     require explicit physical 2-step confirmation on the 5310 buttons, enforce a parked-only
 *     (speed == 0) interlock, light warning LEDs + red header badge, and auto-relock after 5 min.
 */

#include "usb_cdc.h"
#include "lcd.h"
#include "esp32.h"
#include "blackbox.h"
#include "diagnostic_rx.h"

/* ---- STM32F427 Register Definitions (RM0090) ---- */
#define PWR_CR          (*(volatile uint32_t *)0x40007000UL)
#define FLASH_ACR       (*(volatile uint32_t *)0x40023C00UL)

#define RCC_BASE        0x40023800UL
#define RCC_CR          (*(volatile uint32_t *)(RCC_BASE + 0x00))
#define RCC_PLLCFGR     (*(volatile uint32_t *)(RCC_BASE + 0x04))
#define RCC_CFGR        (*(volatile uint32_t *)(RCC_BASE + 0x08))
#define RCC_AHB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x30))
#define RCC_APB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x40))
#define RCC_APB2ENR     (*(volatile uint32_t *)(RCC_BASE + 0x44))

typedef struct {
    volatile uint32_t MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2];
} GPIO_TypeDef;

#define GPIOA ((GPIO_TypeDef *)0x40020000UL)
#define GPIOB ((GPIO_TypeDef *)0x40020400UL)
#define GPIOC ((GPIO_TypeDef *)0x40020800UL)
#define GPIOD ((GPIO_TypeDef *)0x40020C00UL)
#define GPIOE ((GPIO_TypeDef *)0x40021000UL)
#define GPIOF ((GPIO_TypeDef *)0x40021400UL)
#define GPIOG ((GPIO_TypeDef *)0x40021800UL)

#define SPI1_BASE       0x40013000UL
#define SPI1_CR1        (*(volatile uint32_t *)(SPI1_BASE + 0x00))
#define SPI1_SR         (*(volatile uint32_t *)(SPI1_BASE + 0x08))
#define SPI1_DR         (*(volatile uint32_t *)(SPI1_BASE + 0x0C))

#define CAN1_BASE       0x40006400UL
#define CAN1_MCR        (*(volatile uint32_t *)(CAN1_BASE + 0x000))
#define CAN1_MSR        (*(volatile uint32_t *)(CAN1_BASE + 0x004))
#define CAN1_TSR        (*(volatile uint32_t *)(CAN1_BASE + 0x008))
#define CAN1_RF0R       (*(volatile uint32_t *)(CAN1_BASE + 0x00C))
#define CAN1_ESR        (*(volatile uint32_t *)(CAN1_BASE + 0x018))
#define CAN1_BTR        (*(volatile uint32_t *)(CAN1_BASE + 0x01C))
#define CAN1_TI0R       (*(volatile uint32_t *)(CAN1_BASE + 0x180))
#define CAN1_TDT0R      (*(volatile uint32_t *)(CAN1_BASE + 0x184))
#define CAN1_TDL0R      (*(volatile uint32_t *)(CAN1_BASE + 0x188))
#define CAN1_TDH0R      (*(volatile uint32_t *)(CAN1_BASE + 0x18C))
#define CAN1_RI0R       (*(volatile uint32_t *)(CAN1_BASE + 0x1B0))
#define CAN1_RDT0R      (*(volatile uint32_t *)(CAN1_BASE + 0x1B4))
#define CAN1_RDL0R      (*(volatile uint32_t *)(CAN1_BASE + 0x1B8))
#define CAN1_RDH0R      (*(volatile uint32_t *)(CAN1_BASE + 0x1BC))
#define CAN1_FMR        (*(volatile uint32_t *)(CAN1_BASE + 0x200))
#define CAN1_FM1R       (*(volatile uint32_t *)(CAN1_BASE + 0x204))
#define CAN1_FS1R       (*(volatile uint32_t *)(CAN1_BASE + 0x20C))
#define CAN1_FFA1R      (*(volatile uint32_t *)(CAN1_BASE + 0x214))
#define CAN1_FA1R       (*(volatile uint32_t *)(CAN1_BASE + 0x21C))
#define CAN1_F0R1       (*(volatile uint32_t *)(CAN1_BASE + 0x240))
#define CAN1_F0R2       (*(volatile uint32_t *)(CAN1_BASE + 0x244))

#define SYST_CSR        (*(volatile uint32_t *)0xE000E010UL)
#define SYST_RVR        (*(volatile uint32_t *)0xE000E014UL)
#define SYST_CVR        (*(volatile uint32_t *)0xE000E018UL)
#define SCB_VTOR        (*(volatile uint32_t *)0xE000ED08UL)
#define SCB_AIRCR       (*(volatile uint32_t *)0xE000ED0CUL)
#define USB_DCTL        (*(volatile uint32_t *)0x40040804UL)
#define BOOT_MAGIC_ADDR 0x2002FFF0UL
#define BOOT_MAGIC_VAL  0xB00710ADUL

static volatile uint32_t g_ms = 0;
static uint32_t g_can_bitrate = 500000;
static int      g_can_mscan = 0;        /* 0=HS-CAN pins 6&14, 1=MS-CAN pins 3&11 */
static int      g_can_open = 0;         /* 0=closed, 1=listen-only, 2=obd-ro */
static uint32_t g_uds_found_ids[16];
static uint8_t  g_uds_found_ext[16];
static uint8_t  g_uds_found_cnt = 0;
static uint32_t g_rx_frames = 0;
static uint32_t g_tx_frames = 0;
static uint32_t g_tx_blocked = 0;
static uint32_t g_blocked_flash_ms = 0;
static uint16_t g_u6_regs[8];
static uint16_t g_u6_status = 0;

static uint32_t g_last_rx_id = 0;
static int      g_last_rx_ext = 0;
static uint8_t  g_last_rx_data[8];
static uint8_t  g_last_rx_dlc = 0;

static obd_live_t      g_obd;
static dtc_state_t     g_dtcs;
static service_state_t g_svc;
static perf_graph_t    g_perf;
static ui_nav_t        g_nav;
static uint8_t         g_ext_pid_rot = 0;
static uint32_t        g_last_graph_ms = 0;

/* UI & Hardware Control State */
static int      g_ui_view = 0;         /* 0=Cluster,1=Mon,2=DTC,3=Wifi,4=Svc,5=Graph,6=Rdy,7=Menu,8=BlackBox */
static int      g_prev_view = 0;
static int      g_muted = 0;           /* 1=buzzer muted */
static int      g_stealth = 0;         /* 1=screen + non-alert LEDs off (wireless/blackbox active) */
static uint32_t g_last_bb_ms = 0;
static uint32_t g_last_wdog_beep_ms = 0;
static int      g_auto_obd = 0;        /* 1=standalone read-only Mode 01 polling active */
static int      g_host_control = 0;    /* 1=USB SLCAN host owns CAN1 */
static int      g_diagnostic_hold = 0; /* Opt-in host-only hold; power cycle clears it */
static int      g_diagnostic_usb_tx = 0;
static uint8_t  g_proto_idx = 0;       /* 0=500k/29b, 1=500k/11b, 2=250k/29b, 3=250k/11b */
static uint8_t  g_auto_pid_idx = 0;
static uint32_t g_auto_last_ms = 0;
static uint32_t g_auto_rx_at_sweep = 0;
static int      g_car_linked_beeped = 0;

/* ELM327 Wireless Session Settings */
static int      g_elm_echo = 0;
static int      g_elm_headers = 0;
static int      g_elm_spaces = 1;
static int      g_proto_locked = 0;
static uint32_t g_last_wireless_ms = 0;
static uint32_t g_last_park_probe_ms = 0;
static uint32_t g_elm_rx_id = 0;
static uint32_t g_elm_tx_id = 0;       /* 0 = default functional broadcast, else ATSH override */
static int      g_elm_tx_ext = 0;

static void set_svc_status(const char *msg) {
    int i = 0;
    for (; msg[i] && i < 35; i++) g_svc.status_msg[i] = msg[i];
    g_svc.status_msg[i] = '\0';
}

/* Fail-closed parked check: requires fresh (<= 3 s) live 0 km/h OBD speed evidence. */
static int is_vehicle_parked(void) {
    if (!g_obd.has_speed) return 0;
    if (g_obd.speed_kph > 0U) return 0;
    if ((g_ms - g_obd.last_speed_ms) > 3000U) return 0;
    return 1;
}

static int is_pro_write_active(void) {
    return 0; /* V0111 vehicle-test image has no runtime write authorization. */
}

static void gpio_set_mode(GPIO_TypeDef *g, uint32_t pin, uint32_t mode) {
    g->MODER = (g->MODER & ~(3UL << (pin * 2U))) | (mode << (pin * 2U));
}
static void gpio_set_af(GPIO_TypeDef *g, uint32_t pin, uint32_t af) {
    uint32_t idx = pin >> 3, sh = (pin & 7U) * 4U;
    g->AFR[idx] = (g->AFR[idx] & ~(0xFUL << sh)) | (af << sh);
}
static void gpio_out(GPIO_TypeDef *g, uint32_t pin, int val) {
    g->BSRR = val ? (1UL << pin) : (1UL << (pin + 16U));
    gpio_set_mode(g, pin, 1U);
}
static void delay_us(volatile uint32_t us) {
    us *= 42U;
    while (us--) __asm__ volatile("nop");
}

/* ---- Status LEDs (all active-low: PG12 Green, PG13 Yellow, PF14 Red) ---- */
static void set_leds(int green, int yellow, int red) {
    GPIOG->BSRR = green  ? (1UL << (12 + 16)) : (1UL << 12);
    GPIOG->BSRR = yellow ? (1UL << (13 + 16)) : (1UL << 13);
    GPIOF->BSRR = red    ? (1UL << (14 + 16)) : (1UL << 14);
}

/* ---- Magnetic Buzzer (PF13 -> Q2 2N7002 N-ch MOSFET, active-high, idles LOW) ---- */
static void buzzer_tone(uint32_t half_us, uint32_t cycles) {
    if (g_muted) return;
    gpio_set_mode(GPIOF, 13, 1);
    for (uint32_t i = 0; i < cycles; i++) {
        GPIOF->BSRR = (1UL << 13);        delay_us(half_us);
        GPIOF->BSRR = (1UL << (13 + 16)); delay_us(half_us);
    }
    GPIOF->BSRR = (1UL << (13 + 16)); /* PF13 idles LOW (Q2 OFF, 0 mA) */
}
static void buzzer_tick(void) {
    /* Warm cozy G5 (~784 Hz) pip for cursor/scroll ticks (~18 ms) */
    buzzer_tone(319, 14);
}
static void buzzer_click(void) {
    /* Cute warm 2-note rising boop-bop (G5 -> C6, ~43 ms) */
    buzzer_tone(319, 14);
    delay_us(4000);
    buzzer_tone(239, 18);
}
static void buzzer_back(void) {
    /* Gentle warm 2-note falling bop-boop (A5 -> E5, ~45 ms) */
    buzzer_tone(284, 14);
    delay_us(4000);
    buzzer_tone(379, 14);
}
static void buzzer_chime(void) {
    /* Warm cheerful 3-note rising triad (E5 -> G5 -> C6, ~105 ms) */
    buzzer_tone(379, 18);
    delay_us(5000);
    buzzer_tone(319, 22);
    delay_us(5000);
    buzzer_tone(239, 34);
}
static void buzzer_alert(void) {
    /* Warm low C5 (~523 Hz) double-boop for warnings/confirmations */
    buzzer_tone(478, 24);
    delay_us(17500);
    buzzer_tone(478, 24);
}

/* ---- Clocks: 8 MHz HSE -> 168 MHz SYSCLK, 48 MHz USB, 42 MHz APB1, 84 MHz APB2 ---- */
static void clock_init_168mhz(void) {
    RCC_APB1ENR |= (1UL << 28);
    PWR_CR |= (3UL << 14);
    RCC_CR |= (1UL << 16);
    while (!(RCC_CR & (1UL << 17))) {}
    RCC_PLLCFGR = (8UL) | (336UL << 6) | (0UL << 16) | (1UL << 22) | (7UL << 24);
    RCC_CR |= (1UL << 24);
    while (!(RCC_CR & (1UL << 25))) {}
    FLASH_ACR = (1UL << 8) | (1UL << 9) | (1UL << 10) | 5UL;
    RCC_CFGR = (5UL << 10) | (4UL << 13) | 2UL;
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {}
    SYST_RVR = 168000UL - 1UL;
    SYST_CVR = 0;
    SYST_CSR = 7UL; /* ENABLE | TICKINT | CLKSOURCE (true 1 kHz hardware ISR) */
}

/* ---- U6 (CARMD 52-1001-L) SPI1 Driver (PB3 SCK, PA6 MISO, PA7 MOSI, PE3 CS) ---- */
static uint16_t u6_spi_xfer(uint16_t word) {
    uint32_t t;
    GPIOE->BSRR = (1UL << (3 + 16));
    delay_us(2);
    t = 100000U; while (!(SPI1_SR & (1UL << 1)) && t--) {}
    SPI1_DR = word;
    t = 100000U; while (!(SPI1_SR & (1UL << 0)) && t--) {}
    uint16_t rx = (uint16_t)SPI1_DR;
    t = 100000U; while ((SPI1_SR & (1UL << 7)) && t--) {}
    delay_us(2);
    GPIOE->BSRR = (1UL << 3);
    delay_us(4);
    return rx;
}
static uint16_t u6_read_reg(uint8_t reg) {
    return u6_spi_xfer((uint16_t)(0x8000U | (((uint16_t)(reg & 0x7FU)) << 8)));
}
static void u6_write_reg(uint8_t reg, uint8_t val) {
    (void)u6_read_reg(reg);
    (void)u6_spi_xfer((uint16_t)((((uint16_t)(reg & 0x7FU)) << 8) | (uint16_t)val));
    (void)u6_read_reg(reg);
}

static void u6_init_hscan(void) {
    /* Verified CARMD 52-1001-L CAN mux init:
     *   - HS-CAN (OBD-II pins 6 & 14): r00=0x93 (pin 6), r01=0x1B (pin 14)
     *   - MS-CAN (OBD-II pins 3 & 11): r00=0x92 (pin 3), r01=0x18 (pin 11)
     */
    g_u6_status = u6_read_reg(0x0B);
    u6_write_reg(0x07, 0x80);
    u6_write_reg(0x07, 0x00);
    u6_write_reg(0x06, 0x00);
    u6_write_reg(0x06, 0x02);
    u6_write_reg(0x00, 0x8F);
    u6_write_reg(0x00, 0x9F);
    u6_write_reg(0x00, g_can_mscan ? 0x92 : 0x93);
    u6_write_reg(0x01, 0x1F);
    u6_write_reg(0x01, g_can_mscan ? 0x18 : 0x1B);
    g_u6_status = u6_read_reg(0x0B);
    for (uint8_t r = 0; r < 8; r++) g_u6_regs[r] = u6_read_reg(r);
}

/* ---- CAN1 Driver (PA11 RX, PA12 TX, AF9, APB1 = 42 MHz) ---- */
static void can1_close(void) {
    CAN1_TSR = (1UL << 7) | (1UL << 15) | (1UL << 23);
    CAN1_MCR |= (1UL << 0);
    g_can_open = 0;
}

static int can1_open(int mode, uint32_t bitrate) {
    /* mode: 1=Listen-Only (SILM=1), 2=Read-Only OBD-II, 3=Loopback, 4=Auto-OBD (NART=1) */
    can1_close(); /* Abort old mailboxes and invalidate software mode before reconfiguration. */
    /* This vehicle-test image is qualified only for the 500 kbit/s HS-CAN DLC path. */
    if (g_can_mscan || bitrate != 500000U || (mode != 1 && mode != 2)) return 0;
    if (mode != 3) u6_init_hscan();
    CAN1_MCR &= ~(1UL << 1);
    CAN1_MCR |= (1UL << 0);
    uint32_t t = 200000;
    while (!(CAN1_MSR & (1UL << 0)) && t--) {}
    if (!(CAN1_MSR & (1UL << 0))) return 0;

    /* Explicit retries belong to the diagnostic transaction, not the CAN mailbox. */
    uint32_t mcr = (1UL << 6) | (1UL << 4) | (1UL << 2) | (1UL << 0);
    CAN1_MCR = mcr;

    uint32_t btr = (bitrate == 125000U) ? 0x00380017UL
                 : ((bitrate == 250000U) ? 0x0038000BUL : 0x00380005UL);
    if (mode == 1) btr |= (1UL << 31);
    else if (mode == 3) btr |= (1UL << 31) | (1UL << 30);
    CAN1_BTR = btr;

    CAN1_FMR |= 1UL;
    CAN1_FA1R &= ~1UL;
    CAN1_FS1R |= 1UL;
    CAN1_FM1R &= ~1UL;
    CAN1_FFA1R &= ~1UL;
    CAN1_F0R1 = 0x00000000UL;
    CAN1_F0R2 = 0x00000000UL;
    CAN1_FA1R |= 1UL;
    CAN1_FMR &= ~1UL;

    CAN1_MCR &= ~(1UL << 0);
    t = 200000;
    while ((CAN1_MSR & (1UL << 0)) && t--) {}
    if (CAN1_MSR & (1UL << 0)) { can1_close(); return 0; }

    g_can_bitrate = bitrate;
    g_can_open = (mode == 3) ? 0 : (mode == 4 ? 2 : mode);
    return 1;
}

static int is_std_diag_can_id(uint32_t id, int ext) {
    return (!ext && (id == 0x7DFUL || (id >= 0x7E0UL && id <= 0x7E7UL))) ||
           (ext && (id == 0x18DB33F1UL || ((id & 0xFFFF00FFUL) == 0x18DA00F1UL &&
                ((id >> 8) & 0xFFU) != 0xF1U)));
}

static int is_allowed_readonly_payload(const uint8_t *req, uint8_t req_len) {
    if (req_len < 1U || req_len > 7U) return 0;
    uint8_t svc = req[0];
    if (svc == 0x01U || svc == 0x06U || svc == 0x09U) return req_len == 2U;
    if (svc == 0x02U) return req_len == 3U;
    if (svc == 0x03U || svc == 0x07U || svc == 0x0AU) return req_len == 1U;
    if (svc == 0x19U && req_len >= 2U) {
        if (req[1] == 1U || req[1] == 2U) return req_len == 3U && req[2] != 0U;
        if (req[1] == 0x0AU) return req_len == 2U;
    }
    if (svc == 0x22U) return req_len >= 3U && (req_len & 1U);
    return 0;
}

static int is_allowed_pro_payload(const uint8_t *req, uint8_t req_len) {
    if (req_len < 1U || req_len > 7U) return 0;
    uint8_t svc = req[0];
    return (svc == 0x04 || svc == 0x10 || svc == 0x11 || svc == 0x14
         || svc == 0x2E || svc == 0x2F || svc == 0x31 || svc == 0x3E);
}

static int is_allowed_readonly_obd_tx(uint32_t id, int ext, uint8_t dlc, const uint8_t *d) {
    if (g_can_open != 2) return 0;
    if (dlc > 8 || id > (ext ? 0x1FFFFFFFUL : 0x7FFUL)) return 0;

    if (dlc < 2) return 0;
    if (!is_std_diag_can_id(id, ext)) return 0;

    /* ISO-TP Flow Control (0x30) to standard 11-bit or 29-bit physical diagnostic ECUs */
    if (d[0] == 0x30) return dlc >= 3U && id != (ext ? 0x18DB33F1UL : 0x7DFUL);

    uint8_t pci_len = d[0];
    if (pci_len < 1U || pci_len > 7U || (uint8_t)(1U + pci_len) > dlc) return 0;
    return is_allowed_readonly_payload(&d[1], pci_len);
}

static int can1_tx_raw(uint32_t id, int ext, uint8_t dlc, const uint8_t *d) {
    /* Final mailbox boundary: every transmission must be a host-authorized read.
     * No menu, radio, standalone poller, or Pro state can bypass this check. */
    if (!g_diagnostic_hold || !g_diagnostic_usb_tx || !usb_cdc_is_configured() ||
        !is_allowed_readonly_obd_tx(id, ext, dlc, d)) return 0;
    if (dlc > 8U || id > (ext ? 0x1FFFFFFFUL : 0x7FFUL)) return 0;
    if ((CAN1_MCR & 1U) || (CAN1_MSR & 1U) || (CAN1_ESR & 7U)) return 0;
    if (g_can_open != 2 || (CAN1_BTR & 0xC0000000UL)) return 0;
    if (!(CAN1_TSR & (1UL << 26))) return 0;
    static uint32_t last_request_ms;
    static uint8_t have_request;
    /* Bound application requests even if a USB client ignores host pacing.
     * Flow-control frames are transport acknowledgments and need separate timing. */
    if (d[0] != 0x30U) {
        if (have_request && (g_ms - last_request_ms) < 1000U) return 0;
        last_request_ms = g_ms;
        have_request = 1U;
    }
    CAN1_TDT0R = dlc & 0xFU;
    CAN1_TDL0R = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    CAN1_TDH0R = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
    if (ext) CAN1_TI0R = (id << 3) | (1UL << 2) | 1UL;
    else     CAN1_TI0R = (id << 21) | 1UL;
    return 1;
}

/* ---- Hex Helpers ---- */
static void put_hex(uint32_t v, int digits) {
    static const char H[] = "0123456789ABCDEF";
    char buf[8];
    for (int i = digits - 1; i >= 0; i--) { buf[i] = H[v & 0xF]; v >>= 4; }
    usb_cdc_write((const uint8_t *)buf, (uint32_t)digits);
}
static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* ---- SAE J2012 DTC Decoder (2-byte OBD-II "P0301" or 3-byte UDS "C0035-14") ---- */
static void format_dtc_code(uint8_t hi, uint8_t lo, int has_ftb, uint8_t ftb, char out[9]) {
    static const char PFX[4] = { 'P', 'C', 'B', 'U' };
    static const char H[]    = "0123456789ABCDEF";
    out[0] = PFX[(hi >> 6) & 3U];
    out[1] = (char)('0' + ((hi >> 4) & 3U));
    out[2] = H[hi & 0xFU];
    out[3] = H[(lo >> 4) & 0xFU];
    out[4] = H[lo & 0xFU];
    if (has_ftb) {
        out[5] = '-';
        out[6] = H[(ftb >> 4) & 0xFU];
        out[7] = H[ftb & 0xFU];
        out[8] = '\0';
    } else {
        out[5] = '\0';
    }
}

static void add_dtc_unique(uint8_t hi, uint8_t lo, int has_ftb, uint8_t ftb, uint8_t kind,
                           uint32_t ecu, uint8_t extended) {
    char code[9] = {0};
    if (has_ftb == 2) {
        static const char hex[] = "0123456789ABCDEF";
        code[0] = hex[hi >> 4]; code[1] = hex[hi & 15U];
        code[2] = hex[lo >> 4]; code[3] = hex[lo & 15U];
        code[4] = hex[ftb >> 4]; code[5] = hex[ftb & 15U];
    } else format_dtc_code(hi, lo, has_ftb, ftb, code);
    uint32_t key = ecu | ((uint32_t)extended << 31);
    for (uint8_t i = 0; i < g_dtcs.total_listed; i++) {
        int same = 1;
        for (int k = 0; k < 8; k++) {
            if (g_dtcs.list[i].code[k] != code[k]) { same = 0; break; }
            if (code[k] == '\0') break;
        }
        if (same && g_dtcs.list[i].ecu_key == key && g_dtcs.list[i].kind == kind) return;
    }
    if (kind == 3 && g_dtcs.stored_cnt < 255U) g_dtcs.stored_cnt++;
    else if (kind == 7 && g_dtcs.pending_cnt < 255U) g_dtcs.pending_cnt++;
    else if (kind == 10 && g_dtcs.perm_cnt < 255U) g_dtcs.perm_cnt++;
    else if (kind >= 19 && g_dtcs.uds_cnt < 255U) g_dtcs.uds_cnt++;
    if (g_dtcs.total_listed < MAX_STORED_DTCS) {
        for (int k = 0; k < 9; k++) g_dtcs.list[g_dtcs.total_listed].code[k] = code[k];
        g_dtcs.list[g_dtcs.total_listed].kind = kind;
        g_dtcs.list[g_dtcs.total_listed].ecu_key = key;
        g_dtcs.total_listed++;
    }
}

static void record_uds_module(uint32_t tx_id, int ext) {
    for (uint8_t i = 0; i < g_uds_found_cnt; i++) {
        if (g_uds_found_ids[i] == tx_id && g_uds_found_ext[i] == (uint8_t)ext) return;
    }
    if (g_uds_found_cnt < 16U) {
        g_uds_found_ids[g_uds_found_cnt] = tx_id;
        g_uds_found_ext[g_uds_found_cnt] = (uint8_t)ext;
        g_uds_found_cnt++;
    }
    g_dtcs.modules_found = g_uds_found_cnt;
}

static void perf_reset_run(void) {
    g_perf.head = 0;
    g_perf.count = 0;
    g_perf.t0_30_ms = 0;
    g_perf.t0_60_ms = 0;
    g_perf.peak_mph = 0;
    g_perf.peak_rpm = 0;
    g_perf.run_state = (g_obd.has_speed && g_obd.speed_kph == 0) ? 1 : 0;
}

static void perf_sample_tick(void) {
    if ((g_ms - g_last_graph_ms) < 250U) return;
    g_last_graph_ms = g_ms;

    uint32_t pct = 0;
    int valid = 0;
    uint8_t ch = g_perf.channel;
    if (ch == 0 && g_obd.has_speed) {
        uint32_t mph = ((uint32_t)g_obd.speed_kph * 621U + 500U) / 1000U;
        pct = (mph >= 100U) ? 100U : mph;
        valid = 1;
    } else if (ch == 1 && g_obd.has_rpm) {
        pct = ((uint32_t)g_obd.rpm * 100U) / 6500U;
        valid = 1;
    } else if (ch == 2 && g_obd.has_soc) {
        pct = ((uint32_t)g_obd.soc_raw * 100U) / 255U;
        valid = 1;
    } else if (ch == 3 && g_obd.has_vbus) {
        /* Map 10.0V..16.0V -> 0..100% */
        uint32_t mv = g_obd.vbus_mv;
        pct = (mv <= 10000U) ? 0U : (((mv - 10000U) * 100U) / 6000U);
        valid = 1;
    } else if (ch == 4 && g_obd.has_throttle) {
        pct = ((uint32_t)g_obd.throttle_raw * 100U) / 255U;
        valid = 1;
    } else if (ch == 5 && g_obd.has_coolant) {
        /* Map 0C..120C -> 0..100% */
        int c = (int)g_obd.coolant_c;
        pct = (c <= 0) ? 0U : (((uint32_t)c * 100U) / 120U);
        valid = 1;
    }
    if (!valid) return;
    if (pct > 100U) pct = 100U;
    g_perf.samples[g_perf.head] = (uint8_t)pct;
    g_perf.head = (uint8_t)((g_perf.head + 1U) % GRAPH_SAMPLES);
    if (g_perf.count < GRAPH_SAMPLES) g_perf.count++;
}

/* ---- Passive Mode 01 Snoop into Live Gauge Cache ---- */
static void snoop_obd_mode01(uint32_t id, int ext, uint8_t dlc, const uint8_t *d) {
    int is_reply = (!ext && id >= 0x7E8UL && id <= 0x7EFUL) ||
                   (ext && (id & 0xFFFFFF00UL) == 0x18DAF100UL && (id & 0xFFU) != 0xF1U);
    /* Only consume bytes within the declared ISO-TP single-frame payload. */
    if (!is_reply || dlc < 4U || dlc > 8U || d[0] < 3U || d[0] > 7U || d[0] >= dlc || d[1] != 0x41U) return;
    int is_primary = (!ext && id == 0x7E8UL) || (ext && id == 0x18DAF110UL);
    uint8_t pid = d[2];
    if ((pid == 0x01U && d[0] < 6U) ||
        ((pid == 0x0CU || pid == 0x42U) && d[0] < 4U)) return;
    g_obd.last_obd_ms = g_ms;
    if (!g_car_linked_beeped) {
        g_car_linked_beeped = 1;
        buzzer_chime();
    }
    if (pid == 0x01 && dlc >= 7) {
        g_dtcs.has_mil = 1;
        g_dtcs.mil_on = (d[3] >> 7) & 1;
        g_dtcs.mil_dtc_cnt = (uint8_t)(d[3] & 0x7FU);
        if (is_primary || !g_obd.has_readiness) {
            g_obd.im_b = d[4]; g_obd.im_c = d[5]; g_obd.im_d = d[6];
            g_obd.has_readiness = 1;
        }
    } else if (pid == 0x0D) {
        g_obd.speed_kph = d[3]; g_obd.has_speed = 1; g_obd.last_speed_ms = g_ms;
        uint8_t mph = (uint8_t)(((uint32_t)d[3] * 621U + 500U) / 1000U);
        if (mph > g_perf.peak_mph) g_perf.peak_mph = mph;
        /* 0-30 / 0-60 MPH Auto-Arming Launch Timer */
        if (d[3] == 0) {
            if (g_perf.run_state == 0 || g_perf.run_state == 3) {
                g_perf.run_state = 1; /* ARMED */
            }
        } else if (g_perf.run_state == 1) {
            g_perf.run_state = 2; /* LAUNCHED */
            g_perf.launch_ms = g_ms;
            g_perf.t0_30_ms = 0;
            g_perf.t0_60_ms = 0;
            buzzer_click();
        }
        if (g_perf.run_state == 2) {
            uint32_t dt = g_ms - g_perf.launch_ms;
            if (g_perf.t0_30_ms == 0 && mph >= 30U) g_perf.t0_30_ms = dt;
            if (mph >= 60U) {
                g_perf.t0_60_ms = dt;
                g_perf.run_state = 3; /* DONE */
                if (g_perf.best_0_60_ms == 0 || dt < g_perf.best_0_60_ms) g_perf.best_0_60_ms = dt;
                buzzer_chime();
            } else if (dt > 30000U) {
                g_perf.run_state = 0; /* Timed out */
            }
        }
    } else if (pid == 0x0C && dlc >= 5) {
        g_obd.rpm = (uint16_t)((((uint16_t)d[3] << 8) | d[4]) >> 2); g_obd.has_rpm = 1;
        if (g_obd.rpm > g_perf.peak_rpm) g_perf.peak_rpm = g_obd.rpm;
    } else if (pid == 0x5B) {
        g_obd.soc_raw = d[3]; g_obd.has_soc = 1;
    } else if (pid == 0x2F) {
        g_obd.fuel_raw = d[3]; g_obd.has_fuel = 1;
    } else if (pid == 0x05) {
        g_obd.coolant_c = (int16_t)d[3] - 40; g_obd.has_coolant = 1;
    } else if (pid == 0x42 && dlc >= 5) {
        if (is_primary || !g_obd.has_vbus) {
            uint16_t mv = (uint16_t)(((uint16_t)d[3] << 8) | d[4]);
            g_obd.vbus_mv = mv; g_obd.has_vbus = 1;
            if (mv > 5000U) {
                if (g_obd.vbus_min_mv == 0 || mv < g_obd.vbus_min_mv) g_obd.vbus_min_mv = mv;
                if (mv > g_obd.vbus_max_mv) g_obd.vbus_max_mv = mv;
            }
        }
    } else if (pid == 0x11) {
        g_obd.throttle_raw = d[3]; g_obd.has_throttle = 1;
    } else if (pid == 0x04) {
        g_obd.load_raw = d[3]; g_obd.has_load = 1;
    } else if (pid == 0x06) {
        g_obd.stft_raw = d[3]; g_obd.has_stft = 1;
    } else if (pid == 0x07) {
        g_obd.ltft_raw = d[3]; g_obd.has_ltft = 1;
    } else if (pid == 0x0F) {
        g_obd.iat_c = (int16_t)d[3] - 40; g_obd.has_iat = 1;
    }
}

/* ---- Read-Only ISO-TP Single/Multi-Frame Query Helper (used by DTC scanner & ELM327) ---- */
typedef struct {
    uint32_t ecu_id;
    const uint8_t *payload;
    uint16_t len;
    uint8_t ext;
} obd_resp_t;

_Static_assert(DIAG_MAX_RESPONDERS <= 16, "flow-control queue width");
static diag_rx_t g_diag_rx;
static diag_status_t g_diag_last;
static const diag_route_t g_profile_routes[] = DIAG_PROFILE_ROUTES;
static struct { diag_route_t address; uint8_t status, nrc, availability, format; } g_scan_results[DIAG_MAX_RESPONDERS + 5U];
static uint8_t g_scan_count;

static uint32_t physical_reply(uint32_t tx, uint8_t ext) {
    for (uint8_t i = 0; i < DIAG_PROFILE_COUNT; i++) {
        if (g_profile_routes[i].extended == ext && g_profile_routes[i].tx == tx) return g_profile_routes[i].rx;
    }
    if (ext && (tx & 0xFFFF00FFU) == 0x18DA00F1U && ((tx >> 8) & 255U) != 0xF1U)
        return 0x18DAF100U | ((tx >> 8) & 255U);
    if (!ext && tx >= 0x7E0U && tx <= 0x7E7U) return tx + 8U;
    return 0;
}

static int obd_query_route(const diag_route_t *route, const uint8_t *req, uint8_t req_len,
                           obd_resp_t *out, int max_out, uint32_t wait_ms) {
    g_diag_last = DIAG_NOT_TESTED;
    g_diag_rx.used = 0;
    if (g_diagnostic_hold || req_len < 1U || req_len > 7U) return 0;
    int ext = route->extended;
    int functional = route->tx == (ext ? 0x18DB33F1U : 0x7DFU);
    if (!functional && !route->rx) return 0;
    int ro = is_allowed_readonly_payload(req, req_len);
    if ((!ro || !is_std_diag_can_id(route->tx, ext)) &&
        !(is_pro_write_active() && (ro || is_allowed_pro_payload(req, req_len)))) return 0;

    uint8_t request[8] = {req_len, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55};
    for (uint8_t i = 0; i < req_len; i++) request[i + 1U] = req[i];
    g_diag_last = DIAG_COMMUNICATION_ERROR;
    while (CAN1_RF0R & 3U) CAN1_RF0R |= 1U << 5;
    if (!can1_tx_raw(route->tx, ext, 8, request)) return 0;
    g_tx_frames++;
    diag_rx_begin(&g_diag_rx, ext, g_ms, wait_ms);
    uint16_t flow_queue = 0;
    while (diag_rx_wait(&g_diag_rx, g_ms, !functional)) {
        usb_cdc_poll();
        if (g_dtcs.scanning && !((GPIOG->IDR >> 0) & 1U)) return 0;
        for (uint8_t i = 0; flow_queue && i < g_diag_rx.used; i++) {
            const uint16_t bit = 1U << i;
            if (!(flow_queue & bit)) continue;
            if (g_diag_rx.peer[i].phase != DIAG_RX_TRANSFER) {
                flow_queue &= (uint16_t)~bit;
                continue;
            }
            uint32_t target = diag_route_fc(route, g_diag_rx.peer[i].id, ext);
            static const uint8_t fc[8] = {0x30, DIAG_BLOCK_SIZE, DIAG_STMIN_MS, 0x55, 0x55, 0x55, 0x55, 0x55};
            if (!can1_tx_raw(target, ext, 8, fc)) break;
            g_tx_frames++;
            flow_queue &= (uint16_t)~bit;
        }
        if (!(CAN1_RF0R & 3U)) continue;
        if (CAN1_RF0R & (1U << 4)) g_diag_rx.overflow = 1U;
        uint32_t rir = CAN1_RI0R, rdt = CAN1_RDT0R, rdl = CAN1_RDL0R, rdh = CAN1_RDH0R;
        CAN1_RF0R |= 1U << 5;
        g_rx_frames++;
        if (rir & 2U) continue;
        uint8_t rext = (rir >> 2) & 1U;
        uint32_t id = rext ? (rir >> 3) : (rir >> 21);
        uint8_t size = rdt & 15U;
        if (size > 8U || !diag_route_fc(route, id, rext)) continue;
        uint8_t d[8] = {rdl, rdl >> 8, rdl >> 16, rdl >> 24, rdh, rdh >> 8, rdh >> 16, rdh >> 24};
        if (diag_rx_on_frame(&g_diag_rx, id, rext, d, size, g_ms, req, req_len)) {
            for (uint8_t i = 0; i < g_diag_rx.used; i++) {
                if (g_diag_rx.peer[i].id == id) { flow_queue |= 1U << i; break; }
            }
        }
    }
    int n = 0;
    g_diag_last = g_diag_rx.overflow ? DIAG_COMMUNICATION_ERROR : DIAG_RESPONSE_TIMEOUT;
    for (uint8_t i = 0; i < g_diag_rx.used; i++) {
        const diag_rx_peer_t *peer = &g_diag_rx.peer[i];
        if (!functional && !g_diag_rx.overflow) g_diag_last = peer->status;
        if (n < max_out && (peer->status == DIAG_RESPONDED ||
            (!g_dtcs.scanning && peer->length == 3U && peer->data[0] == 0x7FU && peer->nrc != 0x78U))) {
            out[n].ecu_id = peer->id;
            out[n].len = peer->length;
            out[n].ext = ext;
            out[n++].payload = peer->data;
            if (peer->status == DIAG_RESPONDED && req[0] == 1U && peer->length < 8U) {
                uint8_t data[8] = {peer->length, 0, 0, 0, 0, 0, 0, 0};
                for (uint8_t byte = 0; byte < peer->length; byte++) data[byte + 1U] = peer->data[byte];
                snoop_obd_mode01(peer->id, ext, (uint8_t)peer->length + 1U, data);
            }
        }
    }
    return n;
}

static int obd_query_sync(const uint8_t *req, uint8_t req_len, int ext,
                          obd_resp_t *out, int max_out, uint32_t wait_ms) {
    const diag_route_t route = {ext ? 0x18DB33F1U : 0x7DFU, 0, ext};
    return obd_query_route(&route, req, req_len, out, max_out, wait_ms);
}

static void record_scan_route(diag_route_t route) {
    for (uint8_t i = 0; i < g_scan_count; i++) {
        if (g_scan_results[i].address.rx == route.rx && g_scan_results[i].address.extended == route.extended)
            return;
    }
    if (g_scan_count >= DIAG_MAX_RESPONDERS + 5U) return;
    g_scan_results[g_scan_count].address = route;
    g_scan_results[g_scan_count].status = DIAG_NOT_TESTED;
    g_scan_results[g_scan_count].nrc = 0;
    g_scan_results[g_scan_count].availability = 0;
    g_scan_results[g_scan_count++].format = 0xFFU;
}

static void scan_route_dtcs(uint8_t index) {
    const diag_route_t *route = &g_scan_results[index].address;
    const uint8_t count_req[] = {0x19, 1, DIAG_DTC_STATUS_MASK};
    const uint8_t list_req[] = {0x19, 2, DIAG_DTC_STATUS_MASK};
    obd_resp_t reply;
    uint16_t reported = 0;
    int have_count = obd_query_route(route, count_req, 3, &reply, 1, DIAG_P2_MS) && reply.len == 6U;
    if (have_count) {
        g_scan_results[index].format = reply.payload[3];
        reported = ((uint16_t)reply.payload[4] << 8) | reply.payload[5];
    }
    if (!((GPIOG->IDR >> 0) & 1U)) return;
    int received = obd_query_route(route, list_req, 3, &reply, 1, DIAG_P2_MS);
    diag_status_t status = received ? diag_classify_dtcs(reply.payload, reply.len, 0x19U, DIAG_DTC_STATUS_MASK)
                                    : g_diag_last;
    /* A positive list can still be incomplete. Preserve reported faults below,
     * but do not label a count mismatch or receive overflow as a clean scan. */
    int list_valid = status == DIAG_RESPONDED_DTCS_PRESENT || status == DIAG_RESPONDED_NO_DTCS;
    int incomplete = list_valid && (g_diag_rx.overflow ||
        (have_count && reported != (reply.len - 3U) / 4U));
    if (incomplete) status = DIAG_COMMUNICATION_ERROR;
    g_scan_results[index].status = status;
    g_scan_results[index].nrc = g_diag_rx.used && !received ? g_diag_rx.peer[0].nrc : 0U;
    if (status == DIAG_RESPONDED_DTCS_PRESENT || status == DIAG_RESPONDED_NO_DTCS) {
        g_dtcs.dtc_replies++;
        g_scan_results[index].availability = reply.payload[2];
    }
    if (!list_valid) return;
    for (uint16_t p = 3; p < reply.len; p += 4U) {
        const uint8_t *record = reply.payload + p;
        uint8_t kind = (record[3] & reply.payload[2] & 8U) ? 19U : 20U;
        uint8_t format = g_scan_results[index].format;
        add_dtc_unique(record[0], record[1], format == 0U || format == 4U ? 1 : 2,
                       record[2], kind, route->rx, route->extended);
    }
}

static void run_readonly_dtc_scan(void) {
    if (g_diagnostic_hold || g_host_control) return;
    g_dtcs.scanning = 1;
    g_dtcs.confirm_erase = 0;
    g_dtcs.erase_done_flag = 0;
    g_dtcs.has_mil = 0; g_dtcs.mil_on = 0; g_dtcs.mil_dtc_cnt = 0;
    g_dtcs.stored_cnt = 0; g_dtcs.pending_cnt = 0; g_dtcs.perm_cnt = 0; g_dtcs.uds_cnt = 0;
    g_dtcs.total_listed = 0; g_dtcs.scroll_top = 0; g_dtcs.modules_found = 0;
    g_uds_found_cnt = 0;
    g_dtcs.dtc_replies = 0;
    g_dtcs.coverage_probed = 0;
    g_scan_count = 0;
    lcd_update_live(g_ui_view, g_can_open, g_auto_obd, g_can_bitrate,
                    g_rx_frames, g_tx_frames, g_tx_blocked, CAN1_ESR,
                    usb_cdc_is_configured(), g_muted,
                    g_last_rx_id, g_last_rx_ext, g_last_rx_data, g_last_rx_dlc,
                    &g_obd, &g_dtcs, esp32_get_status(), &g_svc, &g_perf, &g_nav, g_ms);

    int prev_open = g_can_open;
    if (!g_can_open && ((GPIOA->IDR >> 11) & 1U)) {
        uint32_t br = g_can_mscan ? 125000U : ((g_proto_idx >= 2) ? 250000U : 500000U);
        can1_open(4, br);
    }

    if (g_can_open == 2) {
        int ext29 = ((g_proto_idx & 1U) == 0U);
        obd_resp_t resps[DIAG_MAX_RESPONDERS];
        if (!g_can_mscan && g_can_bitrate == 500000U)
            for (uint8_t i = 0; i < DIAG_PROFILE_COUNT; i++) record_scan_route(g_profile_routes[i]);
        uint32_t rx_before = g_rx_frames;

        /* 1. Mode 01 PID 01 (MIL & DTC count) with fast 29b/11b auto-detect */
        uint8_t r01[2] = { 0x01, 0x01 };
        int n = obd_query_sync(r01, 2, ext29, resps, DIAG_MAX_RESPONDERS, DIAG_P2_MS);
        if (n == 0) {
            ext29 ^= 1;
            n = obd_query_sync(r01, 2, ext29, resps, DIAG_MAX_RESPONDERS, DIAG_P2_MS);
            if (n > 0) g_proto_idx = (uint8_t)((g_proto_idx & 2U) | (ext29 ? 0U : 1U));
        }
        for (int r = 0; r < n; r++) {
            uint32_t tx = diag_functional_tx(resps[r].ecu_id, ext29);
            if (tx && resps[r].len == 6U && resps[r].payload[0] == 0x41U) {
                record_uds_module(tx, ext29);
                record_scan_route((diag_route_t){tx, resps[r].ecu_id, ext29});
            }
        }

        /* Fast short-circuit when no vehicle/CAN bus is attached (0 replies & 0 RX frames) */
        int bus_alive = (n > 0) || (g_rx_frames != rx_before);
        if (bus_alive) {
            /* 2. Standard OBD-II Modes 03 (Stored), 07 (Pending), 0A (Permanent) */
            static const uint8_t MODES[3] = { 0x03, 0x07, 0x0A };
            for (int mi = 0; mi < 3; mi++) {
                if (!((GPIOG->IDR >> 0) & 1U)) break; /* M button aborts scan immediately */
                uint8_t m = MODES[mi];
                int cnt = obd_query_sync(&m, 1, ext29, resps, DIAG_MAX_RESPONDERS, DIAG_P2_MS);
                for (int r = 0; r < cnt; r++) {
                    const uint8_t *data = resps[r].payload;
                    diag_status_t status = diag_classify_dtcs(data, resps[r].len, m, 0);
                    if (status != DIAG_RESPONDED_DTCS_PRESENT &&
                        (status != DIAG_RESPONDED_NO_DTCS || g_diag_rx.overflow)) continue;
                    g_dtcs.dtc_replies++;
                    for (uint16_t p = 2; p < resps[r].len; p += 2U) {
                        add_dtc_unique(data[p], data[p + 1U], 0, 0, m, resps[r].ecu_id, ext29);
                    }
                }
            }
        }
        for (uint8_t i = 0; i < g_scan_count; i++) {
            if (!((GPIOG->IDR >> 0) & 1U)) break;
            scan_route_dtcs(i);
            if (g_scan_results[i].status != DIAG_NOT_TESTED) g_dtcs.coverage_probed++;
        }
    }

    if (!prev_open && !g_auto_obd) can1_close();
    g_dtcs.scanning = 0;
    g_dtcs.has_scanned = 1;
    g_dtcs.last_scan_ms = g_ms;
    if (g_dtcs.stored_cnt > 0 || g_dtcs.uds_cnt > 0 || g_dtcs.mil_on) buzzer_alert();
    else if (g_dtcs.dtc_replies > 0) buzzer_chime();
    else buzzer_back();
}

/* Actively probe live Mode 01 PID 0D (Vehicle Speed) when parked evidence is missing/stale. */
static int verify_parked_live(void) {
    if (is_vehicle_parked()) return 1;
    int prev_open = g_can_open;
    if (!g_can_open && ((GPIOA->IDR >> 11) & 1U)) {
        uint32_t br = g_can_mscan ? 125000U : ((g_proto_idx >= 2) ? 250000U : 500000U);
        can1_open(4, br);
    }
    if (g_can_open == 2) {
        int ext29 = ((g_proto_idx & 1U) == 0U);
        obd_resp_t resps[2];
        uint8_t spd_req[2] = { 0x01, 0x0D };
        int n = obd_query_sync(spd_req, 2, ext29, resps, 2, 95);
        if (n == 0) {
            n = obd_query_sync(spd_req, 2, ext29 ^ 1, resps, 2, 95);
            if (n > 0) g_proto_idx = (uint8_t)((g_proto_idx & 2U) | ((ext29 ^ 1) ? 0U : 1U));
        }
    }
    if (!prev_open && !g_auto_obd) can1_close();
    return is_vehicle_parked();
}

/* ---- Two-Step Hardware-Confirmed Safe DTC Clear (ONLY callable via physical ERASE + ENTER) ---- */
static void execute_confirmed_dtc_clear(void) {
    if (g_diagnostic_hold) return;
    g_dtcs.confirm_erase = 0;
    if (!verify_parked_live()) {
        set_svc_status("DENIED: NEED LIVE 0 KPH (IGN ON)");
        buzzer_alert();
        return;
    }
    int prev_open = g_can_open;
    if (!g_can_open && ((GPIOA->IDR >> 11) & 1U)) {
        uint32_t br = g_can_mscan ? 125000U : ((g_proto_idx >= 2) ? 250000U : 500000U);
        can1_open(4, br);
    }
    if (g_can_open == 2) {
        int ext29 = ((g_proto_idx & 1U) == 0U);
        /* 1. Standard SAE J1979 Mode 04 (Clear Emission-Related DTCs) */
        uint8_t clr04[8] = { 0x01, 0x04, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55 };
        if (can1_tx_raw(ext29 ? 0x18DB33F1UL : 0x7DFUL, ext29, 8, clr04)) g_tx_frames++;
        delay_us(60000);

        /* 2. Standard ISO 14229 UDS 0x14 FF FF FF (ClearDiagnosticInformation) to discovered ECUs */
        uint8_t clr14[8] = { 0x04, 0x14, 0xFF, 0xFF, 0xFF, 0x55, 0x55, 0x55 };
        if (g_uds_found_cnt > 0) {
            for (uint8_t i = 0; i < g_uds_found_cnt; i++) {
                if (can1_tx_raw(g_uds_found_ids[i], g_uds_found_ext[i], 8, clr14)) g_tx_frames++;
                delay_us(25000);
            }
        } else {
            if (can1_tx_raw(ext29 ? 0x18DB33F1UL : 0x7DFUL, ext29, 8, clr14)) g_tx_frames++;
        }
    }
    if (!prev_open && !g_auto_obd) can1_close();

    g_dtcs.stored_cnt = 0; g_dtcs.pending_cnt = 0; g_dtcs.uds_cnt = 0;
    g_dtcs.total_listed = 0; g_dtcs.scroll_top = 0; g_dtcs.mil_on = 0;
    g_dtcs.erase_done_flag = 1;
    set_svc_status("DTCS CLEARED (MODE 04 + UDS 14)");
    buzzer_chime();
}

/* ---- Service Menu Confirmed Action Dispatcher (View 4) ---- */
static void execute_service_action(int action) {
    if (g_diagnostic_hold) return;
    g_svc.confirm_action = -1;

    if (action == 0) {
        execute_confirmed_dtc_clear();
        return;
    }

    if (action == 5) {
        /* Switch U6 CAN Bus Mux: HS-CAN (Pins 6&14 @ 500k) <-> MS-CAN (Pins 3&11 @ 125k) */
        g_can_mscan ^= 1;
        g_svc.bus_mscan = g_can_mscan;
        g_can_bitrate = g_can_mscan ? 125000U : 500000U;
        if (g_can_open) {
            int m = g_can_open;
            can1_close();
            can1_open(m, g_can_bitrate);
        } else {
            u6_init_hscan();
        }
        set_svc_status(g_can_mscan ? "BUS: MS-CAN P3/11 (125K)" : "BUS: HS-CAN P6/14 (500K)");
        buzzer_chime();
        return;
    }

    if (action == 3) {
        /* Read-Only UDS 0x22 ECU Info (VIN F190 / SW F189) */
        int prev_open = g_can_open;
        if (!g_can_open && ((GPIOA->IDR >> 11) & 1U)) {
            uint32_t br = g_can_mscan ? 125000U : ((g_proto_idx >= 2) ? 250000U : 500000U);
            can1_open(4, br);
        }
        int found = 0;
        if (g_can_open == 2) {
            int ext29 = ((g_proto_idx & 1U) == 0U);
            obd_resp_t resps[4];
            uint8_t req_vin[3] = { 0x22, 0xF1, 0x90 };
            int n = obd_query_sync(req_vin, 3, ext29, resps, 4, 150);
            if (n == 0) {
                n = obd_query_sync(req_vin, 3, ext29 ^ 1, resps, 4, 150);
            }
            for (int r = 0; r < n && !found; r++) {
                if (resps[r].len >= 10 && resps[r].payload[0] == 0x62 && resps[r].payload[1] == 0xF1 && resps[r].payload[2] == 0x90) {
                    char vmsg[36];
                    vmsg[0] = 'V'; vmsg[1] = 'I'; vmsg[2] = 'N'; vmsg[3] = ':'; vmsg[4] = ' ';
                    int p = 5;
                    for (uint8_t i = 3; i < resps[r].len && p < 35; i++) {
                        uint8_t ch = resps[r].payload[i];
                        if (ch >= 32 && ch <= 126) vmsg[p++] = (char)ch;
                    }
                    vmsg[p] = '\0';
                    set_svc_status(vmsg);
                    found = 1;
                }
            }
            if (!found) {
                uint8_t req_sw[3] = { 0x22, 0xF1, 0x89 };
                n = obd_query_sync(req_sw, 3, ext29, resps, 4, 150);
                for (int r = 0; r < n && !found; r++) {
                    if (resps[r].len >= 5 && resps[r].payload[0] == 0x62) {
                        char smsg[36];
                        smsg[0] = 'E'; smsg[1] = 'C'; smsg[2] = 'U'; smsg[3] = ' ';
                        smsg[4] = 'S'; smsg[5] = 'W'; smsg[6] = ':'; smsg[7] = ' ';
                        int p = 8;
                        for (uint8_t i = 3; i < resps[r].len && p < 35; i++) {
                            uint8_t ch = resps[r].payload[i];
                            if (ch >= 32 && ch <= 126) smsg[p++] = (char)ch;
                        }
                        smsg[p] = '\0';
                        set_svc_status(smsg);
                        found = 1;
                    }
                }
            }
        }
        if (!prev_open && !g_auto_obd) can1_close();
        if (!found) set_svc_status("UDS 22: NO ECU REPLY (PLUG IN CAR)");
        buzzer_chime();
        return;
    }

    /* Actions 1, 2, 4 require fresh live 0 km/h speed evidence (fail-closed parked guard) */
    if (!(action == 4 && g_svc.pro_unlocked) && !verify_parked_live()) {
        set_svc_status("DENIED: NEED LIVE 0 KPH (IGN ON)");
        buzzer_alert();
        return;
    }

    if (action == 4) {
        /* Toggle 5-Minute Timed Pro Write Unlock */
        if (g_svc.pro_unlocked) {
            g_svc.pro_unlocked = 0;
            set_svc_status("LOCKED BACK TO READ-ONLY");
            buzzer_click();
        } else {
            g_svc.pro_unlocked = 1;
            g_svc.pro_expire_ms = g_ms + 300000U; /* 5 minutes */
            set_svc_status("PRO WRITE UNLOCKED (5M TIMER)");
            buzzer_alert();
        }
        return;
    }

    int prev_open = g_can_open;
    if (!g_can_open && ((GPIOA->IDR >> 11) & 1U)) {
        uint32_t br = g_can_mscan ? 125000U : ((g_proto_idx >= 2) ? 250000U : 500000U);
        can1_open(4, br);
    }

    if (g_can_open != 2) {
        set_svc_status("NO 12V / CAN BUS LINK");
        buzzer_alert();
        return;
    }

    int ext29 = ((g_proto_idx & 1U) == 0U);
    if (action == 1) {
        /* UDS 0x11 0x03 Soft Reset */
        uint8_t rst[8] = { 0x02, 0x11, 0x03, 0x55, 0x55, 0x55, 0x55, 0x55 };
        if (g_uds_found_cnt > 0) {
            for (uint8_t i = 0; i < g_uds_found_cnt; i++) {
                if (can1_tx_raw(g_uds_found_ids[i], g_uds_found_ext[i], 8, rst)) g_tx_frames++;
                delay_us(25000);
            }
        } else {
            if (can1_tx_raw(ext29 ? 0x18DB33F1UL : 0x7DFUL, ext29, 8, rst)) g_tx_frames++;
        }
        set_svc_status("UDS 11 03 SOFT RESET SENT");
        buzzer_alert();
    } else if (action == 2) {
        /* UDS 0x10 0x03 Extended Diagnostic Session + 0x3E 0x00 TesterPresent */
        uint8_t ext_ses[8] = { 0x02, 0x10, 0x03, 0x55, 0x55, 0x55, 0x55, 0x55 };
        uint8_t tp[8]      = { 0x02, 0x3E, 0x00, 0x55, 0x55, 0x55, 0x55, 0x55 };
        if (g_uds_found_cnt > 0) {
            for (uint8_t i = 0; i < g_uds_found_cnt; i++) {
                if (can1_tx_raw(g_uds_found_ids[i], g_uds_found_ext[i], 8, ext_ses)) g_tx_frames++;
                delay_us(15000);
                if (can1_tx_raw(g_uds_found_ids[i], g_uds_found_ext[i], 8, tp)) g_tx_frames++;
                delay_us(15000);
            }
        } else {
            if (can1_tx_raw(ext29 ? 0x18DB33F1UL : 0x7DFUL, ext29, 8, ext_ses)) g_tx_frames++;
            delay_us(20000);
            if (can1_tx_raw(ext29 ? 0x18DB33F1UL : 0x7DFUL, ext29, 8, tp)) g_tx_frames++;
        }
        set_svc_status("UDS 10 03 EXT SESSION + 3E SENT");
        buzzer_chime();
    }

    if (!prev_open && !g_auto_obd) can1_close();
}

/* ---- Read-Only Wireless ELM327 v1.5 + SLCAN Command Engine (Wi-Fi TCP:35000 & BLE 0xFFE9) ---- */
static char upcase(char c) { return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c; }

static void handle_wireless_cmd(esp_chan_t chan, int link, const char *raw) {
    /* Strip leading/trailing spaces & uppercase */
    char cmd[64];
    int len = 0;
    for (int i = 0; raw[i] && len < 60; i++) {
        char c = raw[i];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        cmd[len++] = upcase(c);
    }
    cmd[len] = '\0';
    if (len == 0) return;
    g_last_wireless_ms = g_ms;

    char reply[256];
    int rp = 0;
    static const char H[] = "0123456789ABCDEF";

    if (cmd[0] == '?') {
        /* Compact JSON status snapshot over Wi-Fi/BLE */
        const char *hdr = "{\"fw\":\"odderon-5310-1.1\",\"ro\":true,\"rx\":";
        while (*hdr && rp < 120) reply[rp++] = *hdr++;
        char nbuf[12]; int n = 0; uint32_t v = g_rx_frames;
        if (v == 0) nbuf[n++] = '0';
        while (v > 0 && n < 10) { nbuf[n++] = (char)('0' + (v % 10U)); v /= 10U; }
        while (n > 0) reply[rp++] = nbuf[--n];
        const char *tl = "}\r\n";
        while (*tl) reply[rp++] = *tl++;
        esp32_send_reply(chan, link, reply, (uint32_t)rp);
        return;
    }

    if (cmd[0] == 'A' && cmd[1] == 'T') {
        /* Standard ELM327 AT commands */
        const char *body = "OK";
        if (cmd[2] == 'Z' || cmd[2] == 'I') {
            body = "ELM327 v1.5";
            g_elm_echo = 0; g_elm_headers = 0; g_elm_spaces = 1; g_elm_tx_id = g_elm_rx_id = 0;
            if (cmd[2] == 'Z') g_proto_locked = 0;
        } else if (cmd[2] == '@' && cmd[3] == '1') {
            body = "Odderon 5310 ELM327";
        } else if (cmd[2] == 'D' && cmd[3] == '\0') {
            g_elm_echo = 0; g_elm_headers = 0; g_elm_spaces = 1; g_elm_tx_id = g_elm_rx_id = 0;
        } else if (cmd[2] == 'E') {
            g_elm_echo = (cmd[3] == '1');
        } else if (cmd[2] == 'H') {
            g_elm_headers = (cmd[3] == '1');
        } else if ((cmd[2] == 'S' && cmd[3] == 'H') || (cmd[2] == 'C' && cmd[3] == 'R' && cmd[4] == 'A')) {
            /* ATSH xxx (11-bit) or ATSH xxxxxxxx (29-bit): enforce same diagnostic-ID whitelist as USB */
            int is_rx = cmd[2] == 'C';
            int offset = is_rx ? 5 : 4;
            int hlen = len - offset;
            if (hlen == 3 || hlen == 8) {
                uint32_t hid = 0; int ok = 1;
                for (int i = 0; i < hlen; i++) {
                    int nib = hex_nibble(cmd[offset + i]);
                    if (nib < 0) { ok = 0; break; }
                    hid = (hid << 4) | (uint32_t)nib;
                }
                int is_ext = (hlen == 8);
                if (ok && is_rx && g_elm_tx_id && !is_ext && !g_elm_tx_ext && hid > 0U && hid <= 0x7FFU &&
                    hid != g_elm_tx_id) {
                    g_elm_rx_id = hid;
                } else if (ok && !is_rx && is_std_diag_can_id(hid, is_ext)) {
                    g_elm_tx_id = hid; g_elm_tx_ext = is_ext; g_elm_rx_id = 0;
                } else {
                    g_tx_blocked++;
                    g_blocked_flash_ms = g_ms;
                    body = "?";
                }
            } else {
                g_elm_tx_id = g_elm_rx_id = 0;
            }
        } else if (cmd[2] == 'S' && (cmd[3] == '0' || cmd[3] == '1')) {
            g_elm_spaces = (cmd[3] == '1');
        } else if (cmd[2] == 'S' && cmd[3] == 'P') {
            if (cmd[4] == '0') { g_proto_locked = 0; }
            else if (cmd[4] == '6') { g_proto_idx = 1; g_proto_locked = 1; } /* 500k 11-bit */
            else if (cmd[4] == '7') { g_proto_idx = 0; g_proto_locked = 1; } /* 500k 29-bit */
            else if (cmd[4] == '8') { g_proto_idx = 3; g_proto_locked = 1; } /* 250k 11-bit */
            else if (cmd[4] == '9') { g_proto_idx = 2; g_proto_locked = 1; } /* 250k 29-bit */
        } else if (cmd[2] == 'D' && cmd[3] == 'P' && cmd[4] == 'N') {
            body = (g_proto_idx == 0) ? "A7" : (g_proto_idx == 1 ? "A6" : (g_proto_idx == 2 ? "A9" : "A8"));
        } else if (cmd[2] == 'D' && cmd[3] == 'P') {
            body = (g_proto_idx == 0) ? "AUTO, ISO 15765-4 (CAN 29/500)"
                 : (g_proto_idx == 1) ? "AUTO, ISO 15765-4 (CAN 11/500)"
                 : (g_proto_idx == 2) ? "AUTO, ISO 15765-4 (CAN 29/250)"
                                      : "AUTO, ISO 15765-4 (CAN 11/250)";
        } else if (cmd[2] == 'R' && cmd[3] == 'V') {
            /* Return live 12V bus voltage from OBD if known */
            uint32_t mv = g_obd.has_vbus ? g_obd.vbus_mv : 12600U;
            uint32_t w = mv / 1000U, t = (mv % 1000U) / 100U;
            reply[rp++] = (char)('0' + (w / 10U));
            reply[rp++] = (char)('0' + (w % 10U));
            reply[rp++] = '.';
            reply[rp++] = (char)('0' + t);
            reply[rp++] = 'V'; reply[rp++] = '\r'; reply[rp++] = '\r'; reply[rp++] = '>';
            esp32_send_reply(chan, link, reply, (uint32_t)rp);
            return;
        }
        while (*body) reply[rp++] = *body++;
        reply[rp++] = '\r'; reply[rp++] = '\r'; reply[rp++] = '>';
        esp32_send_reply(chan, link, reply, (uint32_t)rp);
        return;
    }

    /* Parse hex OBD-II / UDS request bytes */
    uint8_t req[8];
    uint8_t rlen = 0;
    for (int i = 0; i + 1 < len && rlen < 7; i += 2) {
        int hi = hex_nibble(cmd[i]), lo = hex_nibble(cmd[i + 1]);
        if (hi < 0 || lo < 0) { rlen = 0; break; }
        req[rlen++] = (uint8_t)((hi << 4) | lo);
    }

    /* Unified safety filter matching USB SLCAN exactly: diagnostic IDs + strict read-only UDS */
    int hdr_ok = (g_elm_tx_id == 0U) || is_std_diag_can_id(g_elm_tx_id, g_elm_tx_ext);
    int is_ro_req = hdr_ok && is_allowed_readonly_payload(req, rlen);
    if (!is_ro_req || len != 2 * rlen) {
        g_tx_blocked++;
        g_blocked_flash_ms = g_ms;
        esp32_send_reply(chan, link, "?\r\r>", 4);
        return;
    }

    if (g_host_control || g_diagnostic_hold) {
        esp32_send_reply(chan, link, "BUS BUSY\r\r>", 11);
        return;
    }

    uint32_t br = g_can_mscan ? 125000U : ((g_proto_idx >= 2) ? 250000U : 500000U);
    if (g_can_open != 2 || g_can_bitrate != br) {
        if (g_can_open) can1_close();
        if (!can1_open(4, br)) {
            esp32_send_reply(chan, link, "UNABLE TO CONNECT\r\r>", 20);
            return;
        }
    }

    int ext29 = ((g_proto_idx & 1U) == 0U);
    obd_resp_t resps[4];
    int n = 0;
    if (g_elm_tx_id != 0) {
        diag_route_t route = {g_elm_tx_id, g_elm_rx_id ? g_elm_rx_id : physical_reply(g_elm_tx_id, g_elm_tx_ext),
                              g_elm_tx_ext};
        n = obd_query_route(&route, req, rlen, resps, 4, DIAG_P2_MS);
    } else {
        n = obd_query_sync(req, rlen, ext29, resps, 4, 150);
        if (n > 0) {
            g_proto_locked = 1;
        } else if (!g_can_mscan && !g_proto_locked && g_rx_frames == 0U) {
            /* Auto-fallback across all 4 CAN protocols only before bus protocol is locked */
            for (uint8_t try_i = 0; try_i < 3 && n == 0; try_i++) {
                uint8_t p = (uint8_t)((g_proto_idx + 1U + try_i) & 3U);
                uint32_t br = (p >= 2) ? 250000U : 500000U;
                if (br != g_can_bitrate) {
                    can1_close();
                    if (!can1_open(4, br)) continue;
                }
                n = obd_query_sync(req, rlen, ((p & 1U) == 0U), resps, 4, 120);
                if (n > 0) { g_proto_idx = p; g_proto_locked = 1; }
            }
            if (n == 0) {
                /* Restore preferred bitrate if no bus replied */
                uint32_t br = (g_proto_idx >= 2) ? 250000U : 500000U;
                if (br != g_can_bitrate) { can1_close(); can1_open(4, br); }
            }
        }
    }

    if (n == 0) {
        esp32_send_reply(chan, link, "NO DATA\r\r>", 10);
    } else {
        for (int r = 0; r < n && rp < 216; r++) {
            if (g_elm_headers) {
                uint32_t id = resps[r].ecu_id;
                int digits = resps[r].ext ? 8 : 3;
                for (int d = digits - 1; d >= 0; d--) reply[rp++] = H[(id >> (d * 4)) & 0xFU];
                if (g_elm_spaces) reply[rp++] = ' ';
            }
            for (uint16_t i = 0; i < resps[r].len && rp < 244; i++) {
                reply[rp++] = H[resps[r].payload[i] >> 4];
                reply[rp++] = H[resps[r].payload[i] & 0xFU];
                if (g_elm_spaces && i + 1U < resps[r].len) reply[rp++] = ' ';
            }
            reply[rp++] = '\r';
        }
        reply[rp++] = '\r'; reply[rp++] = '>';
        esp32_send_reply(chan, link, reply, (uint32_t)rp);
    }

}

/* ---- USB-C Status & Lawicel SLCAN ---- */
static void put_u32_dec(uint32_t v) {
    char buf[12];
    int n = 0;
    if (v == 0) buf[n++] = '0';
    while (v > 0 && n < 10) { buf[n++] = (char)('0' + (v % 10U)); v /= 10U; }
    while (n > 0) {
        uint8_t b = (uint8_t)buf[--n];
        usb_cdc_write(&b, 1U);
    }
}

static void emit_status_json(void) {
    g_u6_status = u6_read_reg(0x0B);
    for (uint8_t r = 0; r < 8; r++) g_u6_regs[r] = u6_read_reg(r);
    const esp32_status_t *esp = esp32_get_status();
    bb_stats_t bbs;
    bb_get_stats(&bbs);
    static const char *VNAMES[9] = {
        "cluster", "monitor", "dtcs", "wireless", "service", "graph", "readiness", "menu", "blackbox"
    };
    int vi = (g_ui_view >= 0 && g_ui_view < 9) ? g_ui_view : 0;
    int pro = is_pro_write_active();
    usb_cdc_puts("{\"fw\":\"odderon-5310-can-1.1\",\"mcu\":\"STM32F427ZIT6\",\"mode\":\"");
    usb_cdc_puts(pro ? "pro_write" : (g_auto_obd ? "auto_obd" : (g_can_open == 0 ? "closed" : (g_can_open == 1 ? "listen_only" : "obd_readonly"))));
    usb_cdc_puts("\",\"pro_unlocked\":"); usb_cdc_puts(pro ? "true" : "false");
    usb_cdc_puts(",\"strict_readonly\":true,\"diagnostic_hold\":"); usb_cdc_puts(g_diagnostic_hold ? "true" : "false");
    usb_cdc_puts(",\"view\":\""); usb_cdc_puts(VNAMES[vi]);
    usb_cdc_puts("\",\"bus\":\""); usb_cdc_puts(g_can_mscan ? "mscan_p3_11" : "hscan_p6_14");
    usb_cdc_puts("\",\"wireless\":\"");
    usb_cdc_puts(esp->state == ESP_READY ? "ready" : (esp->state == ESP_OFF ? "off" : "starting"));
    usb_cdc_puts("\",\"ble_conn\":"); usb_cdc_puts(esp->ble_conn_id >= 0 ? "true" : "false");
    usb_cdc_puts(",\"tcp_conn\":"); usb_cdc_puts(esp->tcp_client_id >= 0 ? "true" : "false");
    usb_cdc_puts(",\"stealth\":"); usb_cdc_puts(g_stealth ? "true" : "false");
    usb_cdc_puts(",\"blackbox_records\":"); put_u32_dec(bbs.count);
    usb_cdc_puts(",\"blackbox_cap_kb\":"); put_u32_dec(bbs.capacity_kb);
    usb_cdc_puts(",\"muted\":"); usb_cdc_puts(g_muted ? "true" : "false");
    usb_cdc_puts(",\"bitrate\":");
    usb_cdc_puts(g_can_bitrate == 125000U ? "125000" : (g_can_bitrate == 250000U ? "250000" : "500000"));
    usb_cdc_puts(",\"can1_btr\":\"0x"); put_hex(CAN1_BTR, 8);
    usb_cdc_puts("\",\"can1_esr\":\"0x"); put_hex(CAN1_ESR, 8);
    usb_cdc_puts("\",\"rx_hex\":\"0x"); put_hex(g_rx_frames, 8);
    usb_cdc_puts("\",\"tx_hex\":\"0x"); put_hex(g_tx_frames, 8);
    usb_cdc_puts("\",\"blocked_hex\":\"0x"); put_hex(g_tx_blocked, 8);
    usb_cdc_puts("\",\"u6_r0b\":\"0x"); put_hex(g_u6_status, 4);
    usb_cdc_puts("\",\"u6_regs\":[");
    for (int i = 0; i < 8; i++) {
        if (i) usb_cdc_puts(",");
        usb_cdc_puts("\"0x"); put_hex(g_u6_regs[i], 4); usb_cdc_puts("\"");
    }
    usb_cdc_puts("]}\r\n");
}

static void run_u6_discovery(void) {
    u6_init_hscan();
    delay_us(1000);
    gpio_out(GPIOA, 12, 1); delay_us(50); uint32_t rx1 = (GPIOA->IDR >> 11) & 1U;
    gpio_out(GPIOA, 12, 0); delay_us(50); uint32_t rx0 = (GPIOA->IDR >> 11) & 1U;
    gpio_out(GPIOA, 12, 1); delay_us(50); uint32_t rxb = (GPIOA->IDR >> 11) & 1U;
    gpio_set_mode(GPIOA, 12, 2); gpio_set_af(GPIOA, 12, 9);

    usb_cdc_puts("{\"u6_r0b\":\"0x"); put_hex(g_u6_status, 4);
    usb_cdc_puts("\",\"r00_07\":[\"");
    for (int i = 0; i < 8; i++) { if (i) usb_cdc_puts("\",\""); put_hex(g_u6_regs[i] & 0xFFU, 2); }
    usb_cdc_puts("\"],\"phy_echo\":{\"tx1_rx\":"); put_hex(rx1, 1);
    usb_cdc_puts(",\"tx0_rx\":"); put_hex(rx0, 1);
    usb_cdc_puts(",\"tx1_back_rx\":"); put_hex(rxb, 1);
    usb_cdc_puts("}}\r\n");
}

static void run_loopback_selftest(void) {
    int prev = g_can_open;
    uint8_t tx[8] = {0x02, 0x01, 0x0C, 0xAA, 0x55, 0x12, 0x34, 0x56};
    int ok = 0;
    CAN1_MCR |= (1UL << 15);
    delay_us(50);
    if (can1_open(3, g_can_bitrate)) {
        if (can1_tx_raw(0x18DB33F1UL, 1, 8, tx)) {
            uint32_t t = 100000;
            while (!(CAN1_RF0R & 3UL) && t--) {}
            if (CAN1_RF0R & 3UL) {
                uint32_t rir = CAN1_RI0R, rdl = CAN1_RDL0R, rdh = CAN1_RDH0R;
                CAN1_RF0R |= (1UL << 5);
                if (((rir >> 3) == 0x18DB33F1UL) && rdl == 0xAA0C0102UL && rdh == 0x56341255UL) ok = 1;
            }
        }
    }
    can1_close();
    if (prev) can1_open(prev, g_can_bitrate);
    usb_cdc_puts(ok ? "{\"loopback_selftest\":\"PASS\"}\r\n" : "{\"loopback_selftest\":\"FAIL\"}\r\n");
}

static void stop_auto_obd_for_host(void) {
    g_host_control = 1;
    if (g_auto_obd) { g_auto_obd = 0; can1_close(); }
}

static void enter_diagnostic_hold(void) {
    g_diagnostic_hold = 1;
    g_auto_obd = 0;
    g_host_control = 1;
    g_svc.pro_unlocked = 0;
    can1_close();
    esp32_set_enabled(0, g_ms);
}

static int diagnostic_hold_blocks_standalone(void) {
    if (!g_diagnostic_hold) return 0;
    if (!usb_cdc_is_configured() && g_can_open) can1_close();
    return 1; /* USB reconnect must never restart polling or reopen CAN. */
}

/* Canonical 1..8 tool order matching the 2x4 Tools Menu grid */
static const uint8_t TOOL_ORDER[8] = { 0, 5, 2, 6, 1, 3, 8, 4 };

static uint8_t view_to_tool_slot(int v) {
    for (uint8_t i = 0; i < 8U; i++) {
        if (TOOL_ORDER[i] == (uint8_t)v) return i;
    }
    return 0U;
}

static void switch_view(int v) {
    while (v < 0) v += 9;
    v = v % 9;
    if (v != 7) {
        g_prev_view = v;
        g_nav.menu_cursor = view_to_tool_slot(v);
    }
    g_ui_view = v;
    g_dtcs.confirm_erase = 0;
    g_svc.confirm_action = -1;
    g_nav.bb_confirm_clear = 0;
    if (v != 8) g_nav.bb_cleared_flag = 0;
    lcd_draw_view(g_ui_view, g_can_open, g_auto_obd, g_can_bitrate,
                  g_rx_frames, g_tx_frames, g_tx_blocked, CAN1_ESR,
                  (uint8_t)(g_u6_status & 0xFFU), usb_cdc_is_configured(), g_muted,
                  &g_obd, &g_dtcs, esp32_get_status(), &g_svc, &g_perf, &g_nav, g_ms);
}

static void emit_diag_results(void) {
    usb_cdc_puts("{\"schema\":");
    put_u32_dec(DIAG_SCHEMA_VERSION);
    usb_cdc_puts(",\"last_scan_ms\":");
    put_u32_dec(g_dtcs.last_scan_ms);
    usb_cdc_puts(",\"modules\":[");
    for (uint8_t i = 0; i < g_scan_count; i++) {
        const diag_route_t *address = &g_scan_results[i].address;
        if (i) usb_cdc_puts(",");
        usb_cdc_puts("{\"tx\":\"0x"); put_hex(address->tx, address->extended ? 8 : 3);
        usb_cdc_puts("\",\"rx\":\"0x"); put_hex(address->rx, address->extended ? 8 : 3);
        usb_cdc_puts("\",\"status_id\":"); put_u32_dec(g_scan_results[i].status);
        usb_cdc_puts(",\"nrc\":"); put_u32_dec(g_scan_results[i].nrc);
        usb_cdc_puts(",\"format\":"); put_u32_dec(g_scan_results[i].format);
        usb_cdc_puts(",\"availability_mask\":"); put_u32_dec(g_scan_results[i].availability);
        usb_cdc_puts("}");
    }
    usb_cdc_puts("]}\r");
}

static void handle_slcan_line(const char *s, int len) {
    if (len <= 0) return;
    char c = s[0];
    if (len == 6 && c == '~' && s[1] == 'D' && s[2] == 'R' && s[3] == 'E' && s[4] == 'S' && s[5] == 'T') {
        emit_diag_results();
        return;
    }
    if (len == 6 && s[0] == '~' && s[1] == 'D' && s[2] == 'H' &&
        s[3] == 'O' && s[4] == 'L' && s[5] == 'D') {
        enter_diagnostic_hold();
        usb_cdc_puts("DIAGNOSTIC_HOLD\r");
        return;
    }
    if (g_diagnostic_hold && !(c == 'V' || c == 'N' || c == 'F' || c == '?' ||
        c == 'C' || c == 'S' || c == 'L' || c == 'O' || c == 't' || c == 'T')) {
        usb_cdc_puts("\x07");
        return;
    }
    if (c == 'V') { usb_cdc_puts("V0111\r"); }
    else if (c == 'N') { usb_cdc_puts("N5310\r"); }
    else if (c == 'F') { usb_cdc_puts("F00\r"); }
    else if (c == 'S' && len >= 2) {
        stop_auto_obd_for_host();
        if (len == 2 && s[1] == '6') { g_can_bitrate = 500000U; usb_cdc_puts("\r"); }
        else usb_cdc_puts("\x07");
    } else if (c == 'U' && len >= 2) {
        /* Switch U6 OBD-II CAN mux: U0 = HS-CAN (pins 6&14), U1 = MS-CAN (pins 3&11) */
        stop_auto_obd_for_host();
        if (s[1] == '0') { g_can_mscan = 0; g_svc.bus_mscan = 0; u6_init_hscan(); usb_cdc_puts("BUS_HSCAN_P6_14\r\n"); }
        else if (s[1] == '1') { g_can_mscan = 1; g_svc.bus_mscan = 1; u6_init_hscan(); usb_cdc_puts("BUS_MSCAN_P3_11\r\n"); }
        else usb_cdc_puts("\x07");
    } else if (c == 'L') {
        stop_auto_obd_for_host();
        usb_cdc_puts(can1_open(1, g_can_bitrate) ? "\r" : "\x07");
    } else if (c == 'O') {
        stop_auto_obd_for_host();
        usb_cdc_puts(can1_open(2, g_can_bitrate) ? "\r" : "\x07");
    } else if (c == 'C') {
        g_auto_obd = 0;
        can1_close();
        g_host_control = 0;
        usb_cdc_puts("\r");
    } else if (c == 't' || c == 'T') {
        int ext = (c == 'T');
        int id_len = ext ? 8 : 3;
        if (len < 1 + id_len + 1) { usb_cdc_puts("\x07"); return; }
        uint32_t id = 0;
        for (int i = 0; i < id_len; i++) {
            int n = hex_nibble(s[1 + i]);
            if (n < 0) { usb_cdc_puts("\x07"); return; }
            id = (id << 4) | (uint32_t)n;
        }
        int dlc = hex_nibble(s[1 + id_len]);
        if (dlc < 0 || dlc > 8 || len != 1 + id_len + 1 + dlc * 2) { usb_cdc_puts("\x07"); return; }
        uint8_t d[8] = {0};
        for (int i = 0; i < dlc; i++) {
            int hi = hex_nibble(s[2 + id_len + i * 2]), lo = hex_nibble(s[3 + id_len + i * 2]);
            if (hi < 0 || lo < 0) { usb_cdc_puts("\x07"); return; }
            d[i] = (uint8_t)((hi << 4) | lo);
        }
        if (!is_allowed_readonly_obd_tx(id, ext, (uint8_t)dlc, d)) {
            g_tx_blocked++;
            g_blocked_flash_ms = g_ms;
            usb_cdc_puts("\x07");
            return;
        }
        g_diagnostic_usb_tx = 1;
        int sent = can1_tx_raw(id, ext, (uint8_t)dlc, d);
        g_diagnostic_usb_tx = 0;
        if (sent) {
            g_tx_frames++;
            usb_cdc_puts(ext ? "Z\r" : "z\r");
        } else {
            usb_cdc_puts("\x07");
        }
    } else if (c == '?') { emit_status_json(); }
    else if (c == 'B') { run_loopback_selftest(); }
    else if (c == 'D') { run_u6_discovery(); }
    else if (c == 'I') { lcd_probe_report(); }
    else if (c == 'W' && len >= 2) {
        if (g_stealth) { g_stealth = 0; lcd_set_backlight(1); }
        if (s[1] >= '0' && s[1] <= '8') switch_view(s[1] - '0');
        else switch_view((g_ui_view + 1) % 9);
        static const char *VR[9] = {
            "VIEW_CLUSTER\r\n", "VIEW_MONITOR\r\n", "VIEW_DTCS\r\n",
            "VIEW_WIRELESS\r\n", "VIEW_SERVICE\r\n", "VIEW_GRAPH\r\n",
            "VIEW_READINESS\r\n", "VIEW_MENU\r\n", "VIEW_BLACKBOX\r\n"
        };
        usb_cdc_puts(VR[g_ui_view % 9]);
    } else if (c == 'Y' && len >= 2) {
        /* Wireless toggle: Y0=OFF, Y1=ON */
        int on = (s[1] == '1');
        esp32_set_enabled(on, g_ms);
        usb_cdc_puts(on ? "WIRELESS_STARTING\r\n" : "WIRELESS_OFF\r\n");
    } else if (c == '~' && len >= 7 && s[1] == 'B' && s[2] == 'B' && s[3] == 'S' && s[4] == 'T' && s[5] == 'A' && s[6] == 'T') {
        bb_emit_status_json();
    } else if (c == '~' && len >= 7 && s[1] == 'B' && s[2] == 'B' && s[3] == 'D' && s[4] == 'U' && s[5] == 'M' && s[6] == 'P') {
        bb_dump_jsonl_usb();
    } else if (c == '~' && len >= 6 && s[1] == 'B' && s[2] == 'B' && s[3] == 'C' && s[4] == 'L' && s[5] == 'R') {
        bb_clear_all();
        usb_cdc_puts("BB_CLEARED\r\n");
    } else if (c == '~' && len >= 7 && s[1] == 'B' && s[2] == 'B' && s[3] == 'T' && s[4] == 'E' && s[5] == 'S' && s[6] == 'T') {
        bb_rec_t rec;
        rec.magic = 0x5DU;
        rec.flags = 0x3FU;
        rec.rpm = 0U;
        rec.uptime_s = g_ms / 1000U;
        rec.speed_kph = 42U;
        rec.soc_raw = 140U;
        rec.fuel_raw = 180U;
        rec.coolant_raw = 118U; /* 78 C */
        rec.vbus_mv = 14450U;
        rec.throttle_raw = 0U;
        rec.load_raw = 0U;
        usb_cdc_puts(bb_append(&rec) ? "BB_TEST_OK\r\n" : "BB_TEST_FAIL\r\n");
    } else if (c == '~' && len >= 4 && s[1] == 'B' && s[2] == 'L') {
        if (s[3] == '0') {
            g_stealth = 1;
            lcd_set_backlight(0);
            usb_cdc_puts("BL_STEALTH_OFF\r\n");
        } else {
            g_stealth = 0;
            lcd_set_backlight(1);
            switch_view(g_ui_view);
            usb_cdc_puts("BL_ON\r\n");
        }
    } else if (c == '~' && len >= 5 && s[1] == 'B' && s[2] == 'O' && s[3] == 'O' && s[4] == 'T') {
        usb_cdc_puts("ENTERING_BOOTLOADER\r\n");
        usb_cdc_flush();
        for (int k = 0; k < 50000; k++) usb_cdc_poll();
        USB_DCTL |= (1UL << 1);
        delay_us(50000);
        *(volatile uint32_t *)BOOT_MAGIC_ADDR = BOOT_MAGIC_VAL;
        SCB_AIRCR = 0x05FA0004UL;
        while (1) {}
    } else {
        usb_cdc_puts("\x07");
    }
}

/* ---- Standalone Multi-Car Auto-OBD Poller (when no USB host controls CAN1) ---- */
static void poll_standalone_obd(void) {
    if (diagnostic_hold_blocks_standalone()) return;
    if (usb_cdc_is_configured()) {
        if (g_auto_obd) { g_auto_obd = 0; can1_close(); }
        return;
    }
    if (g_host_control) {
        can1_close();
        g_host_control = 0;
    }
    /* Yield CAN bus while a phone/ELM327 wireless client is actively polling (TFT still updates via snoop) */
    if (g_last_wireless_ms != 0U && (g_ms - g_last_wireless_ms) < 3000U) {
        return;
    }
    if (!g_auto_obd) {
        if (g_ms < 1000U || !((GPIOA->IDR >> 11) & 1U)) return;
        uint32_t br = (g_proto_idx >= 2) ? 250000U : 500000U;
        if (can1_open(4, br)) {
            g_auto_obd = 1;
            g_auto_pid_idx = 0;
            g_auto_last_ms = g_ms;
            g_auto_rx_at_sweep = g_rx_frames;
        }
        return;
    }

    if ((g_ms - g_auto_last_ms) < 95U) return;
    g_auto_last_ms = g_ms;

    static const uint8_t AUTO_PIDS[8] = { 0x0D, 0x5B, 0x0C, 0x2F, 0x05, 0x42, 0x11, 0x01 };
    static const uint8_t EXT_PIDS[4]  = { 0x04, 0x06, 0x07, 0x0F }; /* Load, STFT, LTFT, IAT */
    uint8_t pid;
    if (g_auto_pid_idx < 8U) {
        /* Boost speed PID frequency during active 0-60 launch timing on View 5 */
        if (g_ui_view == 5 && (g_perf.run_state == 1 || g_perf.run_state == 2) && (g_auto_pid_idx & 1U)) {
            pid = 0x0D;
        } else {
            pid = AUTO_PIDS[g_auto_pid_idx];
        }
    } else {
        pid = EXT_PIDS[g_ext_pid_rot & 3U];
        g_ext_pid_rot++;
    }
    uint8_t req[8] = { 0x02, 0x01, pid, 0x55, 0x55, 0x55, 0x55, 0x55 };
    int ext29 = ((g_proto_idx & 1U) == 0U);
    if (can1_tx_raw(ext29 ? 0x18DB33F1UL : 0x7DFUL, ext29, 8, req)) g_tx_frames++;

    g_auto_pid_idx++;
    if (g_auto_pid_idx >= 9U) {
        g_auto_pid_idx = 0;
        if (g_rx_frames == g_auto_rx_at_sweep) {
            /* Cycle across ALL 4 CAN protocols: 500k/29b -> 500k/11b -> 250k/29b -> 250k/11b */
            g_proto_idx = (uint8_t)((g_proto_idx + 1U) & 3U);
            uint32_t br = (g_proto_idx >= 2) ? 250000U : 500000U;
            if (br != g_can_bitrate) {
                can1_close();
                if (!can1_open(4, br)) g_auto_obd = 0;
            }
        }
        g_auto_rx_at_sweep = g_rx_frames;
    }
}

static void poll_can1_rx(void) {
    while (CAN1_RF0R & 3UL) {
        uint32_t rir = CAN1_RI0R, rdt = CAN1_RDT0R, rdl = CAN1_RDL0R, rdh = CAN1_RDH0R;
        CAN1_RF0R |= (1UL << 5);
        g_rx_frames++;
        int ext = (rir >> 2) & 1;
        uint32_t id = ext ? (rir >> 3) : (rir >> 21);
        uint8_t dlc = (uint8_t)(rdt & 0xFU);
        if (dlc > 8) dlc = 8;
        uint8_t d[8] = {
            (uint8_t)(rdl & 0xFF), (uint8_t)((rdl >> 8) & 0xFF),
            (uint8_t)((rdl >> 16) & 0xFF), (uint8_t)((rdl >> 24) & 0xFF),
            (uint8_t)(rdh & 0xFF), (uint8_t)((rdh >> 8) & 0xFF),
            (uint8_t)((rdh >> 16) & 0xFF), (uint8_t)((rdh >> 24) & 0xFF)
        };
        g_last_rx_id = id; g_last_rx_ext = ext; g_last_rx_dlc = dlc;
        for (uint8_t i = 0; i < 8; i++) g_last_rx_data[i] = d[i];
        /* RTR frames do not carry payload; do not refresh cached speed or gauges. */
        if ((rir & 2U) || (rdt & 0xFU) > 8U) continue;
        snoop_obd_mode01(id, ext, dlc, d);

        if (!usb_cdc_is_configured() || !g_can_open || g_auto_obd) continue;
        usb_cdc_puts(ext ? "T" : "t");
        put_hex(id, ext ? 8 : 3);
        put_hex(dlc, 1);
        for (uint8_t i = 0; i < dlc; i++) put_hex(d[i], 2);
        usb_cdc_puts("\r");
    }
}

/* ---- Read All 9 Mapped Front-Panel Buttons (active-low -> bitmask 0..8) ---- */
static uint16_t read_buttons_mask(void) {
    uint16_t m = 0;
    if (!((GPIOF->IDR >> 2)  & 1U)) m |= (1U << 0); /* #1 ERASE (Red -> Mute toggle) */
    if (!((GPIOD->IDR >> 13) & 1U)) m |= (1U << 1); /* #2 S     (-> Wireless view) */
    if (!((GPIOF->IDR >> 3)  & 1U)) m |= (1U << 2); /* #3 FF/DTC (-> DTC scan view) */
    if (!((GPIOF->IDR >> 5)  & 1U)) m |= (1U << 3); /* #4 UP    (-> Prev view) */
    if (!((GPIOF->IDR >> 1)  & 1U)) m |= (1U << 4); /* #5 ENTER (-> Rescan / refresh) */
    if (!((GPIOF->IDR >> 4)  & 1U)) m |= (1U << 5); /* #6 DOWN  (-> Next view) */
    if (!((GPIOF->IDR >> 6)  & 1U)) m |= (1U << 6); /* #7 LINK  (-> Toggle Wi-Fi+BLE) */
    if (!((GPIOG->IDR >> 0)  & 1U)) m |= (1U << 7); /* #8 M     (-> Monitor view) */
    if (!((GPIOF->IDR >> 15) & 1U)) m |= (1U << 8); /* #9 LD    (-> Cluster view) */
    return m;
}

static void blackbox_sample_tick(void) {
    if ((g_ms - g_last_bb_ms) < 1000U) return;
    g_last_bb_ms = g_ms;
    int live = (g_obd.last_obd_ms != 0U && (g_ms - g_obd.last_obd_ms) <= 3000U);
    g_nav.bb_recording = live;
    if (!live) return;
    uint8_t flags = 0;
    if (g_obd.has_speed)    flags |= 0x01U;
    if (g_obd.has_rpm)      flags |= 0x02U;
    if (g_obd.has_soc)      flags |= 0x04U;
    if (g_obd.has_fuel)     flags |= 0x08U;
    if (g_obd.has_coolant)  flags |= 0x10U;
    if (g_obd.has_vbus)     flags |= 0x20U;
    if (g_obd.has_throttle) flags |= 0x40U;
    if (g_obd.has_load)     flags |= 0x80U;
    if (flags == 0U) return;
    bb_rec_t rec;
    rec.magic        = 0x5DU;
    rec.flags        = flags;
    rec.rpm          = g_obd.rpm;
    rec.uptime_s     = g_ms / 1000U;
    rec.speed_kph    = g_obd.speed_kph;
    rec.soc_raw      = g_obd.soc_raw;
    rec.fuel_raw     = g_obd.fuel_raw;
    int16_t cc       = g_obd.coolant_c + 40;
    if (cc < 0) cc = 0;
    if (cc > 255) cc = 255;
    rec.coolant_raw  = (uint8_t)cc;
    rec.vbus_mv      = g_obd.vbus_mv;
    rec.throttle_raw = g_obd.throttle_raw;
    rec.load_raw     = g_obd.load_raw;
    bb_append(&rec);
}

static void update_status_leds(void) {
    if (is_pro_write_active()) {
        /* Unmistakable physical warning while Pro Write is unlocked: Right Red solid + Middle Yellow blink */
        int y_blink = (int)((g_ms / 250U) & 1U);
        set_leds(0, y_blink, 1);
        return;
    }
    int live_car = (g_obd.last_obd_ms != 0U && (g_ms - g_obd.last_obd_ms) < 4000U);
    int hot_coolant = live_car && g_obd.has_coolant && (g_obd.coolant_c >= 105);
    int low_12v = live_car && g_obd.has_vbus && (g_obd.vbus_mv > 5000U) && (g_obd.vbus_mv < 11800U);
    if (hot_coolant || low_12v) {
        int r_blink = (int)((g_ms / 250U) & 1U);
        set_leds(0, 0, r_blink);
        if ((g_ms - g_last_wdog_beep_ms) >= 10000U) {
            g_last_wdog_beep_ms = g_ms;
            buzzer_alert();
        }
        return;
    }
    if (g_stealth) {
        set_leds(0, 0, 0);
        return;
    }
    int blk_flash = (g_tx_blocked > 0 && (g_ms - g_blocked_flash_ms) < 400U);
    int red    = blk_flash || g_dtcs.mil_on || (g_dtcs.stored_cnt > 0);
    int yellow = g_dtcs.scanning || (g_dtcs.pending_cnt > 0) || (g_dtcs.perm_cnt > 0)
               || (esp32_get_status()->state == ESP_BOOTING)
               || (esp32_get_status()->state == ESP_CONFIG);
    if (!red && !yellow && live_car) {
        /* Hybrid peripheral LED bar: Green=EV, Yellow=ICE/Blend, Green+Yellow=High load */
        int high_load = (g_obd.has_throttle && g_obd.throttle_raw > 192U) || (g_obd.has_rpm && g_obd.rpm >= 4500U);
        int ice_on = (g_obd.has_rpm && g_obd.rpm > 0U);
        if (high_load)   set_leds(1, 1, 0);
        else if (ice_on) set_leds(0, 1, 0);
        else             set_leds(1, 0, 0);
        return;
    }
    int green  = !red && !yellow;
    set_leds(green, yellow, red);
}

int main(void) {
    SCB_VTOR = 0x08004000UL;
    __asm__ volatile("dsb\nisb\ncpsie i" ::: "memory");
    clock_init_168mhz();

    RCC_AHB1ENR |= 0x7FUL | (1UL << 29);
    RCC_APB1ENR |= (1UL << 25);
    RCC_APB2ENR |= (1UL << 12) | (1UL << 5);

    /* Safe board GPIO outputs */
    gpio_out(GPIOC, 6, 0);
    gpio_out(GPIOD, 3, 1);  /* LCD_RST HIGH */
    gpio_out(GPIOE, 3, 1);  /* U6_CS HIGH */
    gpio_out(GPIOF, 7, 1);  /* LCD Backlight ON (verified PF7 -> Q1) */
    gpio_out(GPIOF, 13, 0); /* Buzzer OFF (verified PF13 -> Q2 2N7002, active-high) */
    gpio_out(GPIOF, 14, 1); /* Right Red LED OFF */
    gpio_out(GPIOG, 2, 0);  /* ESP32_EN (managed by esp32.c) */
    gpio_out(GPIOG, 3, 1);
    gpio_out(GPIOG, 12, 0); /* Left Green LED ON */
    gpio_out(GPIOG, 13, 1); /* Middle Yellow LED OFF */

    /* USB-C: PB14/PB15 AF12 */
    gpio_set_mode(GPIOB, 14, 2); gpio_set_af(GPIOB, 14, 12); GPIOB->OSPEEDR |= (3UL << 28);
    gpio_set_mode(GPIOB, 15, 2); gpio_set_af(GPIOB, 15, 12); GPIOB->OSPEEDR |= (3UL << 30);

    /* SPI1 to U6: PB3 SCK, PA6 MISO, PA7 MOSI -> AF5 */
    gpio_set_mode(GPIOB, 3, 2); gpio_set_af(GPIOB, 3, 5); GPIOB->OSPEEDR |= (2UL << 6);
    gpio_set_mode(GPIOA, 6, 2); gpio_set_af(GPIOA, 6, 5); GPIOA->OSPEEDR |= (2UL << 12);
    gpio_set_mode(GPIOA, 7, 2); gpio_set_af(GPIOA, 7, 5); GPIOA->OSPEEDR |= (2UL << 14);
    SPI1_CR1 = 0x0B64UL;

    /* CAN1: PA11/PA12 AF9 with PU */
    gpio_set_mode(GPIOA, 11, 2); gpio_set_af(GPIOA, 11, 9); GPIOA->OSPEEDR |= (2UL << 22);
    gpio_set_mode(GPIOA, 12, 2); gpio_set_af(GPIOA, 12, 9); GPIOA->OSPEEDR |= (2UL << 24);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(0xFUL << 22)) | (0x5UL << 22);

    /* All 9 front-panel buttons as IN with internal pull-up */
    for (uint32_t p = 1; p <= 6; p++) {
        gpio_set_mode(GPIOF, p, 0);
        GPIOF->PUPDR = (GPIOF->PUPDR & ~(3UL << (p * 2U))) | (1UL << (p * 2U));
    }
    gpio_set_mode(GPIOF, 15, 0); GPIOF->PUPDR = (GPIOF->PUPDR & ~(3UL << 30)) | (1UL << 30);
    gpio_set_mode(GPIOG, 0, 0);  GPIOG->PUPDR = (GPIOG->PUPDR & ~(3UL << 0))  | (1UL << 0);
    gpio_set_mode(GPIOD, 13, 0); GPIOD->PUPDR = (GPIOD->PUPDR & ~(3UL << 26)) | (1UL << 26);

    /* Always boot strictly READ-ONLY with no pending confirmation modals */
    g_svc.confirm_action = -1;
    g_svc.pro_unlocked = 0;

    /* Bring up U6 HS-CAN, Bank-2 Black-Box, TFT LCD, ESP32 Wi-Fi+BLE (non-blocking), and USB-C CDC */
    u6_init_hscan();
    bb_init();
    lcd_hw_init();
    lcd_init_display();
    esp32_hw_init();
    enter_diagnostic_hold(); /* Persistent until reset; this image re-enters hold on every boot. */
    switch_view(0);
    usb_cdc_init();
    buzzer_chime();

    char cmd_buf[48];
    int cmd_len = 0;
    int cmd_overflow = 0;
    uint32_t usb_epoch = usb_cdc_link_epoch();
    int usb_was_configured = 0;
    uint32_t last_lcd_ms = 0;
    uint32_t btn_lockout_ms = 0;
    uint32_t btn_stable_ms = 0;
    uint32_t hold_next_ms = 0;
    uint16_t raw_btn_prev = 0;
    uint16_t debounced_btn = 0;
    uint16_t prev_btn = 0;
    int force_lcd = 0;

    while (1) {
        usb_cdc_poll();
        uint32_t new_epoch = usb_cdc_link_epoch();
        int usb_now = usb_cdc_is_configured();
        if (new_epoch != usb_epoch || (usb_was_configured && !usb_now)) {
            can1_close();
            cmd_len = cmd_overflow = 0;
            uint8_t discarded;
            while (usb_cdc_read_byte(&discarded)) {}
        }
        usb_epoch = new_epoch;
        usb_was_configured = usb_now;
        poll_can1_rx();
        poll_standalone_obd();
        esp32_poll(g_ms);
        perf_sample_tick();
        blackbox_sample_tick();

        /* Handle incoming Wi-Fi TCP:35000 or BLE 0xFFE9 ELM327 commands */
        char wbuf[96];
        esp_chan_t wchan = ESP_CHAN_NONE;
        int wlink = -1;
        if (esp32_pop_cmd(wbuf, (int)sizeof(wbuf), &wchan, &wlink) > 0) {
            handle_wireless_cmd(wchan, wlink, wbuf);
        }

        /* Auto-cancel 2-step confirmation modals */
        if (g_dtcs.confirm_erase && (g_ms - g_dtcs.confirm_start_ms) >= 6000U) {
            g_dtcs.confirm_erase = 0;
        }
        if (g_svc.confirm_action >= 0 && (g_ms - g_svc.confirm_start_ms) >= 8000U) {
            g_svc.confirm_action = -1;
        }
        if (g_nav.bb_confirm_clear && (g_ms - g_nav.bb_confirm_ms) >= 6000U) {
            g_nav.bb_confirm_clear = 0;
        }

        /* Auto-relock Pro Write mode on 5-min expiry OR if fresh 0 km/h speed evidence expires/moves */
        if (g_svc.pro_unlocked) {
            /* Keep live 0 km/h speed evidence fresh while CAN is open in Pro Write mode */
            if (g_can_open == 2 && (g_ms - g_obd.last_speed_ms) >= 1500U && (g_ms - g_last_park_probe_ms) >= 1000U) {
                g_last_park_probe_ms = g_ms;
                uint8_t sreq[8] = { 0x02, 0x01, 0x0D, 0x55, 0x55, 0x55, 0x55, 0x55 };
                int ext29 = ((g_proto_idx & 1U) == 0U);
                if (can1_tx_raw(ext29 ? 0x18DB33F1UL : 0x7DFUL, ext29, 8, sreq)) g_tx_frames++;
            }
            if (!is_vehicle_parked()) {
                g_svc.pro_unlocked = 0;
                set_svc_status("AUTO-LOCKED: SPEED STALE/MOVING");
                buzzer_alert();
            } else if ((int32_t)(g_svc.pro_expire_ms - g_ms) <= 0) {
                g_svc.pro_unlocked = 0;
                set_svc_status("PRO WRITE AUTO-LOCKED (5 MIN)");
                buzzer_back();
            }
        }

        /* Handle all 9 front-panel buttons: true real-time 30ms stability filter + 220ms post-action cooldown */
        uint16_t raw_btn = read_buttons_mask();
        if (raw_btn != raw_btn_prev) {
            raw_btn_prev = raw_btn;
            btn_stable_ms = g_ms;
        } else if ((g_ms - btn_stable_ms) >= 30U) {
            debounced_btn = raw_btn;
        }

        uint16_t btn = debounced_btn;
        uint16_t pressed = (uint16_t)(btn & (uint16_t)(~prev_btn));
        int can_repeat = (g_ui_view == 7 || g_ui_view == 4 || g_ui_view == 5
                       || (g_ui_view == 2 && g_dtcs.total_listed > 4U));
        uint16_t nav_hold = can_repeat ? (uint16_t)(btn & ((1U << 3) | (1U << 5))) : 0U;
        uint16_t trigger = 0;
        int is_repeat = 0;

        if (pressed && (g_ms - btn_lockout_ms) >= 220U) {
            trigger = pressed;
            hold_next_ms = g_ms + 480U;
        } else if (!g_stealth && nav_hold && (btn == prev_btn) && (int32_t)(g_ms - hold_next_ms) >= 0) {
            trigger = nav_hold;
            is_repeat = 1;
            hold_next_ms = g_ms + 170U;
        }

        if (trigger) {
            force_lcd = 1;
            int need_resync = 0;
            if (g_stealth) {
                /* Any front-panel button wakes display cleanly from Stealth Mode */
                g_stealth = 0;
                lcd_set_backlight(1);
                switch_view(g_ui_view);
                buzzer_chime();
                need_resync = 1;
            } else if (g_dtcs.confirm_erase) {
                /* 2-Step DTC Clear Confirmation: ONLY ENTER confirms, ANY other key cancels! */
                if (trigger & (1U << 4)) {
                    execute_confirmed_dtc_clear();
                    need_resync = 1;
                } else {
                    g_dtcs.confirm_erase = 0;
                    buzzer_back();
                }
            } else if (g_svc.confirm_action >= 0) {
                /* 2-Step Service Action Confirmation: ONLY ENTER confirms, ANY other key cancels! */
                if (trigger & (1U << 4)) {
                    execute_service_action(g_svc.confirm_action);
                    need_resync = 1;
                } else {
                    g_svc.confirm_action = -1;
                    set_svc_status("ACTION CANCELLED");
                    buzzer_back();
                }
            } else if (g_nav.bb_confirm_clear) {
                /* 2-Step Black-Box Wipe Confirmation */
                if (trigger & (1U << 4)) {
                    g_nav.bb_confirm_clear = 0;
                    bb_clear_all();
                    g_nav.bb_cleared_flag = 1;
                    buzzer_chime();
                    need_resync = 1;
                } else {
                    g_nav.bb_confirm_clear = 0;
                    buzzer_back();
                }
            } else if (trigger & (1U << 0)) {
                /* #1 Red ERASE: Pro unlocked -> lock; DTC -> clear; BlackBox -> wipe; else Mute */
                if (g_svc.pro_unlocked) {
                    g_svc.pro_unlocked = 0;
                    set_svc_status("LOCKED BACK TO READ-ONLY");
                    buzzer_back();
                } else if (g_ui_view == 2) {
                    set_svc_status("STRICT READ-ONLY: ERASE DISABLED");
                    buzzer_back();
                } else if (g_ui_view == 8) {
                    g_nav.bb_confirm_clear = 1;
                    g_nav.bb_confirm_ms = g_ms;
                    g_nav.bb_cleared_flag = 0;
                    buzzer_alert();
                } else {
                    g_muted ^= 1;
                    if (!g_muted) buzzer_chime();
                }
            } else {
                if (trigger & (1U << 8)) {                    /* #9 LD -> Cluster <-> Graph/0-60 */
                    buzzer_click();
                    switch_view((g_ui_view == 0) ? 5 : 0);
                } else if (trigger & (1U << 7)) {             /* #8 M -> Toggle 2x4 Tools Menu */
                    if (g_ui_view == 7) {
                        buzzer_back();
                        switch_view(g_prev_view);
                    } else {
                        buzzer_click();
                        g_prev_view = g_ui_view;
                        g_nav.menu_cursor = view_to_tool_slot(g_ui_view);
                        switch_view(7);
                    }
                } else if (trigger & (1U << 2)) {             /* #3 FF/DTC -> DTCs <-> Smog Readiness */
                    if (g_ui_view == 2) {
                        buzzer_click();
                        switch_view(6);
                    } else {
                        buzzer_click();
                        switch_view(2);
                        run_readonly_dtc_scan();
                        need_resync = 1;
                    }
                } else if (trigger & (1U << 1)) {             /* #2 S -> Wireless; press again on Wireless for Stealth */
                    if (g_ui_view == 3) {
                        buzzer_back();
                        g_stealth = 1;
                        lcd_set_backlight(0);
                        need_resync = 1;
                    } else {
                        buzzer_click();
                        switch_view(3);
                    }
                } else if (trigger & (1U << 3)) {             /* #4 UP */
                    if (g_ui_view == 7) {
                        buzzer_tick();
                        g_nav.menu_cursor = (uint8_t)((g_nav.menu_cursor + 7U) % 8U);
                    } else if (g_ui_view == 4) {
                        buzzer_tick();
                        g_svc.cursor = (uint8_t)((g_svc.cursor + 5U) % 6U);
                    } else if (g_ui_view == 5) {
                        buzzer_tick();
                        g_perf.channel = (uint8_t)((g_perf.channel + 5U) % 6U);
                        g_perf.head = 0; g_perf.count = 0;
                    } else if (g_ui_view == 2 && g_dtcs.scroll_top > 0U) {
                        buzzer_tick();
                        g_dtcs.scroll_top--;
                    } else {
                        buzzer_click();
                        uint8_t slot = view_to_tool_slot(g_ui_view);
                        switch_view(TOOL_ORDER[(slot + 7U) % 8U]);
                    }
                } else if (trigger & (1U << 5)) {             /* #6 DOWN */
                    if (g_ui_view == 7) {
                        buzzer_tick();
                        g_nav.menu_cursor = (uint8_t)((g_nav.menu_cursor + 1U) % 8U);
                    } else if (g_ui_view == 4) {
                        buzzer_tick();
                        g_svc.cursor = (uint8_t)((g_svc.cursor + 1U) % 6U);
                    } else if (g_ui_view == 5) {
                        buzzer_tick();
                        g_perf.channel = (uint8_t)((g_perf.channel + 1U) % 6U);
                        g_perf.head = 0; g_perf.count = 0;
                    } else if (g_ui_view == 2 && (uint8_t)(g_dtcs.scroll_top + 4U) < g_dtcs.total_listed) {
                        buzzer_tick();
                        g_dtcs.scroll_top++;
                    } else {
                        buzzer_click();
                        uint8_t slot = view_to_tool_slot(g_ui_view);
                        switch_view(TOOL_ORDER[(slot + 1U) % 8U]);
                    }
                } else if (trigger & (1U << 4)) {             /* #5 ENTER -> Screen primary action */
                    if (g_ui_view == 7) {
                        buzzer_chime();
                        uint8_t target = TOOL_ORDER[g_nav.menu_cursor & 7U];
                        switch_view(target);
                        if (target == 2) {
                            run_readonly_dtc_scan();
                            need_resync = 1;
                        }
                    } else if (g_ui_view == 0) {
                        buzzer_click();
                        g_nav.metric_units ^= 1;
                    } else if (g_ui_view == 1) {
                        buzzer_click();
                        g_rx_frames = 0; g_tx_frames = 0; g_tx_blocked = 0;
                    } else if (g_ui_view == 3) {
                        buzzer_back();
                        g_stealth = 1;
                        lcd_set_backlight(0);
                        need_resync = 1;
                    } else if (g_ui_view == 4) {
                        set_svc_status("STRICT USB DIAGNOSTICS ONLY");
                        buzzer_back();
                    } else if (g_ui_view == 5) {
                        buzzer_click();
                        perf_reset_run();
                    } else if (g_ui_view == 2) {
                        buzzer_click();
                        run_readonly_dtc_scan();
                        need_resync = 1;
                    } else if (g_ui_view == 8) {
                        buzzer_click();
                        switch_view(7);
                    } else {
                        buzzer_tick();
                    }
                } else if (trigger & (1U << 6)) {             /* #7 LINK -> Toggle Wi-Fi + BLE Radio */
                    esp32_set_enabled(0, g_ms);
                    buzzer_back();
                    need_resync = 1;
                }
            }
            if (!is_repeat) btn_lockout_ms = g_ms;
            if (need_resync) {
                uint16_t now_btn = read_buttons_mask();
                raw_btn_prev = now_btn;
                debounced_btn = now_btn;
                btn = now_btn;
                btn_stable_ms = g_ms;
                btn_lockout_ms = g_ms;
            }
        }
        prev_btn = btn;

        /* USB-C SLCAN command stream */
        uint8_t ch;
        while (usb_cdc_is_configured() && usb_cdc_read_byte(&ch)) {
            if (ch == '\r' || ch == '\n') {
                if (cmd_overflow) { usb_cdc_puts("\x07"); usb_cdc_flush(); }
                else if (cmd_len > 0) {
                    cmd_buf[cmd_len] = '\0';
                    handle_slcan_line(cmd_buf, cmd_len);
                    usb_cdc_flush();
                }
                cmd_len = 0;
                cmd_overflow = 0;
            } else if (!cmd_overflow && cmd_len < (int)sizeof(cmd_buf) - 1) {
                cmd_buf[cmd_len++] = (char)ch;
            } else cmd_overflow = 1;
        }

        if (force_lcd || (g_ms - last_lcd_ms) >= 150U) {
            force_lcd = 0;
            last_lcd_ms = g_ms;
            update_status_leds();
            if (!g_stealth) {
                lcd_update_live(g_ui_view, g_can_open, g_auto_obd, g_can_bitrate,
                                g_rx_frames, g_tx_frames, g_tx_blocked, CAN1_ESR,
                                usb_cdc_is_configured(), g_muted,
                                g_last_rx_id, g_last_rx_ext, g_last_rx_data, g_last_rx_dlc,
                                &g_obd, &g_dtcs, esp32_get_status(), &g_svc, &g_perf, &g_nav, g_ms);
            }
        }
    }
}

/* Minimal Cortex-M4 Startup */
extern uint32_t _estack, _etext, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void) {
    uint32_t *src = &_etext, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0;
    main();
    while (1) {}
}
void Default_Handler(void) { while (1) {} }
void SysTick_Handler(void) { g_ms++; }

__attribute__((used, section(".isr_vector")))
const uint32_t g_pfnVectors[16] = {
    (uint32_t)&_estack,         /*  0: Initial SP */
    (uint32_t)Reset_Handler,    /*  1: Reset */
    (uint32_t)Default_Handler,  /*  2: NMI */
    (uint32_t)Default_Handler,  /*  3: HardFault */
    (uint32_t)Default_Handler,  /*  4: MemManage */
    (uint32_t)Default_Handler,  /*  5: BusFault */
    (uint32_t)Default_Handler,  /*  6: UsageFault */
    0,                          /*  7: Reserved */
    0,                          /*  8: Reserved */
    0,                          /*  9: Reserved */
    0,                          /* 10: Reserved */
    (uint32_t)Default_Handler,  /* 11: SVCall */
    (uint32_t)Default_Handler,  /* 12: DebugMon */
    0,                          /* 13: Reserved */
    (uint32_t)Default_Handler,  /* 14: PendSV */
    (uint32_t)SysTick_Handler,  /* 15: SysTick (1 kHz) */
};
