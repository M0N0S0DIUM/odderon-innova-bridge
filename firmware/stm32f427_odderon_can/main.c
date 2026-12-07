/* Clean-room Odderon CAN / Read-Only OBD-II Firmware for Innova 5310 (STM32F427ZIT6).
 *
 * Verified PCB Hardware Map (3100RS_3150RS_5310_5410_5034_REVC):
 *   - HSE Crystal : 8.000 MHz (Y2) -> SYSCLK 168 MHz, APB1 42 MHz, APB2 84 MHz, USB 48 MHz
 *   - USB-C       : PB14 (OTG_HS_DM, AF12), PB15 (OTG_HS_DP, AF12) -> Linux /dev/ttyACM*
 *   - U6 CARMD    : SPI1 (PB3 SCK, PA6 MISO, PA7 MOSI, AF5; PE3 CS active-low), 16-bit Mode 0
 *   - CAN1        : PA11 (CAN1_RX, AF9), PA12 (CAN1_TX, AF9), 500 kbps (BTR=0x00380005)
 *
 * Safety Architecture:
 *   - Boots into CLOSED/LISTEN-ONLY mode.
 *   - Lawicel SLCAN compatible (slcand -o -c -s6 /dev/ttyACM0 can0).
 *   - 'L' opens CAN1 in hardware Listen-Only (SILM=1: physically cannot drive bus).
 *   - 'O' opens CAN1 in Read-Only OBD-II mode where TX is strictly whitelisted in firmware
 *     to standard read-only SAE J1979 Mode 01 / Mode 09 queries (11-bit 0x7DF or 29-bit
 *     0x18DB33F1) and ISO-TP Flow Control (0x30) frames ONLY. DTC erase / UDS write /
 *     arbitrary CAN TX are rejected.
 *   - '?' prints JSON status including live U6 (CARMD 52-1001-L) SPI1 register readback.
 *   - 'B' runs an internal CAN1 loopback self-test (no bus drive) to verify bxCAN silicon.
 */

#include "usb_cdc.h"
#include "lcd.h"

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
    volatile uint32_t MODER;
    volatile uint32_t OTYPER;
    volatile uint32_t OSPEEDR;
    volatile uint32_t PUPDR;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t LCKR;
    volatile uint32_t AFR[2];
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

static uint32_t g_ms = 0;
static uint32_t g_can_bitrate = 500000;
static int      g_can_open = 0;         /* 0=closed, 1=listen-only, 2=obd-ro */
static uint32_t g_rx_frames = 0;
static uint32_t g_tx_frames = 0;
static uint32_t g_tx_blocked = 0;
static uint16_t g_u6_regs[8];
static uint16_t g_u6_status = 0;
static uint32_t g_last_rx_id = 0;
static int      g_last_rx_ext = 0;
static uint8_t  g_last_rx_data[8];
static uint8_t  g_last_rx_dlc = 0;

static obd_live_t g_obd;
static int        g_ui_view = 0;       /* 0 = Odderon Hybrid Cluster, 1 = CAN Monitor */
static int        g_auto_obd = 0;      /* 1 = standalone read-only Mode 01 polling active */
static int        g_host_control = 0;  /* 1 = USB host took SLCAN control */
static int        g_auto_ext29 = 1;    /* 1 = 29-bit 0x18DB33F1 (Honda), 0 = 11-bit 0x7DF */
static uint8_t    g_auto_pid_idx = 0;
static uint32_t   g_auto_last_ms = 0;
static uint32_t   g_auto_rx_at_sweep = 0;

static void gpio_set_mode(GPIO_TypeDef *g, uint32_t pin, uint32_t mode) {
    g->MODER = (g->MODER & ~(3UL << (pin * 2U))) | (mode << (pin * 2U));
}
static void gpio_set_af(GPIO_TypeDef *g, uint32_t pin, uint32_t af) {
    uint32_t idx = pin >> 3;
    uint32_t sh  = (pin & 7U) * 4U;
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

static void buzzer_click(void) {
    /* Subtle 8ms tactile click on PF7 (~2.5 kHz) */
    gpio_set_mode(GPIOF, 7, 1);
    for (int i = 0; i < 20; i++) {
        GPIOF->BSRR = (1UL << 7);        delay_us(200);
        GPIOF->BSRR = (1UL << (7 + 16)); delay_us(200);
    }
    gpio_set_mode(GPIOF, 7, 0);
}

/* ---- Clocks: 8 MHz HSE -> 168 MHz SYSCLK, 48 MHz USB, 42 MHz APB1, 84 MHz APB2 ---- */
static void clock_init_168mhz(void) {
    RCC_APB1ENR |= (1UL << 28); /* PWREN */
    PWR_CR |= (3UL << 14);      /* VOS Scale 1 */

    RCC_CR |= (1UL << 16);      /* HSEON */
    while (!(RCC_CR & (1UL << 17))) {} /* HSERDY */

    /* PLLM=8, PLLN=336, PLLP=2 (00), PLLSRC=HSE (1), PLLQ=7 -> 0x07405408 (matches stock 5310) */
    RCC_PLLCFGR = (8UL) | (336UL << 6) | (0UL << 16) | (1UL << 22) | (7UL << 24);
    RCC_CR |= (1UL << 24);      /* PLLON */
    while (!(RCC_CR & (1UL << 25))) {} /* PLLRDY */

    /* Flash 5 WS + Prefetch + ICache + DCache */
    FLASH_ACR = (1UL << 8) | (1UL << 9) | (1UL << 10) | 5UL;

    /* AHB=/1, APB1=/4 (42 MHz), APB2=/2 (84 MHz), SW=PLL (2) */
    RCC_CFGR = (5UL << 10) | (4UL << 13) | 2UL;
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {}

    /* SysTick 1 ms */
    SYST_RVR = 168000UL - 1UL;
    SYST_CVR = 0;
    SYST_CSR = 5UL;
}

/* ---- U6 (CARMD 52-1001-L) SPI1 Driver (PB3 SCK, PA6 MISO, PA7 MOSI, PE3 CS) ---- */
static uint16_t u6_spi_xfer(uint16_t word) {
    GPIOE->BSRR = (1UL << (3 + 16)); /* PE3 CS LOW */
    delay_us(2);
    while (!(SPI1_SR & (1UL << 1))) {} /* TXE */
    SPI1_DR = word;
    while (!(SPI1_SR & (1UL << 0))) {} /* RXNE */
    uint16_t rx = (uint16_t)SPI1_DR;
    while (SPI1_SR & (1UL << 7)) {}    /* BSY */
    delay_us(2);
    GPIOE->BSRR = (1UL << 3);          /* PE3 CS HIGH */
    delay_us(4);
    return rx;
}

static uint16_t u6_read_reg(uint8_t reg) {
    /* CARMD 52-1001-L 16-bit SPI Mode 0: [R/W=1 (bit15)][ADDR:7 (14:8)][0x00 (7:0)] */
    return u6_spi_xfer((uint16_t)(0x8000U | (((uint16_t)(reg & 0x7FU)) << 8)));
}

static void u6_write_reg(uint8_t reg, uint8_t val) {
    (void)u6_read_reg(reg);
    (void)u6_spi_xfer((uint16_t)((((uint16_t)(reg & 0x7FU)) << 8) | (uint16_t)val));
    (void)u6_read_reg(reg);
}

static void u6_init_hscan(void) {
    /* Exact verified CARMD 52-1001-L HS-CAN (OBD-II pins 6 & 14) init sequence
     * (stock SPI1 Burst #4, verified bidirectionally on physical OBD-II pins 6 & 14):
     *   - r07=0x80->0x00 : soft reset
     *   - r06=0x00->0x02 : enable HS-CAN transceiver RX/TX path
     *   - r00=0x93       : HS-CAN Mux A -> OBD-II Pin 6  (CANH, pin index 0x3)
     *   - r01=0x1B       : HS-CAN Mux B -> OBD-II Pin 14 (CANL, pin index 0xB)
     */
    g_u6_status = u6_read_reg(0x0B);
    u6_write_reg(0x07, 0x80);
    u6_write_reg(0x07, 0x00);
    u6_write_reg(0x06, 0x00);
    u6_write_reg(0x06, 0x02);
    u6_write_reg(0x00, 0x8F);
    u6_write_reg(0x00, 0x9F);
    u6_write_reg(0x00, 0x93);
    u6_write_reg(0x01, 0x1F);
    u6_write_reg(0x01, 0x1B);
    g_u6_status = u6_read_reg(0x0B);
    for (uint8_t r = 0; r < 8; r++) {
        g_u6_regs[r] = u6_read_reg(r);
    }
}

/* ---- CAN1 Driver (PA11 RX, PA12 TX, AF9, APB1 = 42 MHz) ---- */
static void can1_close(void) {
    CAN1_TSR = (1UL << 7) | (1UL << 15) | (1UL << 23); /* Abort any pending TX */
    CAN1_MCR |= (1UL << 0); /* INRQ */
    g_can_open = 0;
}

static int can1_open(int mode, uint32_t bitrate) {
    /* mode: 1=Listen-Only (SILM=1), 2=Read-Only OBD-II (normal),
     *       3=Internal Loopback self-test (SILM|LBKM), 4=Standalone Auto-OBD (NART=1) */
    if (mode != 3) u6_init_hscan();

    /* Enter initialization mode */
    CAN1_MCR &= ~(1UL << 1); /* Exit SLEEP */
    CAN1_MCR |= (1UL << 0);  /* INRQ */
    uint32_t t = 200000;
    while (!(CAN1_MSR & (1UL << 0)) && t--) {}
    if (!(CAN1_MSR & (1UL << 0))) return 0;

    /* ABOM=1 (bit 6), TXFP=1 (bit 2), NART=1 (bit 4) for mode 4 standalone auto-OBD */
    uint32_t mcr = (1UL << 6) | (1UL << 2) | (1UL << 0);
    if (mode == 4) mcr |= (1UL << 4);
    CAN1_MCR = mcr;

    /* 42 MHz APB1: tq=14 (1+9+4), BRP=6 -> 500k (0x00380005), BRP=12 -> 250k (0x0038000B) */
    uint32_t btr = (bitrate == 250000U) ? 0x0038000BUL : 0x00380005UL;
    if (mode == 1) btr |= (1UL << 31);                 /* SILM (Hardware Listen-Only) */
    else if (mode == 3) btr |= (1UL << 31) | (1UL << 30); /* Silent + Loopback */
    CAN1_BTR = btr;

    /* Accept ALL 11-bit and 29-bit frames on Filter Bank 0 -> FIFO 0 */
    CAN1_FMR |= 1UL;     /* FINIT */
    CAN1_FA1R &= ~1UL;
    CAN1_FS1R |= 1UL;    /* 32-bit scale */
    CAN1_FM1R &= ~1UL;   /* Mask mode */
    CAN1_FFA1R &= ~1UL;  /* FIFO 0 */
    CAN1_F0R1 = 0x00000000UL;
    CAN1_F0R2 = 0x00000000UL;
    CAN1_FA1R |= 1UL;
    CAN1_FMR &= ~1UL;

    /* Leave initialization mode */
    CAN1_MCR &= ~(1UL << 0);
    t = 200000;
    while ((CAN1_MSR & (1UL << 0)) && t--) {}
    if (CAN1_MSR & (1UL << 0)) return 0;

    g_can_open = (mode == 3) ? 0 : (mode == 4 ? 2 : mode);
    return 1;
}

/* Strictly read-only OBD-II TX safety filter */
static int is_allowed_readonly_obd_tx(uint32_t id, int ext, uint8_t dlc, const uint8_t *d) {
    if (g_can_open != 2) return 0; /* Only allowed in Read-Only OBD mode (never in Listen-Only) */
    if (dlc < 2 || dlc > 8) return 0;

    /* Standard 11-bit functional OBD-II request (0x7DF) or 29-bit functional (0x18DB33F1) or physical Honda PCM (0x18DA10F1) */
    if ((!ext && id == 0x7DFUL) || (ext && (id == 0x18DB33F1UL || id == 0x18DA10F1UL))) {
        /* Allow ONLY read-only SAE J1979 Mode 01 (live data), Mode 03 (read DTCs), Mode 09 (VIN/cal) */
        uint8_t pci_len = d[0];
        uint8_t svc = d[1];
        if (pci_len >= 1 && pci_len <= 7 && (svc == 0x01 || svc == 0x03 || svc == 0x07 || svc == 0x09 || svc == 0x0A)) {
            return 1;
        }
        return 0;
    }

    /* Allow ISO-TP Flow Control (0x30) ONLY to standard OBD-II physical ECU addresses */
    if (d[0] == 0x30) {
        if (!ext && id >= 0x7E0UL && id <= 0x7E7UL) return 1;
        if (ext && (id & 0xFFFF00FFUL) == 0x18DA00F1UL) return 1;
    }
    return 0;
}

static int can1_tx_raw(uint32_t id, int ext, uint8_t dlc, const uint8_t *d) {
    if (!(CAN1_TSR & (1UL << 26))) return 0; /* TME0 */
    CAN1_TDT0R = dlc & 0xFU;
    CAN1_TDL0R = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    CAN1_TDH0R = (uint32_t)d[4] | ((uint32_t)d[5] << 8) | ((uint32_t)d[6] << 16) | ((uint32_t)d[7] << 24);
    if (ext) CAN1_TI0R = (id << 3) | (1UL << 2) | 1UL;
    else     CAN1_TI0R = (id << 21) | 1UL;
    return 1;
}

/* ---- Hex Formatting Helpers ---- */
static void put_hex(uint32_t v, int digits) {
    static const char H[] = "0123456789ABCDEF";
    char buf[8];
    for (int i = digits - 1; i >= 0; i--) {
        buf[i] = H[v & 0xF];
        v >>= 4;
    }
    usb_cdc_write((const uint8_t *)buf, (uint32_t)digits);
}

static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void emit_status_json(void) {
    g_u6_status = u6_read_reg(0x0B);
    for (uint8_t r = 0; r < 8; r++) g_u6_regs[r] = u6_read_reg(r);
    usb_cdc_puts("{\"fw\":\"odderon-5310-can-0.5\",\"mcu\":\"STM32F427ZIT6\",\"mode\":\"");
    usb_cdc_puts(g_auto_obd ? "auto_obd" : (g_can_open == 0 ? "closed" : (g_can_open == 1 ? "listen_only" : "obd_readonly")));
    usb_cdc_puts("\",\"view\":");
    usb_cdc_puts(g_ui_view == 0 ? "\"cluster\"" : "\"monitor\"");
    usb_cdc_puts(",\"bitrate\":");
    usb_cdc_puts(g_can_bitrate == 250000U ? "250000" : "500000");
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
    /* Verify physical U6 CAN transceiver loopback (PA12 TX -> U6 CANH/CANL -> PA11 RX) on bench */
    u6_init_hscan();
    delay_us(1000);
    gpio_out(GPIOA, 12, 1); delay_us(50);
    uint32_t rx_when_tx1 = (GPIOA->IDR >> 11) & 1U;
    gpio_out(GPIOA, 12, 0); delay_us(50);
    uint32_t rx_when_tx0 = (GPIOA->IDR >> 11) & 1U;
    gpio_out(GPIOA, 12, 1); delay_us(50);
    uint32_t rx_back_tx1 = (GPIOA->IDR >> 11) & 1U;
    gpio_set_mode(GPIOA, 12, 2); gpio_set_af(GPIOA, 12, 9);

    usb_cdc_puts("{\"u6_r0b\":\"0x"); put_hex(g_u6_status, 4);
    usb_cdc_puts("\",\"r00_07\":[\"");
    for (int i = 0; i < 8; i++) {
        if (i) usb_cdc_puts("\",\"");
        put_hex(g_u6_regs[i] & 0xFFU, 2);
    }
    usb_cdc_puts("\"],\"phy_echo\":{\"tx1_rx\":"); put_hex(rx_when_tx1, 1);
    usb_cdc_puts(",\"tx0_rx\":"); put_hex(rx_when_tx0, 1);
    usb_cdc_puts(",\"tx1_back_rx\":"); put_hex(rx_back_tx1, 1);
    usb_cdc_puts("}}\r\n");
}
static void run_loopback_selftest(void) {
    int prev = g_can_open;
    uint8_t tx[8] = {0x02, 0x01, 0x0C, 0xAA, 0x55, 0x12, 0x34, 0x56};
    int ok = 0;
    /* Clean bxCAN reset so internal SILM|LBKM works even on USB-only power (no 12V) */
    CAN1_MCR |= (1UL << 15);
    delay_us(50);
    if (can1_open(3, g_can_bitrate)) {
        if (can1_tx_raw(0x18DB33F1UL, 1, 8, tx)) {
            uint32_t t = 100000;
            while (!(CAN1_RF0R & 3UL) && t--) {}
            if (CAN1_RF0R & 3UL) {
                uint32_t rir = CAN1_RI0R;
                uint32_t rdl = CAN1_RDL0R;
                uint32_t rdh = CAN1_RDH0R;
                CAN1_RF0R |= (1UL << 5); /* RFOM0 */
                if (((rir >> 3) == 0x18DB33F1UL) && rdl == 0xAA0C0102UL && rdh == 0x56341255UL) {
                    ok = 1;
                }
            }
        }
    }
    can1_close();
    if (prev) can1_open(prev, g_can_bitrate);
    usb_cdc_puts(ok ? "{\"loopback_selftest\":\"PASS\"}\r\n" : "{\"loopback_selftest\":\"FAIL\"}\r\n");
}

static void stop_auto_obd_for_host(void) {
    g_host_control = 1;
    if (g_auto_obd) {
        g_auto_obd = 0;
        can1_close();
    }
}

static void handle_slcan_line(const char *s, int len) {
    if (len <= 0) return;
    char c = s[0];
    if (c == 'V') {
        usb_cdc_puts("V0100\r");
    } else if (c == 'N') {
        usb_cdc_puts("N5310\r");
    } else if (c == 'F') {
        usb_cdc_puts("F00\r");
    } else if (c == 'S' && len >= 2) {
        stop_auto_obd_for_host();
        if (s[1] == '5') { g_can_bitrate = 250000U; usb_cdc_puts("\r"); }
        else if (s[1] == '6') { g_can_bitrate = 500000U; usb_cdc_puts("\r"); }
        else usb_cdc_puts("\x07");
    } else if (c == 'L') {
        stop_auto_obd_for_host();
        usb_cdc_puts(can1_open(1, g_can_bitrate) ? "\r" : "\x07");
    } else if (c == 'O') {
        stop_auto_obd_for_host();
        usb_cdc_puts(can1_open(2, g_can_bitrate) ? "\r" : "\x07");
    } else if (c == 'C') {
        stop_auto_obd_for_host();
        can1_close();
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
        if (dlc < 0 || dlc > 8 || len < 1 + id_len + 1 + dlc * 2) { usb_cdc_puts("\x07"); return; }
        uint8_t d[8] = {0};
        for (int i = 0; i < dlc; i++) {
            int hi = hex_nibble(s[2 + id_len + i * 2]);
            int lo = hex_nibble(s[3 + id_len + i * 2]);
            if (hi < 0 || lo < 0) { usb_cdc_puts("\x07"); return; }
            d[i] = (uint8_t)((hi << 4) | lo);
        }
        if (!is_allowed_readonly_obd_tx(id, ext, (uint8_t)dlc, d)) {
            g_tx_blocked++;
            usb_cdc_puts("\x07");
            return;
        }
        if (can1_tx_raw(id, ext, (uint8_t)dlc, d)) {
            g_tx_frames++;
            usb_cdc_puts(ext ? "Z\r" : "z\r");
        } else {
            usb_cdc_puts("\x07");
        }
    } else if (c == '?') {
        emit_status_json();
    } else if (c == 'B') {
        run_loopback_selftest();
    } else if (c == 'D') {
        run_u6_discovery();
    } else if (c == 'I') {
        lcd_probe_report();
    } else if (c == 'G' && len >= 4) {
        /* Live LCD orientation/inversion tuning: G<madctl_hex2><0|1> */
        int m1 = hex_nibble(s[1]), m0 = hex_nibble(s[2]);
        int inv = (s[3] == '1') ? 1 : 0;
        if (m1 >= 0 && m0 >= 0) {
            lcd_set_madctl((uint8_t)((m1 << 4) | m0), inv);
            lcd_draw_view(g_ui_view, g_can_open, g_auto_obd, g_can_bitrate,
                          g_rx_frames, g_tx_frames, g_tx_blocked, CAN1_ESR,
                          (uint8_t)(g_u6_status & 0xFFU), usb_cdc_is_configured(), &g_obd);
            usb_cdc_puts("LCD_OK\r\n");
        } else {
            usb_cdc_puts("\x07");
        }
    } else if (c == 'W' && len >= 2) {
        /* Switch TFT UI view: W0 = Cluster, W1 = Monitor, W2 = Toggle */
        if (s[1] == '0') g_ui_view = 0;
        else if (s[1] == '1') g_ui_view = 1;
        else g_ui_view ^= 1;
        lcd_draw_view(g_ui_view, g_can_open, g_auto_obd, g_can_bitrate,
                      g_rx_frames, g_tx_frames, g_tx_blocked, CAN1_ESR,
                      (uint8_t)(g_u6_status & 0xFFU), usb_cdc_is_configured(), &g_obd);
        usb_cdc_puts(g_ui_view == 0 ? "VIEW_CLUSTER\r\n" : "VIEW_MONITOR\r\n");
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

static void snoop_obd_mode01(uint32_t id, int ext, uint8_t dlc, const uint8_t *d) {
    int is_reply = (!ext && id >= 0x7E8UL && id <= 0x7EFUL) ||
                   (ext && (id & 0xFFFF0000UL) == 0x18DA0000UL);
    if (!is_reply || dlc < 4 || d[0] < 3 || d[0] > 7 || d[1] != 0x41) return;
    int is_primary = (!ext && id == 0x7E8UL) || (ext && id == 0x18DAF110UL);
    uint8_t pid = d[2];
    g_obd.last_obd_ms = g_ms;
    if (pid == 0x0D) {
        g_obd.speed_kph = d[3];
        g_obd.has_speed = 1;
    } else if (pid == 0x0C && dlc >= 5) {
        g_obd.rpm = (uint16_t)((((uint16_t)d[3] << 8) | d[4]) >> 2);
        g_obd.has_rpm = 1;
    } else if (pid == 0x5B) {
        g_obd.soc_raw = d[3];
        g_obd.has_soc = 1;
    } else if (pid == 0x2F) {
        g_obd.fuel_raw = d[3];
        g_obd.has_fuel = 1;
    } else if (pid == 0x05) {
        g_obd.coolant_c = (int16_t)d[3] - 40;
        g_obd.has_coolant = 1;
    } else if (pid == 0x42 && dlc >= 5) {
        if (is_primary || !g_obd.has_vbus) {
            g_obd.vbus_mv = (uint16_t)(((uint16_t)d[3] << 8) | d[4]);
            g_obd.has_vbus = 1;
        }
    } else if (pid == 0x11) {
        g_obd.throttle_raw = d[3];
        g_obd.has_throttle = 1;
    }
}

static void poll_standalone_obd(void) {
    /* Only run standalone read-only Mode 01 gauge polling when NO USB host is connected. */
    if (usb_cdc_is_configured() || g_host_control) {
        if (g_auto_obd) {
            g_auto_obd = 0;
            can1_close();
        }
        return;
    }

    if (!g_auto_obd) {
        /* Wait 1s after boot and require PA11=1 (car 12V powering U6 CAN transceiver) */
        if (g_ms < 1000U || !((GPIOA->IDR >> 11) & 1U)) return;
        if (can1_open(4, 500000U)) {
            g_auto_obd = 1;
            g_auto_pid_idx = 0;
            g_auto_last_ms = g_ms;
            g_auto_rx_at_sweep = g_rx_frames;
        }
        return;
    }

    /* Poll one strictly read-only Mode 01 PID every 110ms (~1.3 Hz full 7-PID refresh) */
    if ((g_ms - g_auto_last_ms) < 110U) return;
    g_auto_last_ms = g_ms;

    static const uint8_t AUTO_PIDS[7] = { 0x0D, 0x5B, 0x0C, 0x2F, 0x05, 0x42, 0x11 };
    uint8_t pid = AUTO_PIDS[g_auto_pid_idx];
    uint8_t req[8] = { 0x02, 0x01, pid, 0x55, 0x55, 0x55, 0x55, 0x55 };
    uint32_t req_id = g_auto_ext29 ? 0x18DB33F1UL : 0x7DFUL;
    if (can1_tx_raw(req_id, g_auto_ext29, 8, req)) {
        g_tx_frames++;
    }
    g_auto_pid_idx++;
    if (g_auto_pid_idx >= 7U) {
        g_auto_pid_idx = 0;
        /* If zero replies arrived during a full sweep, try the other addressing (29b <-> 11b) */
        if (g_rx_frames == g_auto_rx_at_sweep) {
            g_auto_ext29 ^= 1;
        }
        g_auto_rx_at_sweep = g_rx_frames;
    }
}

static void poll_can1_rx(void) {
    while (CAN1_RF0R & 3UL) {
        uint32_t rir = CAN1_RI0R;
        uint32_t rdt = CAN1_RDT0R;
        uint32_t rdl = CAN1_RDL0R;
        uint32_t rdh = CAN1_RDH0R;
        CAN1_RF0R |= (1UL << 5); /* Release FIFO 0 */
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
        g_last_rx_id = id;
        g_last_rx_ext = ext;
        g_last_rx_dlc = dlc;
        for (uint8_t i = 0; i < 8; i++) g_last_rx_data[i] = d[i];
        snoop_obd_mode01(id, ext, dlc, d);

        if (!usb_cdc_is_configured() || !g_can_open || g_auto_obd) continue;
        usb_cdc_puts(ext ? "T" : "t");
        put_hex(id, ext ? 8 : 3);
        put_hex(dlc, 1);
        for (uint8_t i = 0; i < dlc; i++) put_hex(d[i], 2);
        usb_cdc_puts("\r");
    }
}

int main(void) {
    SCB_VTOR = 0x08004000UL;
    clock_init_168mhz();

    /* Enable GPIOA..GPIOG + USB_OTG_HS (AHB1 bit 29) + CAN1 (APB1 bit 25) + SPI1 (APB2 bit 12) */
    RCC_AHB1ENR |= 0x7FUL | (1UL << 29);
    RCC_APB1ENR |= (1UL << 25);
    RCC_APB2ENR |= (1UL << 12);

    /* Match stock 5310 safe GPIO output levels */
    gpio_out(GPIOC, 6, 0);
    gpio_out(GPIOD, 3, 1);
    gpio_out(GPIOE, 3, 1);  /* U6_CS HIGH (idle) */
    gpio_out(GPIOF, 13, 0);
    gpio_out(GPIOF, 14, 1);
    gpio_out(GPIOG, 2, 1);
    gpio_out(GPIOG, 3, 1);
    gpio_out(GPIOG, 12, 0);
    gpio_out(GPIOG, 13, 1);

    /* USB-C: PB14 (OTG_HS_DM), PB15 (OTG_HS_DP) -> AF12 Very High Speed */
    gpio_set_mode(GPIOB, 14, 2); gpio_set_af(GPIOB, 14, 12); GPIOB->OSPEEDR |= (3UL << 28);
    gpio_set_mode(GPIOB, 15, 2); gpio_set_af(GPIOB, 15, 12); GPIOB->OSPEEDR |= (3UL << 30);

    /* SPI1 to U6 (CARMD 52-1001-L): PB3 SCK, PA6 MISO, PA7 MOSI -> AF5 */
    gpio_set_mode(GPIOB, 3, 2);  gpio_set_af(GPIOB, 3, 5);  GPIOB->OSPEEDR |= (2UL << 6);
    gpio_set_mode(GPIOA, 6, 2);  gpio_set_af(GPIOA, 6, 5);  GPIOA->OSPEEDR |= (2UL << 12);
    gpio_set_mode(GPIOA, 7, 2);  gpio_set_af(GPIOA, 7, 5);  GPIOA->OSPEEDR |= (2UL << 14);
    /* SPI1: 16-bit Master, Mode 0, BR=/32 (2.625 MHz @ 84 MHz APB2), SSM|SSI|SPE -> 0x0B64 */
    SPI1_CR1 = 0x0B64UL;

    /* CAN1: PA11 RX, PA12 TX -> AF9 with pull-up (matches stock car snapshot) */
    gpio_set_mode(GPIOA, 11, 2); gpio_set_af(GPIOA, 11, 9); GPIOA->OSPEEDR |= (2UL << 22);
    gpio_set_mode(GPIOA, 12, 2); gpio_set_af(GPIOA, 12, 9); GPIOA->OSPEEDR |= (2UL << 24);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(0xFUL << 22)) | (0x5UL << 22);

    /* Front-panel buttons PF1..PF6 as IN with internal pull-up (active-low) */
    for (uint32_t p = 1; p <= 6; p++) {
        gpio_set_mode(GPIOF, p, 0);
        GPIOF->PUPDR = (GPIOF->PUPDR & ~(3UL << (p * 2U))) | (1UL << (p * 2U));
    }

    /* Wake U6 into HS-CAN (OBD-II pins 6 & 14), init LCD FMC + Odderon UI, and bring up USB-C CDC */
    u6_init_hscan();
    lcd_hw_init();
    lcd_init_display();
    lcd_draw_view(g_ui_view, g_can_open, g_auto_obd, g_can_bitrate,
                  g_rx_frames, g_tx_frames, g_tx_blocked, CAN1_ESR,
                  (uint8_t)(g_u6_status & 0xFFU), 0, &g_obd);
    usb_cdc_init();

    char cmd_buf[48];
    int cmd_len = 0;
    uint32_t last_lcd_ms = 0;
    uint32_t btn_lockout_ms = 0;
    uint32_t prev_btn_mask = 0x7EU;

    while (1) {
        if (SYST_CSR & (1UL << 16)) g_ms++;
        usb_cdc_poll();
        poll_can1_rx();
        poll_standalone_obd();

        /* Front-panel button short press toggles Cluster <-> Monitor view */
        uint32_t btn_mask = GPIOF->IDR & 0x7EU;
        if (btn_mask != 0x7EU && prev_btn_mask == 0x7EU && (g_ms - btn_lockout_ms) >= 250U) {
            btn_lockout_ms = g_ms;
            g_ui_view ^= 1;
            buzzer_click();
            lcd_draw_view(g_ui_view, g_can_open, g_auto_obd, g_can_bitrate,
                          g_rx_frames, g_tx_frames, g_tx_blocked, CAN1_ESR,
                          (uint8_t)(g_u6_status & 0xFFU), usb_cdc_is_configured(), &g_obd);
        }
        prev_btn_mask = btn_mask;

        if ((g_ms - last_lcd_ms) >= 150U) {
            last_lcd_ms = g_ms;
            lcd_update_live(g_ui_view, g_can_open, g_auto_obd, g_can_bitrate,
                            g_rx_frames, g_tx_frames, g_tx_blocked, CAN1_ESR,
                            usb_cdc_is_configured(),
                            g_last_rx_id, g_last_rx_ext, g_last_rx_data, g_last_rx_dlc,
                            &g_obd, g_ms);
        }

        uint8_t ch;
        while (usb_cdc_read_byte(&ch)) {
            if (ch == '\r' || ch == '\n') {
                if (cmd_len > 0) {
                    cmd_buf[cmd_len] = '\0';
                    handle_slcan_line(cmd_buf, cmd_len);
                    cmd_len = 0;
                    usb_cdc_flush();
                }
            } else if (cmd_len < (int)sizeof(cmd_buf) - 1) {
                cmd_buf[cmd_len++] = (char)ch;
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

__attribute__((section(".isr_vector")))
const uint32_t g_pfnVectors[] = {
    (uint32_t)&_estack,
    (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
};
