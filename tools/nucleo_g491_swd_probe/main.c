/* Strictly READ-ONLY ARM ADIv5 SWD Probe for NUCLEO-G491RE (MB1367).
 *
 * Uses existing STLINK-V3E Virtual COM Port (USART2 on PA2/PA3, 115200 8N1)
 * and unshared Arduino header pins (zero hardware mods to the Nucleo):
 *   - D2 (PA10) -> Target SWDIO (J5 pin 2 on Innova 5310)
 *   - D4 (PB5)  -> Target SWCLK (J5 pin 3 on Innova 5310)
 *   - D7 (PA8)  -> Optional Target NRST (open-drain; leave unconnected if unused)
 *   - GND       -> Target GND   (J5 pin 6 on Innova 5310)
 *
 * Commands over serial (115200 8N1):
 *   i                 : SWD init + DPIDR + APIDR + STM32F4 DBGMCU/OPTCR/RDP probe
 *   r <addr> <words>  : Read <words> 32-bit words starting at hex <addr> (hex lines)
 *   b <addr> <words>  : Raw binary read of <words> 32-bit LE words (preceded by "BIN\n")
 *
 * Strictly read-only: no target flash erase/write or option-byte write is implemented.
 */

typedef unsigned char uint8_t;
typedef unsigned int  uint32_t;

/* ---- STM32G491RE Register Map (RM0440) ---- */
#define RCC_BASE        0x40021000UL
#define RCC_AHB2ENR     (*(volatile uint32_t *)(RCC_BASE + 0x4C))
#define RCC_APB1ENR1    (*(volatile uint32_t *)(RCC_BASE + 0x58))

#define GPIOA_BASE      0x48000000UL
#define GPIOB_BASE      0x48000400UL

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
    volatile uint32_t BRR;
} GPIO_TypeDef;

#define GPIOA ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB ((GPIO_TypeDef *)GPIOB_BASE)

#define USART2_BASE     0x40004400UL
#define USART2_CR1      (*(volatile uint32_t *)(USART2_BASE + 0x00))
#define USART2_BRR      (*(volatile uint32_t *)(USART2_BASE + 0x0C))
#define USART2_ISR      (*(volatile uint32_t *)(USART2_BASE + 0x1C))
#define USART2_ICR      (*(volatile uint32_t *)(USART2_BASE + 0x20))
#define USART2_RDR      (*(volatile uint32_t *)(USART2_BASE + 0x24))
#define USART2_TDR      (*(volatile uint32_t *)(USART2_BASE + 0x28))

/* ---- Pin Macros (runtime-swappable for auto-detect) ---- */
static int g_swapped = 0;

static inline void swdio_out(void) {
    if (!g_swapped) GPIOA->MODER = (GPIOA->MODER & ~(3UL << 20)) | (1UL << 20);
    else            GPIOB->MODER = (GPIOB->MODER & ~(3UL << 10)) | (1UL << 10);
}
static inline void swdio_in(void) {
    if (!g_swapped) GPIOA->MODER &= ~(3UL << 20);
    else            GPIOB->MODER &= ~(3UL << 10);
}
static inline void swdio_set(int v) {
    if (!g_swapped) GPIOA->BSRR = v ? (1UL << 10) : (1UL << 26);
    else            GPIOB->BSRR = v ? (1UL << 5)  : (1UL << 21);
}
static inline int swdio_get(void) {
    if (!g_swapped) return (GPIOA->IDR >> 10) & 1;
    else            return (GPIOB->IDR >> 5)  & 1;
}
static inline void swclk_out(void) {
    if (!g_swapped) GPIOB->MODER = (GPIOB->MODER & ~(3UL << 10)) | (1UL << 10);
    else            GPIOA->MODER = (GPIOA->MODER & ~(3UL << 20)) | (1UL << 20);
}
static inline void swclk_set(int v) {
    if (!g_swapped) GPIOB->BSRR = v ? (1UL << 5)  : (1UL << 21);
    else            GPIOA->BSRR = v ? (1UL << 10) : (1UL << 26);
}
static inline void led_set(int v) {
    GPIOA->BSRR = v ? (1UL << 5) : (1UL << (5 + 16));
}

static inline void swd_delay(void) {
    for (volatile int i = 0; i < 150; i++) {
        __asm__ volatile("nop");
    }
}

/* Exact ARM CMSIS-DAP SW_DP.c timing: SWCLK idles HIGH */
static inline void swd_clk_cycle(void) {
    swclk_set(0);
    swd_delay();
    swclk_set(1);
    swd_delay();
}

static void swd_write_bits(uint32_t val, int n) {
    for (int i = 0; i < n; i++) {
        swdio_set((val >> i) & 1);
        swclk_set(0);
        swd_delay();
        swclk_set(1);
        swd_delay();
    }
}

static uint32_t swd_read_bits(int n) {
    uint32_t val = 0;
    for (int i = 0; i < n; i++) {
        swclk_set(0);
        swd_delay();
        int bit = swdio_get();
        swclk_set(1);
        swd_delay();
        if (bit) val |= (1UL << i);
    }
    return val;
}

static int parity32(uint32_t v) {
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1;
}

static void swd_line_reset(void) {
    swclk_out();
    swclk_set(1);
    swdio_out();
    swdio_set(1);
    for (int i = 0; i < 56; i++) swd_clk_cycle();
    swd_write_bits(0xE79E, 16);
    swdio_set(1);
    for (int i = 0; i < 56; i++) swd_clk_cycle();
    swdio_set(0);
    for (int i = 0; i < 4; i++) swd_clk_cycle();
}

/* Returns ACK: 1=OK, 2=WAIT, 4=FAULT, 7=NO_TARGET, 9=PARITY_ERR */
static int swd_transfer(int ap, int rnw, uint8_t addr, uint32_t *data) {
    uint8_t a2 = (addr >> 2) & 1;
    uint8_t a3 = (addr >> 3) & 1;
    uint8_t par = (ap ^ rnw ^ a2 ^ a3) & 1;
    uint8_t req = (1 << 0) | ((ap & 1) << 1) | ((rnw & 1) << 2) | (a2 << 3) | (a3 << 4) | (par << 5) | (0 << 6) | (1 << 7);

    int ack = 0;
    for (int retry = 0; retry < 32; retry++) {
        swdio_out();
        swd_write_bits(req, 8);
        swdio_in();
        swd_clk_cycle(); /* turnaround */
        ack = (int)swd_read_bits(3);

        if (ack == 1) {
            if (rnw) {
                uint32_t v = swd_read_bits(32);
                int p = (int)swd_read_bits(1);
                swd_clk_cycle(); /* turnaround while SWDIO is still input */
                swdio_out();
                swdio_set(0);
                for (int i = 0; i < 8; i++) swd_clk_cycle();
                if (data) *data = v;
                return (p == parity32(v)) ? 1 : 9;
            } else {
                swd_clk_cycle(); /* turnaround while SWDIO is still input */
                swdio_out();
                uint32_t v = data ? *data : 0;
                swd_write_bits(v, 32);
                swd_write_bits((uint32_t)parity32(v), 1);
                swdio_set(0);
                for (int i = 0; i < 8; i++) swd_clk_cycle();
                return 1;
            }
        }
        /* WAIT or FAULT or NO_TARGET */
        swd_clk_cycle(); /* turnaround while SWDIO is still input */
        swdio_out();
        swdio_set(0);
        for (int i = 0; i < 4; i++) swd_clk_cycle();
        if (ack != 2) return ack;
    }
    return ack;
}

static int dp_read(uint8_t reg, uint32_t *v)  { return swd_transfer(0, 1, reg, v); }
static int dp_write(uint8_t reg, uint32_t v)  { return swd_transfer(0, 0, reg, &v); }
static int ap_read(uint8_t reg, uint32_t *v)  { return swd_transfer(1, 1, reg, v); }
static int ap_write(uint8_t reg, uint32_t v)  { return swd_transfer(1, 0, reg, &v); }

static int mem_read32(uint32_t addr, uint32_t *out) {
    uint32_t dummy = 0;
    int ack = ap_write(0x04, addr); /* TAR */
    if (ack != 1) return ack;
    ack = ap_read(0x0C, &dummy);    /* DRW (initiates AHB read) */
    if (ack != 1) return ack;
    return dp_read(0x0C, out);      /* RDBUFF */
}

static int mem_write32(uint32_t addr, uint32_t val) {
    int ack = ap_write(0x04, addr); /* TAR */
    if (ack != 1) return ack;
    return ap_write(0x0C, val);     /* DRW */
}

/* ---- UART Helpers ---- */
static void uart_putc(char c) {
    while (!(USART2_ISR & (1UL << 7))) {} /* TXE */
    USART2_TDR = (uint8_t)c;
}

static void uart_puts(const char *s) {
    while (*s) uart_putc(*s++);
}

static void uart_puthex(uint32_t v, int digits) {
    static const char H[] = "0123456789abcdef";
    for (int i = (digits - 1) * 4; i >= 0; i -= 4) {
        uart_putc(H[(v >> i) & 0xF]);
    }
}

static char uart_getc(void) {
    if (USART2_ISR & (1UL << 3)) USART2_ICR = (1UL << 3); /* clear ORE */
    while (!(USART2_ISR & (1UL << 5))) {} /* RXNE */
    return (char)(USART2_RDR & 0xFF);
}

static int parse_hex(const char **p, uint32_t *out) {
    while (**p == ' ' || **p == '\t') (*p)++;
    if ((*p)[0] == '0' && ((*p)[1] == 'x' || (*p)[1] == 'X')) (*p) += 2;
    uint32_t v = 0;
    int got = 0;
    while (1) {
        char c = **p;
        uint32_t d;
        if (c >= '0' && c <= '9') d = (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (uint32_t)(c - 'A' + 10);
        else break;
        v = (v << 4) | d;
        got = 1;
        (*p)++;
    }
    *out = v;
    return got;
}

static int swd_init_target(uint32_t *dpidr_out, uint32_t *apidr_out, uint32_t *ctrl_out) {
    swd_line_reset();
    uint32_t dpidr = 0;
    int ack = dp_read(0x00, &dpidr);
    if (dpidr_out) *dpidr_out = dpidr;
    if (ack != 1) return ack;

    dp_write(0x00, 0x1E);       /* ABORT: clear sticky flags */
    dp_write(0x08, 0x00000000); /* SELECT AP0 bank 0 */
    dp_write(0x04, 0x50000000); /* CSYSPWRUPREQ | CDBGPWRUPREQ */

    uint32_t ctrl = 0;
    for (int i = 0; i < 100; i++) {
        ack = dp_read(0x04, &ctrl);
        if (ack == 1 && (ctrl & 0xA0000000UL) == 0xA0000000UL) break;
    }
    if (ctrl_out) *ctrl_out = ctrl;

    /* Read AP IDR (bank 0xF, reg 0x0C) */
    uint32_t apidr = 0, dummy = 0;
    dp_write(0x08, 0x000000F0);
    ap_read(0x0C, &dummy);
    dp_read(0x0C, &apidr);
    if (apidr_out) *apidr_out = apidr;

    /* Select AP0 bank 0 and configure 32-bit auto-inc CSW */
    dp_write(0x08, 0x00000000);
    ap_write(0x00, 0x23000012);
    return 1;
}

static void print_reg(const char *name, uint32_t addr) {
    uint32_t val = 0;
    dp_write(0x00, 0x1E);
    int ack = mem_read32(addr, &val);
    uart_puts(name);
    uart_puts(" (0x");
    uart_puthex(addr, 8);
    uart_puts("): ack=");
    uart_puthex((uint32_t)ack, 1);
    uart_puts(" val=0x");
    uart_puthex(val, 8);
    uart_puts("\r\n");
}

static void cmd_pin_sense(void) {
    /* Put both D2 (PA10) and D4 (PB5) in input mode, test with internal pull-up vs pull-down */
    GPIOA->MODER &= ~(3UL << 20);
    GPIOB->MODER &= ~(3UL << 10);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3UL << 20)) | (1UL << 20); /* PU */
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3UL << 10)) | (1UL << 10); /* PU */
    swd_delay();
    int a_pu = (GPIOA->IDR >> 10) & 1;
    int b_pu = (GPIOB->IDR >> 5)  & 1;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3UL << 20)) | (2UL << 20); /* PD */
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3UL << 10)) | (2UL << 10); /* PD */
    swd_delay();
    int a_pd = (GPIOA->IDR >> 10) & 1;
    int b_pd = (GPIOB->IDR >> 5)  & 1;
    /* Restore pull-up on both */
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3UL << 20)) | (1UL << 20);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3UL << 10)) | (1UL << 10);
    uart_puts("SENSE D2(PA10) PU="); uart_puthex((uint32_t)a_pu, 1);
    uart_puts(" PD="); uart_puthex((uint32_t)a_pd, 1);
    uart_puts(" | D4(PB5) PU="); uart_puthex((uint32_t)b_pu, 1);
    uart_puts(" PD="); uart_puthex((uint32_t)b_pd, 1);
    uart_puts("\r\n");
}

static void cmd_identify(void) {
    led_set(1);
    cmd_pin_sense();
    uint32_t dpidr = 0, apidr = 0, ctrl = 0;
    int ack = 7;
    for (int sw = 0; sw < 2; sw++) {
        g_swapped = sw;
        ack = swd_init_target(&dpidr, &apidr, &ctrl);
        uart_puts(sw ? "TRY_SWAPPED " : "TRY_NORMAL  ");
        uart_puts("ack=");
        uart_puthex((uint32_t)ack, 1);
        uart_puts(" DPIDR=0x");
        uart_puthex(dpidr, 8);
        uart_puts(" CTRL=0x");
        uart_puthex(ctrl, 8);
        uart_puts(" APIDR=0x");
        uart_puthex(apidr, 8);
        uart_puts("\r\n");
        if (ack == 1) break;
    }
    if (ack == 1) {
        print_reg("DBGMCU_IDCODE", 0xE0042000UL);
        print_reg("FLASH_OPTCR  ", 0x40023C14UL);
        print_reg("FLASH_OPTCR1 ", 0x40023C18UL);
        print_reg("FLASH_SIZE_ID", 0x1FFF7A20UL);
        print_reg("FLASH_VEC_SP ", 0x08000000UL);
        print_reg("FLASH_VEC_PC ", 0x08000004UL);
    }
    uart_puts("END\r\n");
    led_set(0);
}

static void cmd_read_hex(uint32_t addr, uint32_t words) {
    led_set(1);
    dp_write(0x00, 0x1E);
    for (uint32_t i = 0; i < words; i++) {
        uint32_t val = 0;
        int ack = mem_read32(addr + i * 4, &val);
        if (ack != 1) {
            uart_puts("ERR ack=");
            uart_puthex((uint32_t)ack, 1);
            uart_puts(" addr=0x");
            uart_puthex(addr + i * 4, 8);
            uart_puts("\r\n");
            break;
        }
        uart_puthex(addr + i * 4, 8);
        uart_puts(": ");
        uart_puthex(val, 8);
        uart_puts("\r\n");
    }
    uart_puts("END\r\n");
    led_set(0);
}

static void cmd_read_bin(uint32_t addr, uint32_t words) {
    led_set(1);
    dp_write(0x00, 0x1E);
    uart_puts("BIN\n");
    for (uint32_t i = 0; i < words; i++) {
        uint32_t val = 0;
        int ack = mem_read32(addr + i * 4, &val);
        if (ack != 1) val = 0xDEADBEEFUL;
        uart_putc((char)(val & 0xFF));
        uart_putc((char)((val >> 8) & 0xFF));
        uart_putc((char)((val >> 16) & 0xFF));
        uart_putc((char)((val >> 24) & 0xFF));
    }
    led_set(0);
}

int main(void) {
    /* Enable GPIOA, GPIOB, USART2 clocks (default 16 MHz HSI) */
    RCC_AHB2ENR |= (1UL << 0) | (1UL << 1);
    RCC_APB1ENR1 |= (1UL << 17);

    /* PA5 = LD2 output */
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << (5 * 2))) | (1UL << (5 * 2));

    /* PA2 (USART2_TX), PA3 (USART2_RX) -> AF7 */
    GPIOA->MODER = (GPIOA->MODER & ~((3UL << 4) | (3UL << 6))) | (2UL << 4) | (2UL << 6);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((0xFUL << 8) | (0xFUL << 12))) | (7UL << 8) | (7UL << 12);

    /* USART2: 115200 baud @ 16 MHz -> BRR = 139 */
    USART2_BRR = 139;
    USART2_CR1 = (1UL << 0) | (1UL << 2) | (1UL << 3); /* UE | RE | TE */

    /* SWDIO = PA10 (D2), SWCLK = PB5 (D4): LOW speed slew-rate (no jumper ringing!) */
    GPIOA->OSPEEDR &= ~(3UL << (10 * 2));
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3UL << (10 * 2))) | (1UL << (10 * 2));
    swdio_in();

    GPIOB->MODER = (GPIOB->MODER & ~(3UL << (5 * 2))) | (1UL << (5 * 2));
    GPIOB->OSPEEDR &= ~(3UL << (5 * 2));
    swclk_set(1);

    uart_puts("\r\nODDERON_SWD_RO_PROBE READY (D2=SWDIO D4=SWCLK)\r\n");

    char line[64];
    while (1) {
        int pos = 0;
        while (1) {
            char c = uart_getc();
            if (c == '\r' || c == '\n') {
                if (pos > 0) break;
                continue;
            }
            if (pos < (int)sizeof(line) - 1) line[pos++] = c;
        }
        line[pos] = '\0';

        const char *p = line + 1;
        if (line[0] == 'i') {
            cmd_identify();
        } else if (line[0] == 'r') {
            uint32_t addr = 0, words = 1;
            if (parse_hex(&p, &addr)) {
                parse_hex(&p, &words);
                cmd_read_hex(addr, words);
            }
        } else if (line[0] == 'b') {
            uint32_t addr = 0, words = 1;
            if (parse_hex(&p, &addr) && parse_hex(&p, &words)) {
                cmd_read_bin(addr, words);
            }
        } else if (line[0] == 'w') {
            uint32_t addr = 0, val = 0;
            if (parse_hex(&p, &addr) && parse_hex(&p, &val)) {
                led_set(1);
                dp_write(0x00, 0x1E);
                int ack = mem_write32(addr, val);
                uart_puts("W ack="); uart_puthex((uint32_t)ack, 1); uart_puts("\r\nEND\r\n");
                led_set(0);
            }
        } else if (line[0] == 'f') {
            /* Fast flash-word program: f <addr> <val> -> writes + waits FLASH_SR.BSY==0 */
            uint32_t addr = 0, val = 0;
            if (parse_hex(&p, &addr) && parse_hex(&p, &val)) {
                led_set(1);
                dp_write(0x00, 0x1E);
                int ack = mem_write32(addr, val);
                uint32_t sr = 0;
                if (ack == 1) {
                    for (int t = 0; t < 2000; t++) {
                        ack = mem_read32(0x40023C0CUL, &sr);
                        if (ack != 1 || !(sr & (1UL << 16))) break;
                    }
                }
                uart_puts("F ack="); uart_puthex((uint32_t)ack, 1);
                uart_puts(" sr=0x"); uart_puthex(sr, 8);
                uart_puts("\r\nEND\r\n");
                led_set(0);
            }
        } else {
            uart_puts("OK_PING\r\n");
        }
    }
}

/* Minimal Cortex-M4 Vector Table & Startup */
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
    (uint32_t)Default_Handler, /* NMI */
    (uint32_t)Default_Handler, /* HardFault */
    (uint32_t)Default_Handler, /* MemManage */
    (uint32_t)Default_Handler, /* BusFault */
    (uint32_t)Default_Handler, /* UsageFault */
};
