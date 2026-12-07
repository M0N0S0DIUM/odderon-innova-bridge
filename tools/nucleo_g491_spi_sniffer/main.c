/* Passive 16-bit SPI1 Mode-0 Sniffer for NUCLEO-G491RE (MB1367).
 *
 * Matches Innova 5310 STM32F427 SPI1 CR1=0x0B64:
 *   16-bit, MSB-first, Mode 0 (CPOL=0, CPHA=0), ~2.625 MHz.
 *
 * Uses Software Slave Select (SSM=1, SSI=0) so ONLY 3 WIRES are needed:
 *   - D13 (PA5) -> 5310 SPI1_SCK  (PB3 test pad)
 *   - D11 (PA7) -> 5310 SPI1_MOSI (PA7 test pad)  [or swap to MISO pad to sniff U6 replies]
 *   - GND       -> 5310 GND       (J5 pin 6)
 *
 * Streams captured 16-bit words as hex over STLINK-V3E VCP (USART2 PA2/PA3 @ 115200 8N1),
 * grouping bursts separated by >5 ms idle gaps onto separate lines.
 */

typedef unsigned char  uint8_t;
typedef unsigned short uint16_t;
typedef unsigned int   uint32_t;

#define RCC_BASE        0x40021000UL
#define RCC_AHB2ENR     (*(volatile uint32_t *)(RCC_BASE + 0x4C))
#define RCC_APB1ENR1    (*(volatile uint32_t *)(RCC_BASE + 0x58))
#define RCC_APB2ENR     (*(volatile uint32_t *)(RCC_BASE + 0x60))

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

#define GPIOA ((GPIO_TypeDef *)0x48000000UL)

#define USART2_BASE     0x40004400UL
#define USART2_CR1      (*(volatile uint32_t *)(USART2_BASE + 0x00))
#define USART2_BRR      (*(volatile uint32_t *)(USART2_BASE + 0x0C))
#define USART2_ISR      (*(volatile uint32_t *)(USART2_BASE + 0x1C))
#define USART2_TDR      (*(volatile uint32_t *)(USART2_BASE + 0x28))

#define SPI1_BASE       0x40013000UL
#define SPI1_CR1        (*(volatile uint32_t *)(SPI1_BASE + 0x00))
#define SPI1_CR2        (*(volatile uint32_t *)(SPI1_BASE + 0x04))
#define SPI1_SR         (*(volatile uint32_t *)(SPI1_BASE + 0x08))
#define SPI1_DR8        (*(volatile uint8_t *)(SPI1_BASE + 0x0C))

/* SysTick for simple millisecond timestamps */
#define SYST_CSR        (*(volatile uint32_t *)0xE000E010UL)
#define SYST_RVR        (*(volatile uint32_t *)0xE000E014UL)
#define SYST_CVR        (*(volatile uint32_t *)0xE000E018UL)

#define RING_MASK 4095
static uint8_t  g_ring[4096];
static uint32_t g_ts[4096];
static uint32_t g_wr = 0, g_rd = 0;
static uint32_t g_ms = 0;

static inline void poll_spi(void) {
    if (SYST_CSR & (1UL << 16)) g_ms++;
    while (SPI1_SR & (1UL << 0)) {
        uint8_t b = SPI1_DR8;
        uint32_t next = (g_wr + 1) & RING_MASK;
        if (next != g_rd) {
            g_ring[g_wr] = b;
            g_ts[g_wr] = g_ms;
            g_wr = next;
        }
    }
}

static void uart_putc(char c) {
    while (!(USART2_ISR & (1UL << 7))) { poll_spi(); }
    USART2_TDR = (uint8_t)c;
}
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_puthex8(uint8_t v) {
    static const char H[] = "0123456789abcdef";
    uart_putc(H[(v >> 4) & 0xF]);
    uart_putc(H[v & 0xF]);
}
static void uart_puthex16(uint16_t v) {
    uart_puthex8((uint8_t)(v >> 8));
    uart_puthex8((uint8_t)(v & 0xFF));
}
static void uart_puthex32(uint32_t v) {
    uart_puthex16((uint16_t)(v >> 16));
    uart_puthex16((uint16_t)(v & 0xFFFF));
}

int main(void) {
    RCC_AHB2ENR |= (1UL << 0);   /* GPIOA */
    RCC_APB1ENR1 |= (1UL << 17); /* USART2 */
    RCC_APB2ENR |= (1UL << 12);  /* SPI1 */

    /* SysTick: 16 MHz / 16000 = 1 ms tick */
    SYST_RVR = 16000 - 1;
    SYST_CVR = 0;
    SYST_CSR = 5; /* ENABLE | CLKSOURCE=HCLK */

    /* PA2/PA3 -> USART2 AF7 */
    GPIOA->MODER = (GPIOA->MODER & ~((3UL << 4) | (3UL << 6))) | (2UL << 4) | (2UL << 6);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((0xFUL << 8) | (0xFUL << 12))) | (7UL << 8) | (7UL << 12);
    USART2_BRR = 139; /* 115200 @ 16 MHz */
    USART2_CR1 = (1UL << 0) | (1UL << 3); /* UE | TE */

    /* PA5(SCK, D13), PA7(MOSI, D11) -> SPI1 AF5 (input-only slave; LD2 on PA5 stays harmless) */
    GPIOA->MODER = (GPIOA->MODER & ~((3UL << 10) | (3UL << 14))) | (2UL << 10) | (2UL << 14);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((0xFUL << 20) | (0xFUL << 28))) | (5UL << 20) | (5UL << 28);

    /* SPI1: Slave, RXONLY (bit 10), SSM=1 (bit 9), SSI=0, Mode 0, 8-bit (DS=0x7, FRXTH=1) */
    SPI1_CR2 = (1UL << 12) | (0x7UL << 8);
    SPI1_CR1 = (1UL << 10) | (1UL << 9) | (1UL << 6); /* RXONLY | SSM | SPE */

    uart_puts("\r\nODDERON_SPI1_SNIFFER_8BIT_3WIRE READY (D13=SCK D11=MOSI GND=GND)\r\n");

    uint32_t last_printed_ms = 0;
    uint32_t last_hb_ms = 0;
    uint32_t total_bytes = 0;
    int line_open = 0;

    while (1) {
        poll_spi();

        if (g_rd != g_wr && (USART2_ISR & (1UL << 7))) {
            uint8_t b = g_ring[g_rd];
            uint32_t t = g_ts[g_rd];
            g_rd = (g_rd + 1) & RING_MASK;
            total_bytes++;

            if (!line_open || (t - last_printed_ms) > 5) {
                if (line_open) uart_puts("\r\n");
                uart_putc('[');
                uart_puthex32(t);
                uart_puts("] ");
                line_open = 1;
            } else {
                uart_putc(' ');
            }
            uart_puthex8(b);
            last_printed_ms = t;
        } else if ((g_ms - last_hb_ms) >= 2000 && g_rd == g_wr) {
            last_hb_ms = g_ms;
            if (line_open) { uart_puts("\r\n"); line_open = 0; }
            uart_puts("HB ms="); uart_puthex32(g_ms);
            uart_puts(" bytes="); uart_puthex32(total_bytes);
            uart_puts(" sr="); uart_puthex16((uint16_t)SPI1_SR);
            uart_puts(" sck="); uart_putc(((GPIOA->IDR >> 5) & 1) ? '1' : '0');
            uart_puts(" mosi="); uart_putc(((GPIOA->IDR >> 7) & 1) ? '1' : '0');
            uart_puts("\r\n");
        }
    }
}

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
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
};
