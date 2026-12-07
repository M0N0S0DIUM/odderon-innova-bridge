/* Passive 16-bit SPI1 Mode-0 Sniffer for NUCLEO-G491RE (MB1367).
 *
 * Captures every 16-bit word clocked on SPI1 (SCK + MOSI + CS) into a ring buffer
 * and streams hex frames over STLINK-V3E VCP (USART2 PA2/PA3 @ 115200 baud).
 *
 * Wiring (Arduino header on Nucleo-G491RE):
 *   - D13 (PA5) -> Target SPI1_SCK  (5310 PB3 / TP?)
 *   - D11 (PA7) -> Target SPI1_MOSI (5310 PA7 / TP?)
 *   - A2  (PA4) -> Target SPI1_NSS  (active-low CS; or tie GND if capturing continuous)
 *   - GND       -> Target GND       (5310 J5 pin 6)
 */

typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
typedef unsigned int  uint32_t;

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
#define SPI1_DR         (*(volatile uint16_t *)(SPI1_BASE + 0x0C))

static volatile uint16_t g_ring[2048];
static volatile uint32_t g_wr = 0, g_rd = 0;

static void uart_putc(char c) {
    while (!(USART2_ISR & (1UL << 7))) {}
    USART2_TDR = (uint8_t)c;
}
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_puthex16(uint16_t v) {
    static const char H[] = "0123456789abcdef";
    uart_putc(H[(v >> 12) & 0xF]);
    uart_putc(H[(v >> 8) & 0xF]);
    uart_putc(H[(v >> 4) & 0xF]);
    uart_putc(H[v & 0xF]);
}

int main(void) {
    RCC_AHB2ENR |= (1UL << 0);  /* GPIOA */
    RCC_APB1ENR1 |= (1UL << 17); /* USART2 */
    RCC_APB2ENR |= (1UL << 12);  /* SPI1 */

    /* PA2/PA3 -> USART2 AF7 */
    GPIOA->MODER = (GPIOA->MODER & ~((3UL << 4) | (3UL << 6))) | (2UL << 4) | (2UL << 6);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((0xFUL << 8) | (0xFUL << 12))) | (7UL << 8) | (7UL << 12);
    USART2_BRR = 139; /* 115200 @ 16 MHz */
    USART2_CR1 = (1UL << 0) | (1UL << 3); /* UE | TE */

    /* PA4(NSS), PA5(SCK), PA7(MOSI) -> SPI1 AF5 (hardware slave RX-only) */
    GPIOA->MODER = (GPIOA->MODER & ~((3UL << 8) | (3UL << 10) | (3UL << 14))) | (2UL << 8) | (2UL << 10) | (2UL << 14);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((0xFUL << 16) | (0xFUL << 20) | (0xFUL << 28))) | (5UL << 16) | (5UL << 20) | (5UL << 28);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3UL << 8)) | (1UL << 8); /* PU on NSS */

    /* SPI1: Slave, RXONLY (bit 10), CPOL=0 CPHA=0, 16-bit data size (DS=0xF in CR2[11:8]) */
    SPI1_CR2 = (0xFUL << 8);
    SPI1_CR1 = (1UL << 10) | (1UL << 6); /* RXONLY | SPE */

    uart_puts("\r\nODDERON_SPI1_SNIFFER_16BIT READY (D13=SCK D11=MOSI A2=CS)\r\n");

    while (1) {
        while (SPI1_SR & (1UL << 0)) { /* RXNE */
            uint16_t w = SPI1_DR;
            uint32_t next = (g_wr + 1) & 2047;
            if (next != g_rd) {
                g_ring[g_wr] = w;
                g_wr = next;
            }
        }
        if (g_rd != g_wr && (USART2_ISR & (1UL << 7))) {
            uint16_t w = g_ring[g_rd];
            g_rd = (g_rd + 1) & 2047;
            uart_puthex16(w);
            uart_putc('\n');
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
