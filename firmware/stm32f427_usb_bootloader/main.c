/* Sector-0 (16 KB) USB-C CDC Recovery Bootloader for Innova 5310 (STM32F427ZIT6).
 * Note: Cold boot checks app vector table bounds (not a persisted image CRC);
 * host flasher verifies full CRC32 before issuing 'G', and holding PF1..PF6 at
 * plug-in forces recovery mode after any interrupted flash.
 *
 * Lives permanently in Flash Sector 0 (0x08000000..0x08003FFF).
 * Updates main application in Sectors 1..3 (0x08004000..0x0800FFFF, 48 KB) purely over USB-C!
 *
 * Enters bootloader mode if ANY of the following is true at reset:
 *   1. App set RAM magic 0xB00710AD at 0x2002FFF0 (via USB command "~BOOT")
 *   2. Any front-panel button on PF1..PF6 is held LOW during power-on (hardware recovery!)
 *   3. No valid app vector table exists at 0x08004000
 *
 * Commands over /dev/ttyACM* (115200 8N1):
 *   V                              -> ODDERON_BOOT_V1
 *   E                              -> Erase Sectors 1..3 (0x08004000..0x0800FFFF)
 *   W <addr> <w0> [w1] [w2] [w3]   -> Program 1..4 32-bit words (verified)
 *   C <len_hex>                    -> Compute CRC32 of [0x08004000 .. +len)
 *   G                              -> Boot application at 0x08004000
 */

#include "../stm32f427_odderon_can/usb_cdc.h"

#define BOOT_MAGIC_ADDR  0x2002FFF0UL
#define BOOT_MAGIC_VAL   0xB00710ADUL
#define APP_BASE         0x08004000UL
#define APP_LIMIT        0x08010000UL

#define PWR_CR          (*(volatile uint32_t *)0x40007000UL)
#define FLASH_ACR       (*(volatile uint32_t *)0x40023C00UL)
#define FLASH_KEYR      (*(volatile uint32_t *)0x40023C04UL)
#define FLASH_SR        (*(volatile uint32_t *)0x40023C0CUL)
#define FLASH_CR        (*(volatile uint32_t *)0x40023C10UL)

#define RCC_BASE        0x40023800UL
#define RCC_CR          (*(volatile uint32_t *)(RCC_BASE + 0x00))
#define RCC_PLLCFGR     (*(volatile uint32_t *)(RCC_BASE + 0x04))
#define RCC_CFGR        (*(volatile uint32_t *)(RCC_BASE + 0x08))
#define RCC_AHB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x30))
#define RCC_APB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x40))

#define SCB_VTOR        (*(volatile uint32_t *)0xE000ED08UL)
#define SCB_AIRCR       (*(volatile uint32_t *)0xE000ED0CUL)
#define USB_DCTL        (*(volatile uint32_t *)0x40040804UL)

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

#define GPIOB ((GPIO_TypeDef *)0x40020400UL)
#define GPIOF ((GPIO_TypeDef *)0x40021400UL)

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
}

static int app_is_valid(void) {
    uint32_t sp = *(volatile uint32_t *)(APP_BASE + 0);
    uint32_t pc = *(volatile uint32_t *)(APP_BASE + 4);
    return (sp >= 0x20001000UL && sp <= 0x20030000UL && pc >= APP_BASE && pc < APP_LIMIT);
}

static void jump_to_app(void) {
    uint32_t sp = *(volatile uint32_t *)(APP_BASE + 0);
    uint32_t pc = *(volatile uint32_t *)(APP_BASE + 4);
    SCB_VTOR = APP_BASE;
    __asm__ volatile("msr msp, %0" : : "r"(sp) : "memory");
    ((void (*)(void))pc)();
}

static int recovery_button_held(void) {
    RCC_AHB1ENR |= (1UL << 5); /* GPIOF */
    /* PF1..PF6 as input with internal pull-up */
    for (uint32_t p = 1; p <= 6; p++) {
        GPIOF->MODER &= ~(3UL << (p * 2U));
        GPIOF->PUPDR = (GPIOF->PUPDR & ~(3UL << (p * 2U))) | (1UL << (p * 2U));
    }
    for (volatile uint32_t d = 0; d < 20000; d++) __asm__ volatile("nop");
    return ((GPIOF->IDR & 0x7EU) != 0x7EU); /* Any of PF1..PF6 pulled LOW */
}

static void put_hex32(uint32_t v) {
    static const char H[] = "0123456789abcdef";
    char b[8];
    for (int i = 7; i >= 0; i--) { b[i] = H[v & 0xF]; v >>= 4; }
    usb_cdc_write((const uint8_t *)b, 8);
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

static void flash_unlock(void) {
    if (FLASH_CR & (1UL << 31)) {
        FLASH_KEYR = 0x45670123UL;
        FLASH_KEYR = 0xCDEF89ABUL;
    }
    FLASH_SR = 0x000000F2UL;
}

static void flash_wait(void) {
    while (FLASH_SR & (1UL << 16)) { usb_cdc_poll(); }
}

static void cmd_erase_app(void) {
    flash_unlock();
    /* Erase Sectors 1, 2, 3 (16 KB each = 48 KB: 0x08004000..0x0800FFFF). Never touches Sector 0! */
    for (uint32_t sec = 1; sec <= 3; sec++) {
        flash_wait();
        FLASH_CR = (2UL << 8) | (sec << 3) | (1UL << 1) | (1UL << 16);
        flash_wait();
    }
    FLASH_CR = (1UL << 31);
    usb_cdc_puts("ERASE_OK\r\n");
}

static void cmd_write_words(const char *p) {
    uint32_t addr = 0;
    if (!parse_hex(&p, &addr) || (addr & 3UL) || addr < APP_BASE || addr >= APP_LIMIT) {
        usb_cdc_puts("ERR_ADDR\r\n");
        return;
    }
    flash_unlock();
    FLASH_CR = (2UL << 8) | 1UL; /* PSIZE=x32 | PG */
    uint32_t w = 0;
    while (parse_hex(&p, &w)) {
        if (addr >= APP_LIMIT) { FLASH_CR = (1UL << 31); usb_cdc_puts("ERR_RANGE\r\n"); return; }
        *(volatile uint32_t *)addr = w;
        flash_wait();
        if (*(volatile uint32_t *)addr != w || (FLASH_SR & 0xF2UL)) {
            FLASH_CR = (1UL << 31);
            usb_cdc_puts("ERR_PROG\r\n");
            return;
        }
        addr += 4;
    }
    FLASH_CR = (1UL << 31);
    usb_cdc_puts("OK\r\n");
}

static void cmd_crc(const char *p) {
    uint32_t len = 0;
    if (!parse_hex(&p, &len) || len > (APP_LIMIT - APP_BASE)) {
        usb_cdc_puts("ERR_LEN\r\n");
        return;
    }
    uint32_t crc = 0xFFFFFFFFUL;
    const uint8_t *ptr = (const uint8_t *)APP_BASE;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= ptr[i];
        for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320UL & (0U - (crc & 1U)));
        if ((i & 255U) == 0) usb_cdc_poll();
    }
    crc ^= 0xFFFFFFFFUL;
    usb_cdc_puts("CRC=0x");
    put_hex32(crc);
    usb_cdc_puts("\r\n");
}

int main(void) {
    volatile uint32_t *magic = (volatile uint32_t *)BOOT_MAGIC_ADDR;
    int force_boot = (*magic == BOOT_MAGIC_VAL) || recovery_button_held() || !app_is_valid();
    *magic = 0;

    if (!force_boot) {
        jump_to_app();
    }

    clock_init_168mhz();
    RCC_AHB1ENR |= (1UL << 1) | (1UL << 29); /* GPIOB + USB_OTG_HS */
    GPIOB->MODER = (GPIOB->MODER & ~((3UL << 28) | (3UL << 30))) | (2UL << 28) | (2UL << 30);
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~((0xFUL << 24) | (0xFUL << 28))) | (12UL << 24) | (12UL << 28);
    GPIOB->OSPEEDR |= (3UL << 28) | (3UL << 30);

    usb_cdc_init();

    char line[96];
    int pos = 0;
    while (1) {
        usb_cdc_poll();
        uint8_t c;
        while (usb_cdc_read_byte(&c)) {
            if (c == '\r' || c == '\n') {
                if (pos > 0) {
                    line[pos] = '\0';
                    if (line[0] == 'V') usb_cdc_puts("ODDERON_BOOT_V1\r\n");
                    else if (line[0] == 'E') cmd_erase_app();
                    else if (line[0] == 'W') cmd_write_words(line + 1);
                    else if (line[0] == 'C') cmd_crc(line + 1);
                    else if (line[0] == 'G') {
                        if (app_is_valid()) {
                            usb_cdc_puts("BOOTING\r\n");
                            usb_cdc_flush();
                            for (int k = 0; k < 50000; k++) usb_cdc_poll();
                            USB_DCTL |= (1UL << 1);
                            for (volatile uint32_t d = 0; d < 2000000UL; d++) __asm__ volatile("nop");
                            SCB_AIRCR = 0x05FA0004UL;
                            while (1) {}
                        } else {
                            usb_cdc_puts("ERR_NO_APP\r\n");
                        }
                    } else {
                        usb_cdc_puts("ERR_CMD\r\n");
                    }
                    pos = 0;
                    usb_cdc_flush();
                }
            } else if (pos < (int)sizeof(line) - 1) {
                line[pos++] = (char)c;
            }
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
