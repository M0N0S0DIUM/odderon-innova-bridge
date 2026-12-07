/* 8-bit 8080 Parallel TFT LCD Driver & Odderon Dual-View Live Dashboard
 * over STM32F427 FMC Bank 1 Subbank 3 (NE3) for Innova 5310.
 *
 * Verified Stock Hardware Pinout (3100RS_3150RS_5310_5410_5034_REVC):
 *   - FMC_D0..D7 : PD14, PD15, PD0, PD1, PE7, PE8, PE9, PE10 (AF12)
 *   - FMC_NOE    : PD4  (AF12)
 *   - FMC_NWE    : PD5  (AF12)
 *   - FMC_NE3    : PG10 (AF12) -> Bank 1 Subbank 3 @ 0x68000000
 *   - FMC_A0     : PF0  (AF12) -> RS / D/C (CMD = 0x68000000, DATA = 0x68000001)
 *   - FMC_NCE2   : PD7  (kept HIGH so NAND U5 stays deselected)
 *   - Backlight  : PC7  (HIGH)
 *   - Controller : MIPI-DCS 320x240 RGB565 (RDID1=0xE3, MADCTL=0xA0 upright RGB)
 */

#include "lcd.h"

#define RCC_AHB1ENR (*(volatile uint32_t *)0x40023830UL)
#define RCC_AHB3ENR (*(volatile uint32_t *)0x40023838UL)

typedef struct {
    volatile uint32_t MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2];
} LCD_GPIO_t;

#define GPIOC_L ((LCD_GPIO_t *)0x40020800UL)
#define GPIOD_L ((LCD_GPIO_t *)0x40020C00UL)
#define GPIOE_L ((LCD_GPIO_t *)0x40021000UL)
#define GPIOF_L ((LCD_GPIO_t *)0x40021400UL)
#define GPIOG_L ((LCD_GPIO_t *)0x40021800UL)

#define FMC_BCR3 (*(volatile uint32_t *)0xA0000010UL)
#define FMC_BTR3 (*(volatile uint32_t *)0xA0000014UL)

#define LCD_CMD  (*(volatile uint8_t *)0x68000000UL)
#define LCD_DAT  (*(volatile uint8_t *)0x68000001UL)

/* Odderon Lab RGB565 Color Palette (high-contrast jet black for TFT glass) */
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8U) << 8) | (((g) & 0xFCU) << 3) | (((b) & 0xF8U) >> 3)))
#define COL_BG          RGB565(0, 0, 0)        /* #000000 pure jet black */
#define COL_HEADER      RGB565(6, 10, 14)      /* #060A0E deep header */
#define COL_CARD        RGB565(10, 14, 20)     /* #0A0E14 dark card */
#define COL_BAR_BG      RGB565(24, 32, 44)     /* #18202C progress track */
#define COL_BORDER      RGB565(38, 50, 66)     /* #263242 crisp border */
#define COL_GREEN       RGB565(34, 211, 140)   /* #22D38C Odderon emerald */
#define COL_GREEN_DIM   RGB565(6, 48, 32)      /* #063020 emerald pill bg */
#define COL_CYAN        RGB565(56, 189, 248)   /* #38BDF8 telemetry cyan */
#define COL_AMBER       RGB565(251, 191, 36)   /* #FBBF24 caution amber */
#define COL_RED         RGB565(248, 90, 90)    /* #F85A5A blocked/alert */
#define COL_WHITE       RGB565(255, 255, 255)  /* #FFFFFF crisp white */
#define COL_MUTED       RGB565(132, 148, 170)  /* #8494AA label slate */

static uint16_t g_lcd_w = 320;
static uint16_t g_lcd_h = 240;

/* Cached last-rendered values to eliminate flicker */
static int      g_prev_view = -1;
static int      g_prev_mode = -1;
static int      g_prev_auto = -1;
static uint32_t g_prev_bitrate = 0;
static uint32_t g_prev_rx = 0xFFFFFFFFUL;
static uint32_t g_prev_tx = 0xFFFFFFFFUL;
static uint32_t g_prev_blk = 0xFFFFFFFFUL;
static uint32_t g_prev_esr = 0xFFFFFFFFUL;
static int      g_prev_usb = -1;
static uint32_t g_prev_id = 0xFFFFFFFFUL;
static uint8_t  g_prev_hb = 0xFF;

static uint32_t g_c_speed = 0xFFFFFFFFUL;
static uint32_t g_c_soc   = 0xFFFFFFFFUL;
static uint32_t g_c_rpm   = 0xFFFFFFFFUL;
static uint32_t g_c_fuel  = 0xFFFFFFFFUL;
static uint32_t g_c_cool  = 0xFFFFFFFFUL;
static uint32_t g_c_vbus  = 0xFFFFFFFFUL;
static uint32_t g_c_foot  = 0xFFFFFFFFUL;

static void reset_caches(void) {
    g_prev_mode = -1; g_prev_auto = -1; g_prev_bitrate = 0;
    g_prev_rx = 0xFFFFFFFFUL; g_prev_tx = 0xFFFFFFFFUL; g_prev_blk = 0xFFFFFFFFUL;
    g_prev_esr = 0xFFFFFFFFUL; g_prev_usb = -1; g_prev_id = 0xFFFFFFFFUL; g_prev_hb = 0xFF;
    g_c_speed = 0xFFFFFFFFUL; g_c_soc = 0xFFFFFFFFUL; g_c_rpm = 0xFFFFFFFFUL;
    g_c_fuel = 0xFFFFFFFFUL; g_c_cool = 0xFFFFFFFFUL; g_c_vbus = 0xFFFFFFFFUL;
    g_c_foot = 0xFFFFFFFFUL;
}

static void lcd_delay_ms(volatile uint32_t ms) {
    while (ms--) {
        for (volatile uint32_t i = 0; i < 42000U; i++) __asm__ volatile("nop");
    }
}

static void lcd_pin_af12(LCD_GPIO_t *g, uint32_t pin) {
    g->MODER   = (g->MODER   & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    g->OSPEEDR = (g->OSPEEDR & ~(3UL << (pin * 2U))) | (3UL << (pin * 2U));
    uint32_t idx = pin >> 3;
    uint32_t sh  = (pin & 7U) * 4U;
    g->AFR[idx] = (g->AFR[idx] & ~(0xFUL << sh)) | (12UL << sh);
}

static void lcd_pin_out(LCD_GPIO_t *g, uint32_t pin, int val) {
    g->BSRR  = val ? (1UL << pin) : (1UL << (pin + 16U));
    g->MODER = (g->MODER & ~(3UL << (pin * 2U))) | (1UL << (pin * 2U));
}

static inline void lcd_cmd(uint8_t c) { LCD_CMD = c; __asm__ volatile("dsb"); }
static inline void lcd_dat(uint8_t d) { LCD_DAT = d; __asm__ volatile("dsb"); }
static inline uint8_t lcd_rd(void)    { __asm__ volatile("dsb"); return LCD_DAT; }

static void put_hex2(uint8_t v) {
    static const char H[] = "0123456789ABCDEF";
    char b[2] = { H[v >> 4], H[v & 0xF] };
    usb_cdc_write((const uint8_t *)b, 2);
}

void lcd_hw_init(void) {
    RCC_AHB1ENR |= 0x7FUL;
    RCC_AHB3ENR |= (1UL << 0); /* FMCEN */

    /* Keep NAND chip-select PD7 HIGH so U5 never contends on D0..D7 */
    lcd_pin_out(GPIOD_L, 7, 1);

    /* Configure 8-bit FMC bus pins -> AF12 */
    lcd_pin_af12(GPIOD_L, 0);  /* D2 */
    lcd_pin_af12(GPIOD_L, 1);  /* D3 */
    lcd_pin_af12(GPIOD_L, 4);  /* NOE (/RD) */
    lcd_pin_af12(GPIOD_L, 5);  /* NWE (/WR) */
    lcd_pin_af12(GPIOD_L, 14); /* D0 */
    lcd_pin_af12(GPIOD_L, 15); /* D1 */
    lcd_pin_af12(GPIOE_L, 7);  /* D4 */
    lcd_pin_af12(GPIOE_L, 8);  /* D5 */
    lcd_pin_af12(GPIOE_L, 9);  /* D6 */
    lcd_pin_af12(GPIOE_L, 10); /* D7 */
    lcd_pin_af12(GPIOF_L, 0);  /* A0 (RS / D/C) */
    lcd_pin_af12(GPIOG_L, 10); /* NE3 (/CS) */

    FMC_BCR3 = (1UL << 12) | (1UL << 0);
    FMC_BTR3 = (2UL << 16) | (8UL << 8) | 3UL;

    lcd_pin_out(GPIOC_L, 7, 1); /* Backlight ON */
    lcd_delay_ms(10);
}

static void probe_reg(const char *name, uint8_t reg, int count) {
    usb_cdc_puts(name);
    usb_cdc_puts("=");
    lcd_cmd(reg);
    for (int i = 0; i < count; i++) {
        put_hex2(lcd_rd());
        if (i + 1 < count) usb_cdc_puts(" ");
    }
    usb_cdc_puts("\r\n");
}

void lcd_probe_report(void) {
    FMC_BTR3 = (4UL << 16) | (18UL << 8) | 6UL;
    probe_reg("ID_04", 0x04, 4);
    probe_reg("ID_09", 0x09, 5);
    probe_reg("ID_0A", 0x0A, 2);
    probe_reg("ID_0B", 0x0B, 2);
    probe_reg("ID_0C", 0x0C, 2);
    FMC_BTR3 = (2UL << 16) | (8UL << 8) | 3UL;
}

/* ---- Drawing Primitives ---- */
static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    lcd_cmd(0x2A);
    lcd_dat((uint8_t)(x0 >> 8)); lcd_dat((uint8_t)(x0 & 0xFF));
    lcd_dat((uint8_t)(x1 >> 8)); lcd_dat((uint8_t)(x1 & 0xFF));
    lcd_cmd(0x2B);
    lcd_dat((uint8_t)(y0 >> 8)); lcd_dat((uint8_t)(y0 & 0xFF));
    lcd_dat((uint8_t)(y1 >> 8)); lcd_dat((uint8_t)(y1 & 0xFF));
    lcd_cmd(0x2C);
}

static void lcd_fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    if (w == 0 || h == 0 || x >= g_lcd_w || y >= g_lcd_h) return;
    if (x + w > g_lcd_w) w = g_lcd_w - x;
    if (y + h > g_lcd_h) h = g_lcd_h - y;
    lcd_set_window(x, y, (uint16_t)(x + w - 1U), (uint16_t)(y + h - 1U));
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFF);
    uint32_t n = (uint32_t)w * (uint32_t)h;
    while (n--) {
        LCD_DAT = hi;
        LCD_DAT = lo;
    }
}

static void lcd_draw_box(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t fill, uint16_t border) {
    lcd_fill_rect(x, y, w, h, fill);
    lcd_fill_rect(x, y, w, 1, border);
    lcd_fill_rect(x, (uint16_t)(y + h - 1U), w, 1, border);
    lcd_fill_rect(x, y, 1, h, border);
    lcd_fill_rect((uint16_t)(x + w - 1U), y, 1, h, border);
}

static void lcd_draw_bar(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint32_t pct, uint16_t fg) {
    if (pct > 100U) pct = 100U;
    uint16_t fw = (uint16_t)((w * pct) / 100U);
    if (fw > 0) lcd_fill_rect(x, y, fw, h, fg);
    if (fw < w) lcd_fill_rect((uint16_t)(x + fw), y, (uint16_t)(w - fw), h, COL_BAR_BG);
}

/* Crisp 5x7 ASCII bitmap font (ASCII 32..95) */
static const uint8_t FONT5X7[64][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */
    {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
    {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */
    {0x00,0x05,0x03,0x00,0x00}, /* ''' */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */
    {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* '*' */
    {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
    {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */
    {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<' */
    {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */
    {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
    {0x00,0x7F,0x41,0x41,0x00}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* '\' */
    {0x00,0x41,0x41,0x7F,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^' */
    {0x40,0x40,0x40,0x40,0x40}, /* '_' */
};

static void lcd_draw_char(uint16_t x, uint16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale) {
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c < 32 || c > 95) c = '?';
    const uint8_t *glyph = FONT5X7[c - 32];
    uint16_t cw = (uint16_t)(6U * scale);
    uint16_t ch = (uint16_t)(7U * scale);
    if (x + cw > g_lcd_w || y + ch > g_lcd_h) return;

    lcd_set_window(x, y, (uint16_t)(x + cw - 1U), (uint16_t)(y + ch - 1U));
    uint8_t fhi = (uint8_t)(fg >> 8), flo = (uint8_t)(fg & 0xFF);
    uint8_t bhi = (uint8_t)(bg >> 8), blo = (uint8_t)(bg & 0xFF);
    for (uint8_t row = 0; row < 7U; row++) {
        for (uint8_t sy = 0; sy < scale; sy++) {
            for (uint8_t col = 0; col < 6U; col++) {
                int on = (col < 5U) && ((glyph[col] >> row) & 1U);
                uint8_t hi = on ? fhi : bhi;
                uint8_t lo = on ? flo : blo;
                for (uint8_t sx = 0; sx < scale; sx++) {
                    LCD_DAT = hi;
                    LCD_DAT = lo;
                }
            }
        }
    }
}

static uint16_t str_len_u16(const char *s) {
    uint16_t n = 0;
    while (s[n]) n++;
    return n;
}

static void lcd_draw_str(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale) {
    while (*s) {
        lcd_draw_char(x, y, *s++, fg, bg, scale);
        x = (uint16_t)(x + 6U * scale);
    }
}

static void lcd_draw_centered(uint16_t cx, uint16_t y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale) {
    uint16_t w = (uint16_t)(str_len_u16(s) * 6U * scale);
    uint16_t x = (cx > w / 2U) ? (uint16_t)(cx - w / 2U) : 0;
    lcd_draw_str(x, y, s, fg, bg, scale);
}

static void fmt_u32_dec(uint32_t v, char *buf, int min_digits) {
    char tmp[12];
    int n = 0;
    if (v == 0) tmp[n++] = '0';
    while (v > 0 && n < 10) {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (n < min_digits) tmp[n++] = '0';
    int p = 0;
    while (n > 0) buf[p++] = tmp[--n];
    buf[p] = '\0';
}

static void fmt_u32_hex(uint32_t v, char *buf, int digits) {
    static const char H[] = "0123456789ABCDEF";
    for (int i = digits - 1; i >= 0; i--) {
        buf[i] = H[v & 0xFU];
        v >>= 4;
    }
    buf[digits] = '\0';
}

void lcd_set_madctl(uint8_t madctl, int invert) {
    lcd_cmd(0x36);
    lcd_dat(madctl);
    lcd_cmd(invert ? 0x21 : 0x20);
    if (madctl & 0x20U) { g_lcd_w = 320; g_lcd_h = 240; }
    else                { g_lcd_w = 240; g_lcd_h = 320; }
}

void lcd_init_display(void) {
    lcd_cmd(0x01); /* SWRESET */
    lcd_delay_ms(120);
    lcd_cmd(0x11); /* SLPOUT */
    lcd_delay_ms(120);
    lcd_cmd(0x3A); /* COLMOD: 16-bit RGB565 */
    lcd_dat(0x55);

    /* Landscape 320x240 upright (MY=1, MX=0, MV=1, RGB=0 -> 0xA0) */
    lcd_set_madctl(0xA0, 0);
    lcd_cmd(0x26); /* GAMSET */
    lcd_dat(0x01);
    lcd_cmd(0x13); /* NORON */
    lcd_cmd(0x29); /* DISPON */
    lcd_delay_ms(20);
    lcd_fill_rect(0, 0, g_lcd_w, g_lcd_h, COL_BG);
}

static void draw_header(int view) {
    lcd_fill_rect(0, 0, g_lcd_w, 32, COL_HEADER);
    lcd_fill_rect(0, 32, g_lcd_w, 2, COL_GREEN);
    lcd_draw_str(8, 9, "ODDERON", COL_WHITE, COL_HEADER, 2);
    lcd_draw_str(96, 9, "5310", COL_GREEN, COL_HEADER, 2);
    lcd_draw_str(152, 13, view == 0 ? "CLUSTER" : "MONITOR", COL_CYAN, COL_HEADER, 1);

    /* Read-Only badge on top right */
    lcd_draw_box((uint16_t)(g_lcd_w - 72), 6, 64, 20, COL_GREEN_DIM, COL_GREEN);
    lcd_draw_str((uint16_t)(g_lcd_w - 67), 12, "READ-ONLY", COL_GREEN, COL_GREEN_DIM, 1);
}

void lcd_draw_view(int view, int can_mode, int auto_obd, uint32_t bitrate,
                   uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                   uint32_t esr, uint8_t u6_r0b, int usb_ok,
                   const obd_live_t *obd) {
    g_prev_view = view;
    reset_caches();
    lcd_fill_rect(0, 0, g_lcd_w, g_lcd_h, COL_BG);
    draw_header(view);

    if (view == 0) {
        /* View 0: 3x2 Odderon Hybrid Gauge Cluster */
        static const uint16_t xs[3] = { 7, 111, 215 };
        static const char *top_lbl[3] = { "SPEED", "HV BATTERY", "ENGINE" };
        static const char *bot_lbl[3] = { "FUEL", "COOLANT", "12V BUS" };
        for (int i = 0; i < 3; i++) {
            lcd_draw_box(xs[i], 40, 98, 78, COL_CARD, COL_BORDER);
            lcd_draw_centered((uint16_t)(xs[i] + 49), 46, top_lbl[i], COL_MUTED, COL_CARD, 1);
            lcd_draw_box(xs[i], 124, 98, 78, COL_CARD, COL_BORDER);
            lcd_draw_centered((uint16_t)(xs[i] + 49), 130, bot_lbl[i], COL_MUTED, COL_CARD, 1);
        }
        /* Footer status bar */
        lcd_draw_box(7, 208, 306, 26, COL_CARD, COL_BORDER);
    } else {
        /* View 1: CAN / SLCAN Engineering Monitor */
        uint16_t cw = 146, c2x = 164;
        lcd_draw_box(10, 42, cw, 58, COL_CARD, COL_BORDER);
        lcd_draw_str(18, 48, "CAN1 HS-CAN P6/14", COL_MUTED, COL_CARD, 1);

        lcd_draw_box(c2x, 42, cw, 58, COL_CARD, COL_BORDER);
        lcd_draw_str((uint16_t)(c2x + 8), 48, "LINK & U6 ASIC", COL_MUTED, COL_CARD, 1);
        char u6s[16] = "U6: 0x00 OK";
        fmt_u32_hex(u6_r0b, &u6s[6], 2);
        u6s[8] = ' '; u6s[9] = (u6_r0b == 0x0A) ? 'O' : '?';
        u6s[10] = (u6_r0b == 0x0A) ? 'K' : '!'; u6s[11] = '\0';
        lcd_draw_str((uint16_t)(c2x + 8), 84, u6s, (u6_r0b == 0x0A) ? COL_GREEN : COL_RED, COL_CARD, 1);

        lcd_draw_box(10, 106, cw, 56, COL_CARD, COL_BORDER);
        lcd_draw_str(18, 112, "RX FRAMES", COL_MUTED, COL_CARD, 1);

        lcd_draw_box(c2x, 106, cw, 56, COL_CARD, COL_BORDER);
        lcd_draw_str((uint16_t)(c2x + 8), 112, "OBD TX / BLOCKED", COL_MUTED, COL_CARD, 1);

        lcd_draw_box(10, 168, 300, 64, COL_CARD, COL_BORDER);
        lcd_draw_str(18, 174, "LAST CAN FRAME  (BTN: CLUSTER)", COL_MUTED, COL_CARD, 1);
        lcd_draw_str(18, 192, "WAITING FOR VEHICLE CAN...", COL_MUTED, COL_CARD, 1);
    }

    uint8_t z[8] = {0};
    lcd_update_live(view, can_mode, auto_obd, bitrate, rx_cnt, tx_cnt, blk_cnt,
                    esr, usb_ok, 0, 0, z, 0, obd, 0);
}

static void update_cluster_view(int can_mode, int auto_obd, uint32_t rx_cnt, uint32_t esr,
                                int usb_ok, const obd_live_t *obd) {
    char buf[20];

    /* 1. SPEED (MPH) */
    uint32_t sp_key = obd->has_speed ? ((uint32_t)obd->speed_kph | 0x10000UL) : 0UL;
    if (sp_key != g_c_speed) {
        g_c_speed = sp_key;
        lcd_fill_rect(12, 58, 88, 54, COL_CARD);
        if (obd->has_speed) {
            uint32_t mph = ((uint32_t)obd->speed_kph * 621U + 500U) / 1000U;
            fmt_u32_dec(mph, buf, 1);
            lcd_draw_centered(56, 62, buf, COL_WHITE, COL_CARD, 3);
            lcd_draw_centered(56, 90, "MPH", COL_MUTED, COL_CARD, 1);
            lcd_draw_centered(56, 103, (mph == 0) ? "STOPPED" : "DRIVING",
                              (mph == 0) ? COL_MUTED : COL_GREEN, COL_CARD, 1);
        } else {
            lcd_draw_centered(56, 64, "--", COL_MUTED, COL_CARD, 3);
            lcd_draw_centered(56, 96, "MPH", COL_MUTED, COL_CARD, 1);
        }
    }

    /* 2. HV BATTERY SOC (%) */
    uint32_t soc_key = obd->has_soc ? ((uint32_t)obd->soc_raw | 0x10000UL) : 0UL;
    if (soc_key != g_c_soc) {
        g_c_soc = soc_key;
        lcd_fill_rect(116, 58, 88, 54, COL_CARD);
        if (obd->has_soc) {
            uint32_t pct = ((uint32_t)obd->soc_raw * 100U + 127U) / 255U;
            fmt_u32_dec(pct, buf, 1);
            uint16_t n = str_len_u16(buf);
            buf[n] = '%'; buf[n + 1] = '\0';
            uint16_t col = (pct <= 18U) ? COL_AMBER : COL_GREEN;
            lcd_draw_centered(160, 62, buf, COL_WHITE, COL_CARD, 3);
            lcd_draw_bar(120, 91, 80, 6, pct, col);
            lcd_draw_centered(160, 103, "HV SOC", col, COL_CARD, 1);
        } else {
            lcd_draw_centered(160, 64, "--%", COL_MUTED, COL_CARD, 3);
            lcd_draw_bar(120, 91, 80, 6, 0, COL_GREEN);
            lcd_draw_centered(160, 103, "HV SOC", COL_MUTED, COL_CARD, 1);
        }
    }

    /* 3. ENGINE (RPM / EV OFF) */
    uint32_t rpm_key = obd->has_rpm ? ((uint32_t)obd->rpm | 0x10000UL) : 0UL;
    if (rpm_key != g_c_rpm) {
        g_c_rpm = rpm_key;
        lcd_fill_rect(220, 58, 88, 54, COL_CARD);
        if (obd->has_rpm) {
            if (obd->rpm == 0) {
                lcd_draw_centered(264, 62, "0", COL_GREEN, COL_CARD, 3);
                lcd_draw_centered(264, 90, "EV MODE", COL_GREEN, COL_CARD, 1);
                lcd_draw_centered(264, 103, "ENG OFF", COL_MUTED, COL_CARD, 1);
            } else {
                fmt_u32_dec(obd->rpm, buf, 1);
                lcd_draw_centered(264, 68, buf, COL_WHITE, COL_CARD, 2);
                lcd_draw_centered(264, 92, "RPM", COL_CYAN, COL_CARD, 1);
                lcd_draw_centered(264, 103, "ICE RUN", COL_AMBER, COL_CARD, 1);
            }
        } else {
            lcd_draw_centered(264, 64, "--", COL_MUTED, COL_CARD, 3);
            lcd_draw_centered(264, 96, "RPM", COL_MUTED, COL_CARD, 1);
        }
    }

    /* 4. FUEL LEVEL (%) */
    uint32_t fuel_key = obd->has_fuel ? ((uint32_t)obd->fuel_raw | 0x10000UL) : 0UL;
    if (fuel_key != g_c_fuel) {
        g_c_fuel = fuel_key;
        lcd_fill_rect(12, 142, 88, 54, COL_CARD);
        if (obd->has_fuel) {
            uint32_t pct = ((uint32_t)obd->fuel_raw * 100U + 127U) / 255U;
            fmt_u32_dec(pct, buf, 1);
            uint16_t n = str_len_u16(buf);
            buf[n] = '%'; buf[n + 1] = '\0';
            uint16_t col = (pct <= 15U) ? COL_RED : (pct <= 25U ? COL_AMBER : COL_CYAN);
            lcd_draw_centered(56, 146, buf, COL_WHITE, COL_CARD, 3);
            lcd_draw_bar(16, 175, 80, 6, pct, col);
            lcd_draw_centered(56, 187, "TANK", col, COL_CARD, 1);
        } else {
            lcd_draw_centered(56, 148, "--%", COL_MUTED, COL_CARD, 3);
            lcd_draw_bar(16, 175, 80, 6, 0, COL_CYAN);
            lcd_draw_centered(56, 187, "TANK", COL_MUTED, COL_CARD, 1);
        }
    }

    /* 5. COOLANT (F / C) */
    uint32_t cool_key = obd->has_coolant ? (((uint32_t)(obd->coolant_c + 100)) | 0x10000UL) : 0UL;
    if (cool_key != g_c_cool) {
        g_c_cool = cool_key;
        lcd_fill_rect(116, 142, 88, 54, COL_CARD);
        if (obd->has_coolant) {
            int c = (int)obd->coolant_c;
            int f = (c * 9) / 5 + 32;
            int p = 0;
            if (f < 0) { buf[p++] = '-'; f = -f; }
            fmt_u32_dec((uint32_t)f, &buf[p], 1);
            uint16_t n = str_len_u16(buf);
            buf[n] = 'F'; buf[n + 1] = '\0';
            uint16_t col = (c >= 102) ? COL_RED : (c < 50 ? COL_CYAN : COL_WHITE);
            lcd_draw_centered(160, 146, buf, col, COL_CARD, 3);

            char cbuf[16];
            int cp = 0;
            if (c < 0) { cbuf[cp++] = '-'; c = -c; }
            fmt_u32_dec((uint32_t)c, &cbuf[cp], 1);
            uint16_t cn = str_len_u16(cbuf);
            cbuf[cn] = 'C'; cbuf[cn + 1] = '\0';
            lcd_draw_centered(160, 187, cbuf, COL_MUTED, COL_CARD, 1);
        } else {
            lcd_draw_centered(160, 148, "--F", COL_MUTED, COL_CARD, 3);
            lcd_draw_centered(160, 187, "TEMP", COL_MUTED, COL_CARD, 1);
        }
    }

    /* 6. 12V BUS (V) */
    uint32_t vb_key = obd->has_vbus ? ((uint32_t)(obd->vbus_mv / 50U) | 0x10000UL) : 0UL;
    if (vb_key != g_c_vbus) {
        g_c_vbus = vb_key;
        lcd_fill_rect(220, 142, 88, 54, COL_CARD);
        if (obd->has_vbus) {
            uint32_t mv = obd->vbus_mv;
            uint32_t whole = mv / 1000U;
            uint32_t tenth = ((mv % 1000U) + 50U) / 100U;
            if (tenth == 10U) { whole++; tenth = 0; }
            fmt_u32_dec(whole, buf, 1);
            uint16_t n = str_len_u16(buf);
            buf[n++] = '.';
            buf[n++] = (char)('0' + tenth);
            buf[n++] = 'V';
            buf[n] = '\0';
            int dcdc = (mv >= 13400U);
            lcd_draw_centered(264, 150, buf, COL_WHITE, COL_CARD, 2);
            lcd_draw_centered(264, 187, dcdc ? "DC-DC ON" : "BATTERY",
                              dcdc ? COL_GREEN : COL_AMBER, COL_CARD, 1);
        } else {
            lcd_draw_centered(264, 150, "--.-V", COL_MUTED, COL_CARD, 2);
            lcd_draw_centered(264, 187, "VOLTS", COL_MUTED, COL_CARD, 1);
        }
    }

    /* Footer */
    uint32_t fkey = (rx_cnt & 0xFFFFUL) ^ ((uint32_t)can_mode << 16) ^ ((uint32_t)auto_obd << 19)
                  ^ ((uint32_t)usb_ok << 20) ^ ((esr != 0) << 21);
    if (fkey != g_c_foot) {
        g_c_foot = fkey;
        lcd_fill_rect(11, 212, 298, 18, COL_CARD);
        const char *st = auto_obd ? "AUTO-OBD LIVE"
                       : (can_mode == 2 ? "USB OBD-RO"
                       : (can_mode == 1 ? "CAN LISTEN-ONLY"
                       : (usb_ok ? "USB BRIDGE READY" : "WAIT CAR 12V")));
        uint16_t scol = (auto_obd || can_mode == 2) ? COL_GREEN
                      : (can_mode == 1 || usb_ok ? COL_CYAN : COL_AMBER);
        lcd_draw_str(14, 217, st, scol, COL_CARD, 1);

        char rbuf[16] = "RX:";
        fmt_u32_dec(rx_cnt, &rbuf[3], 4);
        lcd_draw_str(160, 217, rbuf, (rx_cnt > 0) ? COL_WHITE : COL_MUTED, COL_CARD, 1);
        lcd_draw_str(226, 217, "BTN:MONITOR", COL_MUTED, COL_CARD, 1);
    }
}

static void update_monitor_view(int can_mode, int auto_obd, uint32_t bitrate,
                                uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                                uint32_t esr, int usb_ok,
                                uint32_t last_id, int last_ext, const uint8_t *last_data, uint8_t last_dlc) {
    uint16_t cw = 146, c2x = 164;

    if (can_mode != g_prev_mode || auto_obd != g_prev_auto || bitrate != g_prev_bitrate) {
        g_prev_mode = can_mode;
        g_prev_auto = auto_obd;
        g_prev_bitrate = bitrate;
        lcd_fill_rect(16, 60, (uint16_t)(cw - 12), 34, COL_CARD);
        const char *mstr = auto_obd ? "AUTO-OBD"
                         : (can_mode == 1 ? "LISTEN" : (can_mode == 2 ? "OBD-RO" : "STANDBY"));
        uint16_t mcol = (auto_obd || can_mode == 2) ? COL_GREEN
                      : (can_mode == 1 ? COL_CYAN : COL_AMBER);
        lcd_draw_str(18, 61, mstr, mcol, COL_CARD, 2);
        lcd_draw_str(18, 84, (bitrate == 250000U) ? "250 KBPS" : "500 KBPS", COL_WHITE, COL_CARD, 1);
    }

    if (usb_ok != g_prev_usb) {
        g_prev_usb = usb_ok;
        lcd_fill_rect((uint16_t)(c2x + 6), 60, (uint16_t)(cw - 12), 20, COL_CARD);
        lcd_draw_str((uint16_t)(c2x + 8), 62, usb_ok ? "USB READY" : "STANDALONE",
                     usb_ok ? COL_CYAN : COL_GREEN, COL_CARD, 2);
    }

    if (rx_cnt != g_prev_rx) {
        g_prev_rx = rx_cnt;
        char buf[12];
        fmt_u32_dec(rx_cnt, buf, 6);
        lcd_fill_rect(16, 126, (uint16_t)(cw - 12), 28, COL_CARD);
        lcd_draw_str(18, 128, buf, (rx_cnt > 0) ? COL_GREEN : COL_WHITE, COL_CARD, 2);
    }

    if (tx_cnt != g_prev_tx || blk_cnt != g_prev_blk) {
        g_prev_tx = tx_cnt;
        g_prev_blk = blk_cnt;
        char tbuf[12], bbuf[12];
        fmt_u32_dec(tx_cnt, tbuf, 4);
        fmt_u32_dec(blk_cnt, bbuf, 2);
        lcd_fill_rect((uint16_t)(c2x + 6), 124, (uint16_t)(cw - 12), 34, COL_CARD);
        lcd_draw_str((uint16_t)(c2x + 8), 126, "TX:", COL_MUTED, COL_CARD, 1);
        lcd_draw_str((uint16_t)(c2x + 30), 124, tbuf, COL_CYAN, COL_CARD, 2);
        lcd_draw_str((uint16_t)(c2x + 8), 144, "BLK:", COL_MUTED, COL_CARD, 1);
        lcd_draw_str((uint16_t)(c2x + 36), 144, bbuf, (blk_cnt > 0) ? COL_RED : COL_GREEN, COL_CARD, 1);
    }

    if (last_dlc > 0 && (last_id != g_prev_id || rx_cnt != g_prev_rx)) {
        g_prev_id = last_id;
        lcd_fill_rect(16, 189, 288, 18, COL_CARD);
        char line[48];
        int p = 0;
        if (last_ext) { fmt_u32_hex(last_id, &line[p], 8); p += 8; }
        else          { fmt_u32_hex(last_id, &line[p], 3); p += 3; }
        line[p++] = ' '; line[p++] = ':'; line[p++] = ' ';
        for (uint8_t i = 0; i < last_dlc && i < 8; i++) {
            fmt_u32_hex(last_data[i], &line[p], 2); p += 2;
            line[p++] = ' ';
        }
        line[p] = '\0';
        lcd_draw_str(18, 192, line, COL_WHITE, COL_CARD, 1);
    }

    if (esr != g_prev_esr) {
        g_prev_esr = esr;
        char ebuf[16] = "ESR:00000000";
        fmt_u32_hex(esr, &ebuf[4], 8);
        lcd_draw_str((uint16_t)(g_lcd_w - 94), 214, ebuf,
                     (esr == 0) ? COL_MUTED : COL_AMBER, COL_CARD, 1);
    }
}

void lcd_update_live(int view, int can_mode, int auto_obd, uint32_t bitrate,
                     uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                     uint32_t esr, int usb_ok,
                     uint32_t last_id, int last_ext, const uint8_t *last_data, uint8_t last_dlc,
                     const obd_live_t *obd, uint32_t ms) {
    if (view == 0) {
        update_cluster_view(can_mode, auto_obd, rx_cnt, esr, usb_ok, obd);
    } else {
        update_monitor_view(can_mode, auto_obd, bitrate, rx_cnt, tx_cnt, blk_cnt,
                            esr, usb_ok, last_id, last_ext, last_data, last_dlc);
    }

    uint8_t hb = (uint8_t)((ms / 500U) & 1U);
    if (hb != g_prev_hb) {
        g_prev_hb = hb;
        lcd_fill_rect((uint16_t)(g_lcd_w - 86), 13, 6, 6, hb ? COL_GREEN : COL_BORDER);
    }
}
