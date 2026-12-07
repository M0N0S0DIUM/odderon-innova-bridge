/* 8-bit 8080 Parallel TFT LCD Driver & Odderon 4-View Live Dashboard
 * over STM32F427 FMC Bank 1 Subbank 3 (NE3) for Innova 5310.
 *
 * Verified Stock Hardware Pinout (3100RS_3150RS_5310_5410_5034_REVC):
 *   - FMC_D0..D7 : PD14, PD15, PD0, PD1, PE7, PE8, PE9, PE10 (AF12)
 *   - FMC_NOE    : PD4  (AF12)
 *   - FMC_NWE    : PD5  (AF12)
 *   - FMC_NE3    : PG10 (AF12) -> Bank 1 Subbank 3 @ 0x68000000
 *   - FMC_A0     : PF0  (AF12) -> RS / D/C (CMD = 0x68000000, DATA = 0x68000001)
 *   - FMC_NCE2   : PD7  (kept HIGH so NAND U5 stays deselected)
 *   - LCD_RST    : PD3  (active-low hardware reset)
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

#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8U) << 8) | (((g) & 0xFCU) << 3) | (((b) & 0xF8U) >> 3)))
#define COL_BG          RGB565(0, 0, 0)
#define COL_HEADER      RGB565(6, 10, 14)
#define COL_CARD        RGB565(10, 14, 20)
#define COL_BAR_BG      RGB565(24, 32, 44)
#define COL_BORDER      RGB565(38, 50, 66)
#define COL_SEL_BG      RGB565(12, 74, 110)
#define COL_GREEN       RGB565(34, 211, 140)
#define COL_GREEN_DIM   RGB565(6, 48, 32)
#define COL_CYAN        RGB565(56, 189, 248)
#define COL_AMBER       RGB565(251, 191, 36)
#define COL_RED         RGB565(248, 90, 90)
#define COL_RED_DIM     RGB565(70, 14, 14)
#define COL_WHITE       RGB565(255, 255, 255)
#define COL_MUTED       RGB565(132, 148, 170)

static uint16_t g_lcd_w = 320;
static uint16_t g_lcd_h = 240;

static int      g_prev_mode = -1;
static int      g_prev_auto = -1;
static uint32_t g_prev_bitrate = 0;
static uint32_t g_prev_rx = 0xFFFFFFFFUL;
static uint32_t g_prev_tx = 0xFFFFFFFFUL;
static uint32_t g_prev_blk = 0xFFFFFFFFUL;
static uint32_t g_prev_esr = 0xFFFFFFFFUL;
static int      g_prev_usb = -1;
static int      g_prev_muted = -1;
static int      g_prev_pro = -1;
static uint32_t g_prev_id = 0xFFFFFFFFUL;
static uint8_t  g_prev_hb = 0xFF;

static uint32_t g_c_speed = 0xFFFFFFFFUL;
static uint32_t g_c_soc   = 0xFFFFFFFFUL;
static uint32_t g_c_rpm   = 0xFFFFFFFFUL;
static uint32_t g_c_fuel  = 0xFFFFFFFFUL;
static uint32_t g_c_cool  = 0xFFFFFFFFUL;
static uint32_t g_c_vbus  = 0xFFFFFFFFUL;
static uint32_t g_c_foot  = 0xFFFFFFFFUL;
static uint32_t g_c_dtc   = 0xFFFFFFFFUL;
static uint32_t g_c_wifi  = 0xFFFFFFFFUL;
static uint32_t g_c_svc   = 0xFFFFFFFFUL;
static uint32_t g_c_graph = 0xFFFFFFFFUL;
static uint32_t g_c_rdy   = 0xFFFFFFFFUL;
static uint32_t g_c_menu  = 0xFFFFFFFFUL;
static uint32_t g_c_bb    = 0xFFFFFFFFUL;

static void reset_caches(void) {
    g_prev_mode = -1; g_prev_auto = -1; g_prev_bitrate = 0;
    g_prev_rx = 0xFFFFFFFFUL; g_prev_tx = 0xFFFFFFFFUL; g_prev_blk = 0xFFFFFFFFUL;
    g_prev_esr = 0xFFFFFFFFUL; g_prev_usb = -1; g_prev_muted = -1; g_prev_pro = -1;
    g_prev_id = 0xFFFFFFFFUL; g_prev_hb = 0xFF;
    g_c_speed = 0xFFFFFFFFUL; g_c_soc = 0xFFFFFFFFUL; g_c_rpm = 0xFFFFFFFFUL;
    g_c_fuel = 0xFFFFFFFFUL; g_c_cool = 0xFFFFFFFFUL; g_c_vbus = 0xFFFFFFFFUL;
    g_c_foot = 0xFFFFFFFFUL; g_c_dtc = 0xFFFFFFFFUL; g_c_wifi = 0xFFFFFFFFUL;
    g_c_svc = 0xFFFFFFFFUL; g_c_graph = 0xFFFFFFFFUL; g_c_rdy = 0xFFFFFFFFUL;
    g_c_menu = 0xFFFFFFFFUL; g_c_bb = 0xFFFFFFFFUL;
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
    RCC_AHB3ENR |= (1UL << 0);

    lcd_pin_out(GPIOD_L, 7, 1); /* NAND NCE2 HIGH */
    lcd_pin_out(GPIOD_L, 3, 1); /* LCD_RST HIGH */

    lcd_pin_af12(GPIOD_L, 0);  lcd_pin_af12(GPIOD_L, 1);
    lcd_pin_af12(GPIOD_L, 4);  lcd_pin_af12(GPIOD_L, 5);
    lcd_pin_af12(GPIOD_L, 14); lcd_pin_af12(GPIOD_L, 15);
    lcd_pin_af12(GPIOE_L, 7);  lcd_pin_af12(GPIOE_L, 8);
    lcd_pin_af12(GPIOE_L, 9);  lcd_pin_af12(GPIOE_L, 10);
    lcd_pin_af12(GPIOF_L, 0);  lcd_pin_af12(GPIOG_L, 10);

    FMC_BCR3 = (1UL << 12) | (1UL << 0);
    FMC_BTR3 = (2UL << 16) | (8UL << 8) | 3UL;

    /* Backlight ON via verified PF7 (Q1 LCD LED boost/switch) */
    lcd_pin_out(GPIOF_L, 7, 1);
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
    uint8_t hi = (uint8_t)(color >> 8), lo = (uint8_t)(color & 0xFF);
    uint32_t n = (uint32_t)w * (uint32_t)h;
    while (n--) { LCD_DAT = hi; LCD_DAT = lo; }
}

static void lcd_draw_box(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t fill, uint16_t border) {
    lcd_fill_rect(x, y, w, h, fill);
    lcd_fill_rect(x, y, w, 1, border);
    lcd_fill_rect(x, (uint16_t)(y + h - 1U), w, 1, border);
    lcd_fill_rect(x, y, 1, h, border);
    lcd_fill_rect((uint16_t)(x + w - 1U), y, 1, h, border);
}

static void lcd_draw_box_thick(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t fill, uint16_t border) {
    lcd_fill_rect(x, y, w, h, fill);
    lcd_fill_rect(x, y, w, 2, border);
    lcd_fill_rect(x, (uint16_t)(y + h - 2U), w, 2, border);
    lcd_fill_rect(x, y, 2, h, border);
    lcd_fill_rect((uint16_t)(x + w - 2U), y, 2, h, border);
}

static void lcd_draw_bar(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint32_t pct, uint16_t fg) {
    if (pct > 100U) pct = 100U;
    uint16_t fw = (uint16_t)((w * pct) / 100U);
    if (fw > 0) lcd_fill_rect(x, y, fw, h, fg);
    if (fw < w) lcd_fill_rect((uint16_t)(x + fw), y, (uint16_t)(w - fw), h, COL_BAR_BG);
}

static const uint8_t FONT5X7[64][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40},
};

static void lcd_draw_char(uint16_t x, uint16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale) {
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c < 32 || c > 95) c = '?';
    const uint8_t *glyph = FONT5X7[c - 32];
    uint16_t cw = (uint16_t)(6U * scale), ch = (uint16_t)(7U * scale);
    if (x + cw > g_lcd_w || y + ch > g_lcd_h) return;
    lcd_set_window(x, y, (uint16_t)(x + cw - 1U), (uint16_t)(y + ch - 1U));
    uint8_t fhi = (uint8_t)(fg >> 8), flo = (uint8_t)(fg & 0xFF);
    uint8_t bhi = (uint8_t)(bg >> 8), blo = (uint8_t)(bg & 0xFF);
    for (uint8_t row = 0; row < 7U; row++) {
        for (uint8_t sy = 0; sy < scale; sy++) {
            for (uint8_t col = 0; col < 6U; col++) {
                int on = (col < 5U) && ((glyph[col] >> row) & 1U);
                uint8_t hi = on ? fhi : bhi, lo = on ? flo : blo;
                for (uint8_t sx = 0; sx < scale; sx++) { LCD_DAT = hi; LCD_DAT = lo; }
            }
        }
    }
}

static uint16_t str_len_u16(const char *s) { uint16_t n = 0; while (s[n]) n++; return n; }

static void lcd_draw_str(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale) {
    while (*s) { lcd_draw_char(x, y, *s++, fg, bg, scale); x = (uint16_t)(x + 6U * scale); }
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
    while (v > 0 && n < 10) { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; }
    while (n < min_digits) tmp[n++] = '0';
    int p = 0;
    while (n > 0) buf[p++] = tmp[--n];
    buf[p] = '\0';
}

static void fmt_u32_hex(uint32_t v, char *buf, int digits) {
    static const char H[] = "0123456789ABCDEF";
    for (int i = digits - 1; i >= 0; i--) { buf[i] = H[v & 0xFU]; v >>= 4; }
    buf[digits] = '\0';
}

void lcd_set_madctl(uint8_t madctl, int invert) {
    lcd_cmd(0x36); lcd_dat(madctl);
    lcd_cmd(invert ? 0x21 : 0x20);
    if (madctl & 0x20U) { g_lcd_w = 320; g_lcd_h = 240; }
    else                { g_lcd_w = 240; g_lcd_h = 320; }
}

void lcd_show_banner(const char *title, const char *sub) {
    lcd_fill_rect(0, 40, g_lcd_w, 194, COL_BG);
    lcd_draw_box(20, 72, 280, 116, COL_CARD, COL_GREEN);
    lcd_draw_centered(160, 102, title, COL_WHITE, COL_CARD, 3);
    lcd_draw_centered(160, 148, sub, COL_CYAN, COL_CARD, 2);
}

void lcd_set_backlight(int on) {
    if (on) {
        lcd_cmd(0x29); /* Display ON */
        lcd_pin_out(GPIOF_L, 7, 1);
    } else {
        /* True hardware backlight OFF via PF7=0 + black framebuffer (zero white flash) */
        lcd_pin_out(GPIOF_L, 7, 0);
        lcd_fill_rect(0, 0, g_lcd_w, g_lcd_h, COL_BG);
    }
}

void lcd_init_display(void) {
    /* Hardware reset pulse on verified PD3 (LCD_RST) */
    lcd_pin_out(GPIOD_L, 3, 0); lcd_delay_ms(15);
    lcd_pin_out(GPIOD_L, 3, 1); lcd_delay_ms(40);

    lcd_cmd(0x01); lcd_delay_ms(80);
    lcd_cmd(0x11); lcd_delay_ms(120);
    lcd_cmd(0x3A); lcd_dat(0x55);
    lcd_set_madctl(0xA0, 0);
    lcd_cmd(0x26); lcd_dat(0x01);
    lcd_cmd(0x13);
    lcd_cmd(0x29); lcd_delay_ms(20);
    lcd_fill_rect(0, 0, g_lcd_w, g_lcd_h, COL_BG);
}

static void draw_header(int view, int pro_unlocked) {
    /* Header title + spatial page slot matching 1..8 Tools Menu order */
    static const char *VNAMES[9] = {
        "CLU 1/8", "MON 5/8", "DTC 3/8", "WIR 6/8", "SVC 8/8", "GRP 2/8", "RDY 4/8", "TOOLS", "LOG 7/8"
    };
    int vi = (view >= 0 && view < 9) ? view : 0;
    lcd_fill_rect(0, 0, g_lcd_w, 32, COL_HEADER);
    lcd_fill_rect(0, 32, g_lcd_w, 2, pro_unlocked ? COL_RED : COL_GREEN);
    lcd_draw_str(8, 9, "ODDERON", COL_WHITE, COL_HEADER, 2);
    lcd_draw_str(96, 9, "5310", pro_unlocked ? COL_RED : COL_GREEN, COL_HEADER, 2);
    lcd_draw_str(150, 13, VNAMES[vi], COL_CYAN, COL_HEADER, 1);

    if (pro_unlocked) {
        lcd_draw_box((uint16_t)(g_lcd_w - 72), 6, 64, 20, COL_RED_DIM, COL_RED);
        lcd_draw_str((uint16_t)(g_lcd_w - 67), 12, "PRO WRITE", COL_RED, COL_RED_DIM, 1);
    } else {
        lcd_draw_box((uint16_t)(g_lcd_w - 72), 6, 64, 20, COL_GREEN_DIM, COL_GREEN);
        lcd_draw_str((uint16_t)(g_lcd_w - 67), 12, "READ-ONLY", COL_GREEN, COL_GREEN_DIM, 1);
    }
}

void lcd_draw_view(int view, int can_mode, int auto_obd, uint32_t bitrate,
                   uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                   uint32_t esr, uint8_t u6_r0b, int usb_ok, int muted,
                   const obd_live_t *obd, const dtc_state_t *dtcs,
                   const esp32_status_t *esp, const service_state_t *svc,
                   const perf_graph_t *perf, const ui_nav_t *nav, uint32_t ms) {
    reset_caches();
    lcd_fill_rect(0, 0, g_lcd_w, g_lcd_h, COL_BG);
    draw_header(view, svc->pro_unlocked);
    g_prev_pro = svc->pro_unlocked;

    if (view == 0) {
        static const uint16_t xs[3] = { 7, 111, 215 };
        static const char *top_lbl[3] = { "SPEED", "HV BATTERY", "ENGINE" };
        static const char *bot_lbl[3] = { "FUEL", "COOLANT", "12V BUS" };
        for (int i = 0; i < 3; i++) {
            lcd_draw_box(xs[i], 40, 98, 78, COL_CARD, COL_BORDER);
            lcd_draw_centered((uint16_t)(xs[i] + 49), 46, top_lbl[i], COL_MUTED, COL_CARD, 1);
            lcd_draw_box(xs[i], 124, 98, 78, COL_CARD, COL_BORDER);
            lcd_draw_centered((uint16_t)(xs[i] + 49), 130, bot_lbl[i], COL_MUTED, COL_CARD, 1);
        }
        lcd_draw_box(7, 208, 306, 26, COL_CARD, COL_BORDER);
    } else if (view == 1) {
        uint16_t cw = 146, c2x = 164;
        lcd_draw_box(10, 42, cw, 58, COL_CARD, COL_BORDER);
        lcd_draw_str(18, 48, svc->bus_mscan ? "CAN1 MS-CAN P3/11" : "CAN1 HS-CAN P6/14",
                     svc->bus_mscan ? COL_AMBER : COL_MUTED, COL_CARD, 1);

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
        lcd_draw_str(18, 174, "LAST CAN FRAME   ENT:ZERO  M:MENU", COL_MUTED, COL_CARD, 1);
        lcd_draw_str(18, 192, "WAITING FOR VEHICLE CAN...", COL_MUTED, COL_CARD, 1);
    } else if (view == 2) {
        /* View 2: All-System OBD-II + UDS 0x19 DTC & MIL Scanner */
        lcd_draw_box(8, 40, 304, 42, COL_CARD, COL_BORDER);
        lcd_draw_box(8, 88, 304, 114, COL_CARD, COL_BORDER);
        lcd_draw_box(8, 208, 304, 26, COL_CARD, COL_BORDER);
        lcd_draw_str(14, 217, "ENT:SCAN  ERS:CLR  FF:RDY  M:MENU", COL_MUTED, COL_CARD, 1);
    } else if (view == 3) {
        /* View 3: ESP32 Wi-Fi AP & Bluetooth BLE Bridge */
        lcd_draw_box(8, 40, 304, 84, COL_CARD, COL_BORDER);
        lcd_draw_str(16, 48, "WIFI ACCESS POINT (ESP32-WROOM-32D)", COL_MUTED, COL_CARD, 1);
        lcd_draw_str(16, 64, "SSID: ODDERON-5310", COL_WHITE, COL_CARD, 2);
        lcd_draw_str(16, 86, "PASS: ODDERON5310", COL_CYAN, COL_CARD, 1);
        lcd_draw_str(16, 102, "TCP:  192.168.4.1 : 35000 (ELM327)", COL_GREEN, COL_CARD, 1);

        lcd_draw_box(8, 130, 304, 72, COL_CARD, COL_BORDER);
        lcd_draw_str(16, 138, "BLUETOOTH LE & BRIDGE STATE", COL_MUTED, COL_CARD, 1);
        lcd_draw_str(16, 154, "BLE:  ODDERON5310 (FFE0/FFE4/FFE9)", COL_CYAN, COL_CARD, 1);

        lcd_draw_box(8, 208, 304, 26, COL_CARD, COL_BORDER);
        lcd_draw_str(14, 217, "ENT/S:STEALTH  LNK:RADIO  M:MENU", COL_MUTED, COL_CARD, 1);
    } else if (view == 4) {
        /* View 4: Pro Service & Bidirectional Diagnostic Menu */
        lcd_draw_box(8, 40, 304, 162, COL_CARD, COL_BORDER);
        lcd_draw_box(8, 208, 304, 26, COL_CARD, COL_BORDER);
        lcd_draw_str(14, 217, "UP/DN:SEL  ENT:RUN  ERS:LCK M:MENU", COL_MUTED, COL_CARD, 1);
    } else if (view == 5) {
        /* View 5: Live Waveform Grapher + 0-60 Timer + 12V Battery Health */
        lcd_draw_box(8, 40, 304, 102, COL_CARD, COL_BORDER);
        lcd_draw_box(8, 148, 196, 54, COL_CARD, COL_BORDER);
        lcd_draw_box(210, 148, 102, 54, COL_CARD, COL_BORDER);
        lcd_draw_box(8, 208, 304, 26, COL_CARD, COL_BORDER);
        lcd_draw_str(14, 217, "UP/DN:CHAN  ENT:RST  LD:CLU M:MENU", COL_MUTED, COL_CARD, 1);
    } else if (view == 6) {
        /* View 6: I/M Smog Readiness Matrix + Pro Fuel Trims & Load */
        lcd_draw_box(8, 40, 304, 96, COL_CARD, COL_BORDER);
        lcd_draw_box(8, 142, 304, 60, COL_CARD, COL_BORDER);
        lcd_draw_box(8, 208, 304, 26, COL_CARD, COL_BORDER);
        lcd_draw_str(14, 217, "UP/DN:PAGE  FF:DTCS  M:MENU", COL_MUTED, COL_CARD, 1);
    } else if (view == 7) {
        /* View 7: Visual 2x4 Tool Launcher Menu (M button) */
        lcd_draw_box(8, 208, 304, 26, COL_CARD, COL_BORDER);
        lcd_draw_str(14, 217, "UP/DN:MOVE  ENT:OPEN  M:BACK", COL_MUTED, COL_CARD, 1);
    } else {
        /* View 8: Standalone 896 KB Bank-2 Flash Black-Box Logger */
        lcd_draw_box(8, 40, 304, 162, COL_CARD, COL_BORDER);
        lcd_draw_box(8, 208, 304, 26, COL_CARD, COL_BORDER);
        lcd_draw_str(14, 217, "ERASE:WIPE  UP/DN:PAGE  M:MENU", COL_MUTED, COL_CARD, 1);
    }

    uint8_t z[8] = {0};
    lcd_update_live(view, can_mode, auto_obd, bitrate, rx_cnt, tx_cnt, blk_cnt,
                    esr, usb_ok, muted, 0, 0, z, 0, obd, dtcs, esp, svc, perf, nav, ms);
}

static void update_cluster_view(int can_mode, int auto_obd, uint32_t rx_cnt,
                                int usb_ok, const obd_live_t *obd,
                                const dtc_state_t *dtcs, const esp32_status_t *esp,
                                int metric) {
    char buf[20];

    uint32_t sp_key = (obd->has_speed ? ((uint32_t)obd->speed_kph | 0x10000UL) : 0UL) | ((uint32_t)metric << 20);
    if (sp_key != g_c_speed) {
        g_c_speed = sp_key;
        lcd_fill_rect(12, 58, 88, 54, COL_CARD);
        if (obd->has_speed) {
            uint32_t spd = metric ? (uint32_t)obd->speed_kph : (((uint32_t)obd->speed_kph * 621U + 500U) / 1000U);
            fmt_u32_dec(spd, buf, 1);
            lcd_draw_centered(56, 62, buf, COL_WHITE, COL_CARD, 3);
            lcd_draw_centered(56, 90, metric ? "KM/H" : "MPH", COL_MUTED, COL_CARD, 1);
            lcd_draw_centered(56, 103, (spd == 0) ? "STOPPED" : "DRIVING",
                              (spd == 0) ? COL_MUTED : COL_GREEN, COL_CARD, 1);
        } else {
            lcd_draw_centered(56, 64, "--", COL_MUTED, COL_CARD, 3);
            lcd_draw_centered(56, 96, metric ? "KM/H" : "MPH", COL_MUTED, COL_CARD, 1);
        }
    }

    uint32_t soc_key = obd->has_soc ? ((uint32_t)obd->soc_raw | 0x10000UL) : 0UL;
    if (soc_key != g_c_soc) {
        g_c_soc = soc_key;
        lcd_fill_rect(116, 58, 88, 54, COL_CARD);
        if (obd->has_soc) {
            uint32_t pct = ((uint32_t)obd->soc_raw * 100U + 127U) / 255U;
            fmt_u32_dec(pct, buf, 1);
            uint16_t n = str_len_u16(buf); buf[n] = '%'; buf[n + 1] = '\0';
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

    uint32_t fuel_key = obd->has_fuel ? ((uint32_t)obd->fuel_raw | 0x10000UL) : 0UL;
    if (fuel_key != g_c_fuel) {
        g_c_fuel = fuel_key;
        lcd_fill_rect(12, 142, 88, 54, COL_CARD);
        if (obd->has_fuel) {
            uint32_t pct = ((uint32_t)obd->fuel_raw * 100U + 127U) / 255U;
            fmt_u32_dec(pct, buf, 1);
            uint16_t n = str_len_u16(buf); buf[n] = '%'; buf[n + 1] = '\0';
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

    uint32_t cool_key = (obd->has_coolant ? (((uint32_t)(obd->coolant_c + 100)) | 0x10000UL) : 0UL) | ((uint32_t)metric << 20);
    if (cool_key != g_c_cool) {
        g_c_cool = cool_key;
        lcd_fill_rect(116, 142, 88, 54, COL_CARD);
        if (obd->has_coolant) {
            int c = (int)obd->coolant_c;
            int main_t = metric ? c : ((c * 9) / 5 + 32);
            int sub_t  = metric ? ((c * 9) / 5 + 32) : c;
            int p = 0;
            if (main_t < 0) { buf[p++] = '-'; main_t = -main_t; }
            fmt_u32_dec((uint32_t)main_t, &buf[p], 1);
            uint16_t n = str_len_u16(buf); buf[n] = metric ? 'C' : 'F'; buf[n + 1] = '\0';
            uint16_t col = (c >= 102) ? COL_RED : (c < 50 ? COL_CYAN : COL_WHITE);
            lcd_draw_centered(160, 146, buf, col, COL_CARD, 3);
            char cbuf[16]; int cp = 0;
            if (sub_t < 0) { cbuf[cp++] = '-'; sub_t = -sub_t; }
            fmt_u32_dec((uint32_t)sub_t, &cbuf[cp], 1);
            uint16_t cn = str_len_u16(cbuf); cbuf[cn] = metric ? 'F' : 'C'; cbuf[cn + 1] = '\0';
            lcd_draw_centered(160, 187, cbuf, COL_MUTED, COL_CARD, 1);
        } else {
            lcd_draw_centered(160, 148, metric ? "--C" : "--F", COL_MUTED, COL_CARD, 3);
            lcd_draw_centered(160, 187, "TEMP", COL_MUTED, COL_CARD, 1);
        }
    }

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
            buf[n++] = '.'; buf[n++] = (char)('0' + tenth); buf[n++] = 'V'; buf[n] = '\0';
            int dcdc = (mv >= 13400U);
            lcd_draw_centered(264, 150, buf, COL_WHITE, COL_CARD, 2);
            lcd_draw_centered(264, 187, dcdc ? "DC-DC ON" : "BATTERY",
                              dcdc ? COL_GREEN : COL_AMBER, COL_CARD, 1);
        } else {
            lcd_draw_centered(264, 150, "--.-V", COL_MUTED, COL_CARD, 2);
            lcd_draw_centered(264, 187, "VOLTS", COL_MUTED, COL_CARD, 1);
        }
    }

    uint32_t fkey = (rx_cnt & 0xFFFFUL) ^ ((uint32_t)can_mode << 16) ^ ((uint32_t)auto_obd << 19)
                  ^ ((uint32_t)usb_ok << 20) ^ ((uint32_t)esp->state << 21) ^ ((uint32_t)dtcs->total_listed << 24)
                  ^ ((uint32_t)metric << 30);
    if (fkey != g_c_foot) {
        g_c_foot = fkey;
        lcd_fill_rect(11, 212, 298, 18, COL_CARD);
        const char *st = auto_obd ? "AUTO-OBD" : (can_mode == 2 ? "OBD-RO" : (can_mode == 1 ? "LISTEN" : (usb_ok ? "USB READY" : "WAIT 12V")));
        lcd_draw_str(14, 217, st, (auto_obd || can_mode == 2) ? COL_GREEN : COL_CYAN, COL_CARD, 1);

        const char *wst = (esp->state == ESP_READY) ? "WIFI:ON" : (esp->state == ESP_OFF ? "WIFI:OFF" : "WIFI:..");
        lcd_draw_str(92, 217, wst, (esp->state == ESP_READY) ? COL_GREEN : COL_MUTED, COL_CARD, 1);

        char rbuf[16] = "RX:";
        fmt_u32_dec(rx_cnt, &rbuf[3], 4);
        lcd_draw_str(152, 217, rbuf, (rx_cnt > 0) ? COL_WHITE : COL_MUTED, COL_CARD, 1);
        lcd_draw_str(214, 217, metric ? "ENT:KPH M:MENU" : "ENT:MPH M:MENU", COL_MUTED, COL_CARD, 1);
    }
}

static void update_monitor_view(int can_mode, int auto_obd, uint32_t bitrate,
                                uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                                uint32_t esr, int usb_ok,
                                uint32_t last_id, int last_ext, const uint8_t *last_data, uint8_t last_dlc) {
    uint16_t cw = 146, c2x = 164;
    if (can_mode != g_prev_mode || auto_obd != g_prev_auto || bitrate != g_prev_bitrate) {
        g_prev_mode = can_mode; g_prev_auto = auto_obd; g_prev_bitrate = bitrate;
        lcd_fill_rect(16, 60, (uint16_t)(cw - 12), 34, COL_CARD);
        const char *mstr = auto_obd ? "AUTO-OBD" : (can_mode == 1 ? "LISTEN" : (can_mode == 2 ? "OBD-RO" : "STANDBY"));
        uint16_t mcol = (auto_obd || can_mode == 2) ? COL_GREEN : (can_mode == 1 ? COL_CYAN : COL_AMBER);
        lcd_draw_str(18, 61, mstr, mcol, COL_CARD, 2);
        lcd_draw_str(18, 84, (bitrate == 125000U) ? "125 KBPS" : ((bitrate == 250000U) ? "250 KBPS" : "500 KBPS"),
                     COL_WHITE, COL_CARD, 1);
    }
    if (usb_ok != g_prev_usb) {
        g_prev_usb = usb_ok;
        lcd_fill_rect((uint16_t)(c2x + 6), 60, (uint16_t)(cw - 12), 20, COL_CARD);
        lcd_draw_str((uint16_t)(c2x + 8), 62, usb_ok ? "USB READY" : "STANDALONE",
                     usb_ok ? COL_CYAN : COL_GREEN, COL_CARD, 2);
    }
    int rx_changed = (rx_cnt != g_prev_rx);
    if (rx_changed) {
        g_prev_rx = rx_cnt;
        char buf[12]; fmt_u32_dec(rx_cnt, buf, 6);
        lcd_fill_rect(16, 126, (uint16_t)(cw - 12), 28, COL_CARD);
        lcd_draw_str(18, 128, buf, (rx_cnt > 0) ? COL_GREEN : COL_WHITE, COL_CARD, 2);
    }
    if (tx_cnt != g_prev_tx || blk_cnt != g_prev_blk) {
        g_prev_tx = tx_cnt; g_prev_blk = blk_cnt;
        char tbuf[12], bbuf[12]; fmt_u32_dec(tx_cnt, tbuf, 4); fmt_u32_dec(blk_cnt, bbuf, 2);
        lcd_fill_rect((uint16_t)(c2x + 6), 124, (uint16_t)(cw - 12), 34, COL_CARD);
        lcd_draw_str((uint16_t)(c2x + 8), 126, "TX:", COL_MUTED, COL_CARD, 1);
        lcd_draw_str((uint16_t)(c2x + 30), 124, tbuf, COL_CYAN, COL_CARD, 2);
        lcd_draw_str((uint16_t)(c2x + 8), 144, "BLK:", COL_MUTED, COL_CARD, 1);
        lcd_draw_str((uint16_t)(c2x + 36), 144, bbuf, (blk_cnt > 0) ? COL_RED : COL_GREEN, COL_CARD, 1);
    }
    if (last_dlc > 0 && (last_id != g_prev_id || rx_changed)) {
        g_prev_id = last_id;
        lcd_fill_rect(16, 189, 288, 18, COL_CARD);
        char line[48]; int p = 0;
        if (last_ext) { fmt_u32_hex(last_id, &line[p], 8); p += 8; }
        else          { fmt_u32_hex(last_id, &line[p], 3); p += 3; }
        line[p++] = ' '; line[p++] = ':'; line[p++] = ' ';
        for (uint8_t i = 0; i < last_dlc && i < 8; i++) { fmt_u32_hex(last_data[i], &line[p], 2); p += 2; line[p++] = ' '; }
        line[p] = '\0';
        lcd_draw_str(18, 192, line, COL_WHITE, COL_CARD, 1);
    }
    if (esr != g_prev_esr) {
        g_prev_esr = esr;
        char ebuf[16] = "ESR:00000000"; fmt_u32_hex(esr, &ebuf[4], 8);
        lcd_draw_str((uint16_t)(g_lcd_w - 94), 214, ebuf, (esr == 0) ? COL_MUTED : COL_AMBER, COL_CARD, 1);
    }
}

typedef struct {
    uint16_t    code;
    const char *desc;
} dtc_desc_t;

static uint16_t dtc_code_to_u16(const char *s) {
    uint16_t pfx = 0;
    if (s[0] == 'C') pfx = 1U;
    else if (s[0] == 'B') pfx = 2U;
    else if (s[0] == 'U') pfx = 3U;
    else if (s[0] != 'P') return 0xFFFFU;
    uint16_t v = (uint16_t)(pfx << 14);
    for (int i = 1; i < 5; i++) {
        char c = s[i];
        uint16_t nib;
        if (c >= '0' && c <= '9') nib = (uint16_t)(c - '0');
        else if (c >= 'A' && c <= 'F') nib = (uint16_t)(c - 'A' + 10);
        else if (c >= 'a' && c <= 'f') nib = (uint16_t)(c - 'a' + 10);
        else return 0xFFFFU;
        if (i == 1) v |= (uint16_t)((nib & 3U) << 12);
        else        v |= (uint16_t)(nib << ((4 - i) * 4));
    }
    return v;
}

/* On-device offline SAE J2012 + Honda/Acura/Hybrid/ABS/SRS/CAN descriptions (<=28 chars) */
static const dtc_desc_t DTC_DB[] = {
    /* Powertrain: Cam/Fuel/Air/O2/Coolant/Throttle */
    { 0x0010, "INTAKE CAM ACTUATOR B1" },
    { 0x0011, "INTAKE CAM OVER-ADVANCED" },
    { 0x0012, "INTAKE CAM OVER-RETARDED" },
    { 0x0014, "EXHAUST CAM OVER-ADVANCED" },
    { 0x0016, "CRANK/CAM CORREL B1 SEN A" },
    { 0x0017, "CRANK/CAM CORREL B1 SEN B" },
    { 0x0030, "HO2S HEATER CTRL B1S1" },
    { 0x0031, "HO2S HEATER LOW B1S1" },
    { 0x0032, "HO2S HEATER HIGH B1S1" },
    { 0x0036, "HO2S HEATER CTRL B1S2" },
    { 0x0037, "HO2S HEATER LOW B1S2" },
    { 0x0038, "HO2S HEATER HIGH B1S2" },
    { 0x0087, "FUEL RAIL PRESS TOO LOW" },
    { 0x0088, "FUEL RAIL PRESS TOO HIGH" },
    { 0x0100, "MAF SENSOR CIRCUIT" },
    { 0x0101, "MAF SENSOR RANGE/PERF" },
    { 0x0102, "MAF SENSOR LOW INPUT" },
    { 0x0103, "MAF SENSOR HIGH INPUT" },
    { 0x0106, "MAP SENSOR RANGE/PERF" },
    { 0x0107, "MAP SENSOR CIRCUIT LOW" },
    { 0x0108, "MAP SENSOR CIRCUIT HIGH" },
    { 0x0112, "INTAKE AIR TEMP LOW" },
    { 0x0113, "INTAKE AIR TEMP HIGH" },
    { 0x0115, "COOLANT TEMP CIRCUIT" },
    { 0x0116, "COOLANT TEMP RANGE/PERF" },
    { 0x0117, "COOLANT TEMP CIRCUIT LOW" },
    { 0x0118, "COOLANT TEMP CIRCUIT HIGH" },
    { 0x0121, "TPS SENSOR A RANGE/PERF" },
    { 0x0122, "TPS SENSOR A CIRCUIT LOW" },
    { 0x0123, "TPS SENSOR A CIRCUIT HIGH" },
    { 0x0128, "COOLANT THERMOSTAT STUCK" },
    { 0x0130, "O2 SENSOR CIRCUIT B1S1" },
    { 0x0131, "O2 SENSOR LOW VOLT B1S1" },
    { 0x0132, "O2 SENSOR HIGH VOLT B1S1" },
    { 0x0133, "O2 SENSOR SLOW RESP B1S1" },
    { 0x0134, "O2 SENSOR NO ACTIV B1S1" },
    { 0x0135, "O2 HEATER CIRCUIT B1S1" },
    { 0x0137, "O2 SENSOR LOW VOLT B1S2" },
    { 0x0138, "O2 SENSOR HIGH VOLT B1S2" },
    { 0x0139, "O2 SENSOR SLOW RESP B1S2" },
    { 0x0141, "O2 HEATER CIRCUIT B1S2" },
    { 0x0171, "SYSTEM TOO LEAN (BANK 1)" },
    { 0x0172, "SYSTEM TOO RICH (BANK 1)" },
    { 0x0174, "SYSTEM TOO LEAN (BANK 2)" },
    { 0x0175, "SYSTEM TOO RICH (BANK 2)" },
    { 0x0191, "FUEL RAIL PRESS RANGE" },
    { 0x0201, "INJECTOR CKT CYL 1" },
    { 0x0202, "INJECTOR CKT CYL 2" },
    { 0x0203, "INJECTOR CKT CYL 3" },
    { 0x0204, "INJECTOR CKT CYL 4" },
    { 0x0205, "INJECTOR CKT CYL 5" },
    { 0x0206, "INJECTOR CKT CYL 6" },
    { 0x0217, "ENGINE COOLANT OVERTEMP" },
    { 0x0299, "TURBO UNDERBOOST COND" },
    /* Misfire / Ignition / Crank / Cam */
    { 0x0300, "RANDOM/MULTI MISFIRE" },
    { 0x0301, "CYL 1 MISFIRE DETECTED" },
    { 0x0302, "CYL 2 MISFIRE DETECTED" },
    { 0x0303, "CYL 3 MISFIRE DETECTED" },
    { 0x0304, "CYL 4 MISFIRE DETECTED" },
    { 0x0305, "CYL 5 MISFIRE DETECTED" },
    { 0x0306, "CYL 6 MISFIRE DETECTED" },
    { 0x0307, "CYL 7 MISFIRE DETECTED" },
    { 0x0308, "CYL 8 MISFIRE DETECTED" },
    { 0x0325, "KNOCK SENSOR 1 CKT B1" },
    { 0x0335, "CRANKSHAFT POS SENSOR A" },
    { 0x0339, "CRANK SENSOR INTERMIT" },
    { 0x0340, "CAMSHAFT POS SENSOR A" },
    { 0x0341, "CAMSHAFT POS RANGE/PERF" },
    { 0x0351, "IGNITION COIL A CKT" },
    { 0x0352, "IGNITION COIL B CKT" },
    { 0x0353, "IGNITION COIL C CKT" },
    { 0x0354, "IGNITION COIL D CKT" },
    /* Emissions / Cat / EVAP / EGR */
    { 0x0401, "EGR FLOW INSUFFICIENT" },
    { 0x0402, "EGR FLOW EXCESSIVE" },
    { 0x0404, "EGR CONTROL RANGE/PERF" },
    { 0x0420, "CAT EFFICIENCY LOW (B1)" },
    { 0x0430, "CAT EFFICIENCY LOW (B2)" },
    { 0x0440, "EVAP SYSTEM MALFUNCTION" },
    { 0x0441, "EVAP INCORRECT PURGE" },
    { 0x0442, "EVAP SMALL LEAK DETECT" },
    { 0x0443, "EVAP PURGE VALVE CKT" },
    { 0x0446, "EVAP VENT CONTROL CKT" },
    { 0x0451, "EVAP PRESS SENSOR RANGE" },
    { 0x0452, "EVAP PRESS SENSOR LOW" },
    { 0x0453, "EVAP PRESS SENSOR HIGH" },
    { 0x0455, "EVAP LARGE LEAK DETECT" },
    { 0x0456, "EVAP VERY SMALL LEAK" },
    { 0x0457, "EVAP LEAK (FUEL CAP)" },
    { 0x0496, "EVAP HIGH PURGE FLOW" },
    { 0x0497, "EVAP LOW PURGE FLOW" },
    /* Speed / Idle / Voltage / Trans */
    { 0x0500, "VEHICLE SPEED SENSOR A" },
    { 0x0505, "IDLE AIR CONTROL SYS" },
    { 0x0506, "IDLE RPM LOWER THAN EXP" },
    { 0x0507, "IDLE RPM HIGHER THAN EXP" },
    { 0x0562, "SYSTEM VOLTAGE LOW" },
    { 0x0563, "SYSTEM VOLTAGE HIGH" },
    { 0x0606, "ECM/PCM PROCESSOR FAULT" },
    { 0x0685, "ECM/PCM POWER RELAY CKT" },
    { 0x0700, "TRANS CTRL MIL REQUEST" },
    { 0x0715, "INPUT SPEED SENSOR A" },
    { 0x0720, "OUTPUT SPEED SENSOR CKT" },
    { 0x0730, "INCORRECT GEAR RATIO" },
    { 0x0741, "TCC STUCK OFF / PERF" },
    { 0x0751, "SHIFT SOLENOID A PERF" },
    { 0x0756, "SHIFT SOLENOID B PERF" },
    { 0x0847, "TRANS PRESS SW B LOW" },
    { 0x0848, "TRANS PRESS SW B HIGH" },
    /* Hybrid / EV (P0Axx) */
    { 0x0A00, "MOTOR ELEC COOLANT SEN" },
    { 0x0A08, "DC/DC CONVERTER STATUS" },
    { 0x0A0F, "HYBRID ENG FAIL TO START" },
    { 0x0A1A, "GENERATOR CTRL MODULE" },
    { 0x0A1F, "BATTERY ENERGY CTRL MOD" },
    { 0x0A27, "HV BATTERY PWR OFF CKT" },
    { 0x0A3F, "DRIVE MOTOR A POS SEN" },
    { 0x0A78, "DRIVE MOTOR A INVERTER" },
    { 0x0A7F, "HV PACK DETERIORATION" },
    { 0x0A80, "REPLACE HV BATTERY PACK" },
    { 0x0A82, "HV PACK COOLING FAN 1" },
    { 0x0A90, "DRIVE MOTOR A PERF" },
    { 0x0A93, "INVERTER A COOLING PERF" },
    { 0x0A94, "DC/DC CONVERTER PERF" },
    { 0x0AA6, "HV BATT ISOLATION FAULT" },
    { 0x0AC0, "HV BATT CURRENT SEN A" },
    { 0x0AC4, "HYBRID PCM MIL REQUEST" },
    { 0x0AFB, "HV BATTERY VOLT HIGH" },
    { 0x0AFC, "HV BATTERY VOLT LOW" },
    /* Generic P2xxx + VTEC */
    { 0x2101, "THROTTLE ACTUATOR RANGE" },
    { 0x2135, "TPS A/B VOLT CORREL" },
    { 0x2138, "APP D/E VOLT CORREL" },
    { 0x2176, "THROTTLE IDLE NOT LEARN" },
    { 0x2185, "COOLANT TEMP SEN 2 HIGH" },
    { 0x2195, "O2 B1S1 STUCK LEAN" },
    { 0x2196, "O2 B1S1 STUCK RICH" },
    { 0x219A, "B1 AIR-FUEL IMBALANCE" },
    { 0x2237, "O2 B1S1 POS CURR OPEN" },
    { 0x2251, "O2 B1S1 NEG CURR OPEN" },
    { 0x2270, "O2 B1S2 STUCK LEAN" },
    { 0x2271, "O2 B1S2 STUCK RICH" },
    { 0x2279, "INTAKE AIR SYSTEM LEAK" },
    { 0x2413, "EGR SYSTEM PERFORMANCE" },
    { 0x2422, "EVAP VENT STUCK CLOSED" },
    { 0x2562, "TURBO BOOST POS SEN A" },
    { 0x2646, "VTEC ROCKER ACT STUCK OFF" },
    { 0x2647, "VTEC ROCKER ACT STUCK ON" },
    { 0x2648, "VTEC ROCKER CTRL CKT LOW" },
    { 0x2649, "VTEC ROCKER CTRL CKT HI" },
    /* Honda / Acura OEM Powertrain & Hybrid (P1xxx / P3xxx) */
    { 0x1009, "HONDA VTC ADVANCE FAULT" },
    { 0x1077, "HONDA IMRC LOW RPM FAULT" },
    { 0x1078, "HONDA IMRC HI RPM FAULT" },
    { 0x1128, "HONDA MAP LOWER THAN EXP" },
    { 0x1129, "HONDA MAP HIGHER THAN EXP" },
    { 0x1157, "HONDA A/F SEN AFS HIGH" },
    { 0x1172, "HONDA A/F SEN OUT OF RNG" },
    { 0x1259, "HONDA VTEC SYSTEM FAULT" },
    { 0x1297, "HONDA ELD VOLT LOW" },
    { 0x1298, "HONDA ELD VOLT HIGH" },
    { 0x1359, "HONDA CKP/TDC DISCONN" },
    { 0x1361, "HONDA TDC INTERMITTENT" },
    { 0x1362, "HONDA TDC NO SIGNAL" },
    { 0x1399, "HONDA TEMP CYL MISFIRE" },
    { 0x1433, "HONDA HV PACK DETERIOR" },
    { 0x1454, "HONDA EVAP FTP SEN RNG" },
    { 0x1456, "HONDA EVAP LEAK (TANK)" },
    { 0x1457, "HONDA EVAP LEAK (CANIST)" },
    { 0x145C, "HONDA EVAP PURGE FAULT" },
    { 0x1491, "HONDA EGR INSUFF LIFT" },
    { 0x1519, "HONDA IAC VALVE FAILURE" },
    { 0x1549, "HONDA CHARGING VOLT LOW" },
    { 0x1570, "HONDA HV CELL VOLT PROB" },
    { 0x15A5, "HONDA HV CURR SEN RNG" },
    { 0x1600, "HONDA HYBRID IMA/IMMD" },
    { 0x1607, "HONDA ECM INTERNAL CKT" },
    { 0x1659, "HONDA ETCS PWR RELAY" },
    { 0x16BB, "HONDA DC-DC CHG CTRL" },
    { 0x16BC, "HONDA BATT SENSOR FAULT" },
    { 0x16DA, "HONDA HV COOLING FAN" },
    { 0x16E3, "HONDA IBS COMM FAULT" },
    { 0x1738, "HONDA 2ND CLUTCH SW" },
    { 0x1739, "HONDA 3RD CLUTCH SW" },
    { 0x1750, "HONDA CLUTCH SOL A/B" },
    { 0x1890, "HONDA CVT SHIFT CTRL" },
    { 0x1A00, "HONDA HYBRID MCM FAULT" },
    { 0x1A10, "HONDA HV CONTACTOR CKT" },
    { 0x1A20, "HONDA INVERTER OVERTEMP" },
    { 0x3400, "HONDA VCM CYL DEACT B1" },
    { 0x3497, "HONDA VCM CYL DEACT B2" },
    /* Chassis / ABS / VSA / EPB / EPS (Cxxxx -> 0x4000 base) */
    { 0x4020, "ABS PUMP MOTOR CONTROL" },
    { 0x4031, "LF WHEEL SPEED SENSOR" },
    { 0x4034, "RF WHEEL SPEED SENSOR" },
    { 0x4035, "LF WHEEL SPEED CIRCUIT" },
    { 0x4037, "LR WHEEL SPEED SENSOR" },
    { 0x403A, "RR WHEEL SPEED SENSOR" },
    { 0x4040, "RF WHEEL SPEED CIRCUIT" },
    { 0x4045, "LR WHEEL SPEED CIRCUIT" },
    { 0x4050, "RR WHEEL SPEED CIRCUIT" },
    { 0x4051, "STEERING ANGLE SENSOR" },
    { 0x4061, "LATERAL ACCEL SENSOR" },
    { 0x4063, "YAW RATE SENSOR" },
    { 0x5110, "HONDA VSA PWR SOURCE" },
    { 0x5235, "HONDA VSA BRAKE PRESS" },
    { 0x5555, "HONDA EPS MOTOR/TORQUE" },
    { 0x5A00, "HONDA EPB ACTUATOR" },
    { 0x5B00, "HONDA SAS NOT CALIBR" },
    /* Body / SRS / Honda Sensing (Bxxxx -> 0x8000 base) */
    { 0x8001, "DRIVER AIRBAG STG 1 SRS" },
    { 0x8010, "PASS AIRBAG STG 1 SRS" },
    { 0x8020, "LEFT SIDE AIRBAG SRS" },
    { 0x8028, "RIGHT SIDE AIRBAG SRS" },
    { 0x9000, "HONDA MICU INTERNAL" },
    { 0x9168, "HONDA GAUGE LOST ECM" },
    { 0x9169, "HONDA GAUGE LOST MICU" },
    { 0x9205, "HONDA HVAC COMM FAULT" },
    { 0xAA60, "HONDA SENSING CAM AIM" },
    /* Network / CAN / Honda F-CAN (Uxxxx -> 0xC000 base) */
    { 0xC001, "HIGH SPEED CAN BUS" },
    { 0xC028, "VEHICLE COMM BUS A" },
    { 0xC073, "CAN COMM BUS A OFF" },
    { 0xC100, "LOST COMM WITH ECM/PCM" },
    { 0xC101, "LOST COMM WITH TCM" },
    { 0xC110, "LOST COMM DRIVE MOTOR" },
    { 0xC111, "LOST COMM HV BATT MOD" },
    { 0xC121, "LOST COMM ABS/VSA MOD" },
    { 0xC122, "LOST COMM VSA MODULE" },
    { 0xC126, "LOST COMM STEER ANGLE" },
    { 0xC131, "LOST COMM EPS MODULE" },
    { 0xC140, "LOST COMM BCM / MICU" },
    { 0xC151, "LOST COMM SRS AIRBAG" },
    { 0xC155, "LOST COMM GAUGE CLUSTER" },
    { 0xC164, "LOST COMM HVAC MODULE" },
    { 0xC235, "LOST COMM FRONT RADAR" },
    { 0xC401, "INVALID DATA FROM ECM" },
    { 0xC415, "INVALID DATA FROM ABS" },
    { 0xC416, "INVALID DATA FROM VSA" },
    { 0xC422, "INVALID DATA FROM BCM" },
    { 0xD280, "HONDA F-CAN BUS OFF" },
    { 0xD281, "HONDA F-CAN LOST ECM" },
    { 0xD28D, "HONDA LOST COMM EPB" },
    { 0xF000, "MODULE INTERNAL / AIM" },
    { 0xF003, "MODULE BATT VOLT RANGE" }
};

static const char *dtc_describe_short(const char *code) {
    uint16_t k = dtc_code_to_u16(code);
    if (k != 0xFFFFU) {
        for (uint32_t i = 0; i < (uint32_t)(sizeof(DTC_DB) / sizeof(DTC_DB[0])); i++) {
            if (DTC_DB[i].code == k) return DTC_DB[i].desc;
        }
    }
    char c0 = code[0], c1 = code[1], c2 = code[2];
    if (c0 == 'U') return "CAN / NETWORK COMM FAULT";
    if (c0 == 'C') return "CHASSIS / ABS / VSA / EPS";
    if (c0 == 'B') return "BODY / SRS / CABIN FAULT";
    if (c0 == 'P') {
        if (c1 == '0' && c2 == '3') return "IGNITION / MISFIRE FAULT";
        if (c1 == '0' && c2 == '4') return "EMISSIONS / EVAP / CAT";
        if (c1 == '0' && c2 == '1') return "FUEL / AIR METERING";
        if (c1 == '0' && c2 == '2') return "FUEL / INJECTOR SYSTEM";
        if (c1 == '0' && c2 == '7') return "TRANSMISSION SYSTEM";
        if (c1 == '0' && c2 == 'A') return "HYBRID / HV PROPULSION";
        if (c1 == '1')              return "OEM POWERTRAIN FAULT";
        return "POWERTRAIN FAULT";
    }
    return "DIAGNOSTIC FAULT CODE";
}

static void update_dtc_view(const dtc_state_t *dtcs) {
    uint32_t key = ((uint32_t)dtcs->has_mil) | ((uint32_t)dtcs->mil_on << 1)
                 | ((uint32_t)dtcs->scanning << 2) | ((uint32_t)dtcs->confirm_erase << 3)
                 | ((uint32_t)dtcs->erase_done_flag << 4) | ((uint32_t)dtcs->has_scanned << 5)
                 | ((uint32_t)dtcs->stored_cnt << 6)
                 | ((uint32_t)dtcs->pending_cnt << 11) | ((uint32_t)dtcs->uds_cnt << 16)
                 | ((uint32_t)dtcs->modules_found << 21) | ((uint32_t)dtcs->scroll_top << 26);
    if (key == g_c_dtc) return;
    g_c_dtc = key;

    /* Summary bar */
    lcd_fill_rect(12, 44, 296, 34, COL_CARD);
    const char *mstr = dtcs->scanning ? "SCANNING"
                     : (dtcs->confirm_erase ? "CONFIRM!"
                     : (!dtcs->has_mil && dtcs->modules_found == 0 ? "MIL: --"
                     : (dtcs->mil_on ? "MIL: ON" : "MIL: OFF")));
    uint16_t mcol = dtcs->scanning ? COL_CYAN
                  : (dtcs->confirm_erase ? COL_RED
                  : (!dtcs->has_mil && dtcs->modules_found == 0 ? COL_MUTED
                  : (dtcs->mil_on ? COL_RED : COL_GREEN)));
    lcd_draw_str(16, 54, mstr, mcol, COL_CARD, 2);

    char cbuf[16];
    lcd_draw_str(132, 48, "OBD:", COL_MUTED, COL_CARD, 1);
    fmt_u32_dec(dtcs->stored_cnt, cbuf, 1);
    lcd_draw_str(158, 48, cbuf, dtcs->stored_cnt ? COL_RED : COL_GREEN, COL_CARD, 1);

    lcd_draw_str(186, 48, "PND:", COL_MUTED, COL_CARD, 1);
    fmt_u32_dec(dtcs->pending_cnt, cbuf, 1);
    lcd_draw_str(212, 48, cbuf, dtcs->pending_cnt ? COL_AMBER : COL_GREEN, COL_CARD, 1);

    lcd_draw_str(242, 48, "UDS:", COL_MUTED, COL_CARD, 1);
    fmt_u32_dec(dtcs->uds_cnt, cbuf, 1);
    lcd_draw_str(268, 48, cbuf, dtcs->uds_cnt ? COL_RED : COL_GREEN, COL_CARD, 1);

    lcd_draw_str(132, 64, "ECUS:", COL_MUTED, COL_CARD, 1);
    fmt_u32_dec(dtcs->modules_found, cbuf, 1);
    lcd_draw_str(164, 64, cbuf, dtcs->modules_found ? COL_CYAN : COL_MUTED, COL_CARD, 1);

    lcd_draw_str(206, 64, "PRM:", COL_MUTED, COL_CARD, 1);
    fmt_u32_dec(dtcs->perm_cnt, cbuf, 1);
    lcd_draw_str(232, 64, cbuf, dtcs->perm_cnt ? COL_AMBER : COL_MUTED, COL_CARD, 1);

    /* Body: 2-step hardware ERASE confirmation overlay, scanning, clear, or scrollable DTCs */
    lcd_fill_rect(12, 92, 296, 106, COL_CARD);
    if (dtcs->confirm_erase) {
        lcd_draw_box(16, 94, 288, 102, COL_HEADER, COL_RED);
        lcd_draw_centered(160, 104, "CLEAR ALL DTCS?", COL_RED, COL_HEADER, 2);
        lcd_draw_centered(160, 128, "IGNITION ON / ENGINE OFF", COL_AMBER, COL_HEADER, 1);
        lcd_draw_centered(160, 148, "PRESS ENTER TO CONFIRM", COL_WHITE, COL_HEADER, 1);
        lcd_draw_centered(160, 166, "ANY OTHER KEY TO CANCEL", COL_GREEN, COL_HEADER, 1);
        lcd_draw_centered(160, 182, "AUTO-CANCEL IN 6 SEC", COL_MUTED, COL_HEADER, 1);
    } else if (dtcs->scanning) {
        lcd_draw_centered(160, 126, "ALL-SYSTEM SCAN...", COL_CYAN, COL_CARD, 2);
        lcd_draw_centered(160, 156, "OBD 03/07/0A + UDS 19 ALL MODS", COL_MUTED, COL_CARD, 1);
    } else if (dtcs->erase_done_flag) {
        lcd_draw_centered(160, 124, "DTCS CLEARED", COL_GREEN, COL_CARD, 2);
        lcd_draw_centered(160, 154, "MODE 04 + UDS 14 SENT", COL_MUTED, COL_CARD, 1);
    } else if (!dtcs->has_mil && dtcs->modules_found == 0 && dtcs->total_listed == 0) {
        if (dtcs->has_scanned) {
            lcd_draw_centered(160, 114, "NO CAR / 0 ECUS", COL_AMBER, COL_CARD, 2);
            lcd_draw_centered(160, 144, "IGNITION ON & PRESS ENTER", COL_WHITE, COL_CARD, 1);
            lcd_draw_centered(160, 166, "UP/DN:PAGE   M:TOOLS MENU", COL_MUTED, COL_CARD, 1);
        } else {
            lcd_draw_centered(160, 114, "READY TO SCAN", COL_AMBER, COL_CARD, 2);
            lcd_draw_centered(160, 144, "PLUG IN CAR & PRESS ENTER", COL_WHITE, COL_CARD, 1);
            lcd_draw_centered(160, 166, "UP/DN:PAGE   M:TOOLS MENU", COL_MUTED, COL_CARD, 1);
        }
    } else if (dtcs->total_listed == 0) {
        lcd_draw_centered(160, 120, "ALL CLEAR", COL_GREEN, COL_CARD, 3);
        lcd_draw_centered(160, 158, "0 OBD + 0 UDS MODULE FAULTS", COL_MUTED, COL_CARD, 1);
    } else {
        /* Show 4 rich 2-line rows: Big DTC code + on-device Honda/SAE description + ECU & status */
        for (uint8_t row = 0; row < 4U; row++) {
            uint8_t idx = (uint8_t)(dtcs->scroll_top + row);
            if (idx >= dtcs->total_listed) break;
            uint16_t y = (uint16_t)(95U + row * 25U);
            if (row > 0U) lcd_fill_rect(14, (uint16_t)(y - 2U), 292, 1, COL_BORDER);
            const dtc_entry_t *e = &dtcs->list[idx];
            uint16_t col = (e->kind == 3 || e->kind == 19) ? COL_RED : COL_AMBER;
            lcd_draw_str(16, (uint16_t)(y + 3U), e->code, col, COL_CARD, 2);

            uint16_t dx = (str_len_u16(e->code) > 5U) ? 118U : 86U;
            lcd_draw_str(dx, (uint16_t)(y + 1U), dtc_describe_short(e->code), COL_WHITE, COL_CARD, 1);

            char meta[24];
            meta[0] = 'E'; meta[1] = 'C'; meta[2] = 'U'; meta[3] = ':';
            fmt_u32_hex(e->ecu_tag, &meta[4], 2);
            meta[6] = '\0';
            lcd_draw_str(dx, (uint16_t)(y + 12U), meta, COL_CYAN, COL_CARD, 1);

            const char *ktag = (e->kind == 3) ? "STORED"
                             : (e->kind == 7 ? "PENDING"
                             : (e->kind == 10 ? "PERMANENT"
                             : (e->kind == 19 ? "UDS CONF" : "UDS PEND")));
            lcd_draw_str((uint16_t)(dx + 48U), (uint16_t)(y + 12U), ktag, col, COL_CARD, 1);

            if (row == 0U && dtcs->total_listed > 4U) {
                char pg[10];
                fmt_u32_dec((uint32_t)(dtcs->scroll_top + 1U), pg, 1);
                uint16_t pn = str_len_u16(pg);
                pg[pn++] = '/';
                fmt_u32_dec(dtcs->total_listed, &pg[pn], 1);
                lcd_draw_str(276, (uint16_t)(y + 12U), pg, COL_MUTED, COL_CARD, 1);
            }
        }
    }
}

static void update_wireless_view(const esp32_status_t *esp) {
    uint32_t key = ((uint32_t)esp->state) | ((uint32_t)esp->wifi_ok << 3)
                 | ((uint32_t)esp->ble_ok << 4)
                 | ((uint32_t)(esp->tcp_client_id + 1) << 5)
                 | ((uint32_t)(esp->ble_conn_id + 1) << 8)
                 | ((esp->rx_cmds & 0xFFFFUL) << 11);
    if (key == g_c_wifi) return;
    g_c_wifi = key;

    lcd_fill_rect(14, 168, 290, 30, COL_CARD);
    const char *st = (esp->state == ESP_READY) ? "ONLINE"
                   : (esp->state == ESP_OFF ? "OFF" : "BOOT..");
    uint16_t scol = (esp->state == ESP_READY) ? COL_GREEN
                  : (esp->state == ESP_OFF ? COL_AMBER : COL_CYAN);
    lcd_draw_str(16, 172, "RADIO:", COL_MUTED, COL_CARD, 1);
    lcd_draw_str(56, 169, st, scol, COL_CARD, 2);

    lcd_draw_str(146, 172, (esp->ble_conn_id >= 0) ? "BLE:CONN" : (esp->ble_ok ? "BLE:ADV" : "BLE:OFF"),
                 (esp->ble_conn_id >= 0) ? COL_GREEN : (esp->ble_ok ? COL_CYAN : COL_MUTED), COL_CARD, 1);
    lcd_draw_str(224, 172, (esp->tcp_client_id >= 0) ? "TCP:CONN" : (esp->wifi_ok ? "TCP:WAIT" : "TCP:OFF"),
                 (esp->tcp_client_id >= 0) ? COL_GREEN : COL_MUTED, COL_CARD, 1);

    char cbuf[16];
    lcd_draw_str(146, 187, "CMDS:", COL_MUTED, COL_CARD, 1);
    fmt_u32_dec(esp->rx_cmds, cbuf, 1);
    lcd_draw_str(182, 187, cbuf, COL_WHITE, COL_CARD, 1);
    lcd_draw_str(224, 187, "TX:", COL_MUTED, COL_CARD, 1);
    fmt_u32_dec(esp->tx_packets, cbuf, 1);
    lcd_draw_str(246, 187, cbuf, COL_CYAN, COL_CARD, 1);
}

static void update_service_view(const service_state_t *svc, uint32_t ms) {
    uint32_t rem_s = (svc->pro_unlocked && svc->pro_expire_ms > ms) ? ((svc->pro_expire_ms - ms) / 1000U) : 0U;
    uint32_t shash = 0;
    for (int i = 0; svc->status_msg[i] && i < 32; i++) shash = shash * 33U + (uint8_t)svc->status_msg[i];
    uint32_t key = (((uint32_t)svc->cursor) | ((uint32_t)(svc->confirm_action + 1) << 4)
                 | ((uint32_t)svc->pro_unlocked << 8) | ((uint32_t)svc->bus_mscan << 9)
                 | ((rem_s / 5U) << 10)) ^ (shash << 16);
    if (key == g_c_svc) return;
    g_c_svc = key;

    lcd_fill_rect(12, 44, 296, 154, COL_CARD);

    if (svc->confirm_action >= 0) {
        static const char *WTITLE[6] = {
            "CLEAR ALL DTCS?",
            "SOFT RESET ECUS?",
            "EXT DIAG SESSION?",
            "READ ECU INFO?",
            "UNLOCK PRO WRITE?",
            "SWITCH CAN BUS?"
        };
        static const char *WLINE1[6] = {
            "SENDS MODE 04 + UDS 14 FF FF FF",
            "SENDS UDS 11 03 - PARKED ONLY!",
            "SENDS UDS 10 03 + 3E TESTER",
            "READ-ONLY UDS 0x22 DID SCAN",
            "ALLOWS UDS 2E/2F/31 + RAW TX!",
            "MUXES U6 PINS 6/14 <-> 3/11"
        };
        static const char *WLINE2[6] = {
            "WIPES MIL & READINESS MONITORS",
            "MAY BLINK DASH / REBOOT MODULES",
            "OPENS EXTENDED SERVICE SESSION",
            "SAFE READ-ONLY MODULE INFO",
            "PARKED ONLY! AUTO-LOCKS IN 5M",
            "MS-CAN USES 125K (FORD/MAZDA)"
        };
        int a = svc->confirm_action;
        if (a > 5) a = 0;
        lcd_draw_box(16, 48, 288, 146, COL_HEADER, COL_RED);
        lcd_draw_centered(160, 58, "WARNING - CONFIRM", COL_AMBER, COL_HEADER, 1);
        lcd_draw_centered(160, 74, WTITLE[a], COL_RED, COL_HEADER, 2);
        lcd_draw_centered(160, 102, WLINE1[a], COL_WHITE, COL_HEADER, 1);
        lcd_draw_centered(160, 118, WLINE2[a], COL_AMBER, COL_HEADER, 1);
        lcd_draw_centered(160, 144, "ENTER = EXECUTE", COL_RED, COL_HEADER, 2);
        lcd_draw_centered(160, 174, "ANY OTHER BUTTON = CANCEL", COL_GREEN, COL_HEADER, 1);
        return;
    }

    static const char *ITEMS[6] = {
        "1. CLEAR ALL DTCS (04 + UDS 14)",
        "2. ECU SOFT RESET (UDS 11 03)",
        "3. EXTENDED SESSION (UDS 10 03)",
        "4. READ ECU INFO (UDS 22 RO)",
        "5. PRO WRITE MODE (5M UNLOCK)",
        "6. CAN BUS MUX (HS P6/14)"
    };
    for (uint8_t i = 0; i < 6U; i++) {
        uint16_t y = (uint16_t)(48U + i * 21U);
        int sel = (i == svc->cursor);
        uint16_t bg = sel ? COL_SEL_BG : COL_CARD;
        uint16_t fg = sel ? COL_WHITE : COL_MUTED;
        if (sel) lcd_draw_box_thick(14, (uint16_t)(y - 2U), 292, 19, COL_SEL_BG, COL_CYAN);
        const char *label = ITEMS[i];
        if (i == 4 && svc->pro_unlocked) {
            label = "5. PRO WRITE: UNLOCKED (LOCK)";
            fg = sel ? COL_AMBER : COL_RED;
        } else if (i == 5 && svc->bus_mscan) {
            label = "6. CAN BUS MUX (MS P3/11)";
            fg = COL_AMBER;
        }
        lcd_draw_str(20, (uint16_t)(y + 4U), sel ? ">" : " ", COL_WHITE, bg, 1);
        lcd_draw_str(30, (uint16_t)(y + 4U), label, fg, bg, 1);
    }

    /* Bottom status line inside card */
    lcd_fill_rect(14, 176, 292, 20, COL_HEADER);
    if (svc->status_msg[0]) {
        lcd_draw_str(20, 182, svc->status_msg, svc->pro_unlocked ? COL_RED : COL_GREEN, COL_HEADER, 1);
    } else if (svc->pro_unlocked) {
        char pbuf[40] = "PRO WRITE ACTIVE - LOCK IN ";
        fmt_u32_dec(rem_s, &pbuf[27], 1);
        uint16_t pn = str_len_u16(pbuf);
        pbuf[pn++] = 'S'; pbuf[pn] = '\0';
        lcd_draw_str(20, 182, pbuf, COL_RED, COL_HEADER, 1);
    } else {
        lcd_draw_str(20, 182, "SAFE READ-ONLY (PARKED FOR WRITES)", COL_GREEN, COL_HEADER, 1);
    }
}

static void fmt_tenths_s(uint32_t ms, char *buf) {
    uint32_t s = ms / 1000U;
    uint32_t h = (ms % 1000U) / 10U; /* hundredths */
    fmt_u32_dec(s, buf, 1);
    uint16_t n = str_len_u16(buf);
    buf[n++] = '.';
    buf[n++] = (char)('0' + (h / 10U));
    buf[n++] = (char)('0' + (h % 10U));
    buf[n++] = 'S';
    buf[n] = '\0';
}

static void fmt_volts_short(uint16_t mv, char *buf) {
    if (mv == 0) { buf[0] = '-'; buf[1] = '-'; buf[2] = '.'; buf[3] = '-'; buf[4] = 'V'; buf[5] = '\0'; return; }
    uint32_t w = mv / 1000U;
    uint32_t t = ((mv % 1000U) + 50U) / 100U;
    if (t == 10U) { w++; t = 0; }
    fmt_u32_dec(w, buf, 1);
    uint16_t n = str_len_u16(buf);
    buf[n++] = '.'; buf[n++] = (char)('0' + t); buf[n++] = 'V'; buf[n] = '\0';
}

static void fmt_trim_pct(uint8_t raw, char *buf) {
    /* SAE J1979 Fuel Trim: (raw - 128) * 100 / 128 % */
    int32_t val = (((int32_t)raw - 128) * 100) / 128;
    int p = 0;
    if (val > 0) buf[p++] = '+';
    else if (val < 0) { buf[p++] = '-'; val = -val; }
    fmt_u32_dec((uint32_t)val, &buf[p], 1);
    uint16_t n = str_len_u16(buf);
    buf[n++] = '%'; buf[n] = '\0';
}

static void update_graph_view(const obd_live_t *obd, const perf_graph_t *perf, int metric, uint32_t ms) {
    uint32_t live_ms = (perf->run_state == 2) ? (ms - perf->launch_ms) : 0U;
    uint32_t key = (((uint32_t)perf->channel) | ((uint32_t)perf->head << 4)
                 | ((uint32_t)perf->count << 11) | ((uint32_t)perf->run_state << 18)
                 | ((uint32_t)perf->peak_mph << 21) | ((uint32_t)metric << 31))
                 ^ (live_ms / 100U) ^ ((uint32_t)obd->vbus_mv << 3);
    if (key == g_c_graph) return;
    g_c_graph = key;

    static const char *CHNAMES[6] = {
        "LIVE: SPEED (MPH)", "LIVE: ENGINE RPM", "LIVE: HV BATTERY SOC",
        "LIVE: 12V BUS VOLTS", "LIVE: THROTTLE (%)", "LIVE: COOLANT (F)"
    };
    uint8_t ch = (perf->channel < 6U) ? perf->channel : 0U;
    const char *ch_title = CHNAMES[ch];
    if (metric && ch == 0U) ch_title = "LIVE: SPEED (KM/H)";
    else if (metric && ch == 5U) ch_title = "LIVE: COOLANT (C)";
    char vbuf[16];
    vbuf[0] = '-'; vbuf[1] = '-'; vbuf[2] = '\0';
    uint16_t gcol = COL_GREEN;

    if (ch == 0 && obd->has_speed) {
        uint32_t spd = metric ? (uint32_t)obd->speed_kph : (((uint32_t)obd->speed_kph * 621U + 500U) / 1000U);
        fmt_u32_dec(spd, vbuf, 1); gcol = COL_CYAN;
    } else if (ch == 1 && obd->has_rpm) {
        fmt_u32_dec(obd->rpm, vbuf, 1); gcol = COL_AMBER;
    } else if (ch == 2 && obd->has_soc) {
        uint32_t pct = ((uint32_t)obd->soc_raw * 100U + 127U) / 255U;
        fmt_u32_dec(pct, vbuf, 1); uint16_t n = str_len_u16(vbuf); vbuf[n++] = '%'; vbuf[n] = '\0';
        gcol = COL_GREEN;
    } else if (ch == 3 && obd->has_vbus) {
        fmt_volts_short(obd->vbus_mv, vbuf); gcol = COL_CYAN;
    } else if (ch == 4 && obd->has_throttle) {
        uint32_t pct = ((uint32_t)obd->throttle_raw * 100U + 127U) / 255U;
        fmt_u32_dec(pct, vbuf, 1); uint16_t n = str_len_u16(vbuf); vbuf[n++] = '%'; vbuf[n] = '\0';
        gcol = COL_AMBER;
    } else if (ch == 5 && obd->has_coolant) {
        int tv = metric ? (int)obd->coolant_c : (((int)obd->coolant_c * 9) / 5 + 32);
        int p = 0; if (tv < 0) { vbuf[p++] = '-'; tv = -tv; }
        fmt_u32_dec((uint32_t)tv, &vbuf[p], 1); uint16_t n = str_len_u16(vbuf);
        vbuf[n++] = metric ? 'C' : 'F'; vbuf[n] = '\0';
        gcol = COL_RED;
    }

    /* Top header line inside graph card */
    lcd_fill_rect(12, 44, 296, 18, COL_CARD);
    lcd_draw_str(16, 48, ch_title, COL_MUTED, COL_CARD, 1);
    lcd_draw_str(222, 45, vbuf, gcol, COL_CARD, 2);

    /* 280 x 70 live oscilloscope sparkline plot (70 samples x 4px wide) */
    const uint16_t gx = 20, gy = 66, gw = 280, gh = 70;
    lcd_fill_rect(gx, gy, gw, gh, COL_BG);
    lcd_fill_rect(gx, (uint16_t)(gy + gh / 2U), gw, 1, COL_BAR_BG); /* 50% grid line */
    uint8_t n = perf->count;
    if (n > GRAPH_SAMPLES) n = GRAPH_SAMPLES;
    for (uint8_t i = 0; i < n; i++) {
        uint8_t idx = (uint8_t)((perf->head + GRAPH_SAMPLES - n + i) % GRAPH_SAMPLES);
        uint8_t pct = perf->samples[idx];
        if (pct > 100U) pct = 100U;
        uint16_t bh = (uint16_t)((pct * (gh - 4U)) / 100U);
        if (bh < 2U) bh = 2U;
        uint16_t x = (uint16_t)(gx + (uint16_t)(GRAPH_SAMPLES - n + i) * 4U);
        uint16_t y = (uint16_t)(gy + gh - bh);
        lcd_fill_rect(x, y, 3, bh, COL_GREEN_DIM);
        lcd_fill_rect(x, y, 3, 2, gcol);
    }

    /* Bottom-left card: 0-30 / 0-60 MPH Performance Timer */
    lcd_fill_rect(12, 152, 188, 46, COL_CARD);
    const char *rst = (perf->run_state == 1) ? "ARMED - LAUNCH!"
                    : (perf->run_state == 2 ? "TIMING..."
                    : (perf->run_state == 3 ? "RUN COMPLETE" : "0-60 PERF TIMER"));
    uint16_t rcol = (perf->run_state == 1) ? COL_GREEN
                  : (perf->run_state == 2 ? COL_AMBER
                  : (perf->run_state == 3 ? COL_CYAN : COL_MUTED));
    lcd_draw_str(16, 154, rst, rcol, COL_CARD, 1);

    char t30[10], t60[10];
    if (perf->t0_30_ms > 0) fmt_tenths_s(perf->t0_30_ms, t30);
    else { t30[0]='-'; t30[1]='-'; t30[2]='.'; t30[3]='-'; t30[4]='-'; t30[5]='S'; t30[6]='\0'; }
    if (perf->t0_60_ms > 0) fmt_tenths_s(perf->t0_60_ms, t60);
    else if (perf->run_state == 2) fmt_tenths_s(live_ms, t60);
    else { t60[0]='-'; t60[1]='-'; t60[2]='.'; t60[3]='-'; t60[4]='-'; t60[5]='S'; t60[6]='\0'; }

    lcd_draw_str(16, 168, "0-30:", COL_MUTED, COL_CARD, 1);
    lcd_draw_str(50, 168, t30, COL_WHITE, COL_CARD, 1);
    lcd_draw_str(108, 168, "0-60:", COL_MUTED, COL_CARD, 1);
    lcd_draw_str(142, 168, t60, COL_CYAN, COL_CARD, 1);

    char pk[24];
    pk[0] = 'P'; pk[1] = 'K'; pk[2] = ':'; pk[3] = '\0';
    uint32_t pk_val = metric ? (((uint32_t)perf->peak_mph * 1609U + 500U) / 1000U) : (uint32_t)perf->peak_mph;
    fmt_u32_dec(pk_val, &pk[3], 1);
    lcd_draw_str(16, 184, pk, COL_WHITE, COL_CARD, 1);
    lcd_draw_str(62, 184, metric ? "KPH" : "MPH", COL_MUTED, COL_CARD, 1);
    if (perf->best_0_60_ms > 0) {
        char bs[12]; fmt_tenths_s(perf->best_0_60_ms, bs);
        lcd_draw_str(96, 184, "BEST:", COL_MUTED, COL_CARD, 1);
        lcd_draw_str(130, 184, bs, COL_GREEN, COL_CARD, 1);
    }

    /* Bottom-right card: 12V Battery & Charging Health */
    lcd_fill_rect(214, 152, 94, 46, COL_CARD);
    const char *hst = !obd->has_vbus ? "12V WAIT"
                    : (obd->vbus_min_mv > 0 && obd->vbus_min_mv < 10500U ? "WEAK BAT"
                    : (obd->vbus_max_mv >= 13400U ? "CHG GOOD" : "BAT GOOD"));
    uint16_t hcol = !obd->has_vbus ? COL_MUTED
                  : (obd->vbus_min_mv > 0 && obd->vbus_min_mv < 10500U ? COL_RED : COL_GREEN);
    lcd_draw_str(218, 154, hst, hcol, COL_CARD, 1);

    char vmin[12], vmax[12];
    fmt_volts_short(obd->vbus_min_mv, vmin);
    fmt_volts_short(obd->vbus_max_mv, vmax);
    lcd_draw_str(218, 168, "MIN:", COL_MUTED, COL_CARD, 1);
    lcd_draw_str(246, 168, vmin, COL_WHITE, COL_CARD, 1);
    lcd_draw_str(218, 184, "MAX:", COL_MUTED, COL_CARD, 1);
    lcd_draw_str(246, 184, vmax, COL_CYAN, COL_CARD, 1);
}

static void draw_im_pill(uint16_t x, uint16_t y, const char *name, int avail, int inc) {
    uint16_t bg = !avail ? COL_HEADER : (inc ? COL_HEADER : COL_GREEN_DIM);
    uint16_t bd = !avail ? COL_BORDER : (inc ? COL_AMBER : COL_GREEN);
    uint16_t fg = !avail ? COL_MUTED  : (inc ? COL_AMBER : COL_GREEN);
    const char *st = !avail ? "N/A" : (inc ? "INC" : "RDY");
    lcd_draw_box(x, y, 68, 28, bg, bd);
    lcd_draw_centered((uint16_t)(x + 34U), (uint16_t)(y + 4U), name, COL_WHITE, bg, 1);
    lcd_draw_centered((uint16_t)(x + 34U), (uint16_t)(y + 16U), st, fg, bg, 1);
}

static void update_readiness_view(const obd_live_t *obd, const dtc_state_t *dtcs, int metric) {
    uint32_t key = (((uint32_t)obd->has_readiness) | ((uint32_t)obd->im_b << 1)
                 | ((uint32_t)obd->im_c << 9) | ((uint32_t)obd->im_d << 17))
                 ^ ((uint32_t)obd->load_raw << 2) ^ ((uint32_t)obd->stft_raw << 10)
                 ^ ((uint32_t)obd->ltft_raw << 18) ^ ((uint32_t)(obd->iat_c + 100) << 5)
                 ^ ((uint32_t)dtcs->mil_on << 29) ^ ((uint32_t)metric << 30);
    if (key == g_c_rdy) return;
    g_c_rdy = key;

    /* Top Card: I/M Emissions Readiness 4x2 Grid */
    lcd_fill_rect(12, 44, 296, 88, COL_CARD);
    uint8_t b = obd->im_b, c = obd->im_c, d = obd->im_d;
    int av[8] = {
        obd->has_readiness && ((b >> 0) & 1), obd->has_readiness && ((b >> 1) & 1),
        obd->has_readiness && ((b >> 2) & 1), obd->has_readiness && ((c >> 0) & 1),
        obd->has_readiness && ((c >> 2) & 1), obd->has_readiness && ((c >> 5) & 1),
        obd->has_readiness && ((c >> 6) & 1), obd->has_readiness && ((c >> 7) & 1)
    };
    int inc[8] = {
        (b >> 4) & 1, (b >> 5) & 1, (b >> 6) & 1, (d >> 0) & 1,
        (d >> 2) & 1, (d >> 5) & 1, (d >> 6) & 1, (d >> 7) & 1
    };
    static const char *MNAMES[8] = { "MISFIRE", "FUEL", "COMP", "CATALYST", "EVAP", "O2 SNS", "O2 HTR", "EGR/VVT" };
    int inc_cnt = 0;
    for (int i = 0; i < 8; i++) if (av[i] && inc[i]) inc_cnt++;

    lcd_draw_str(16, 48, "I/M EMISSIONS MONITORS", COL_MUTED, COL_CARD, 1);
    const char *vstr = !obd->has_readiness ? "WAITING..."
                     : (dtcs->mil_on ? "MIL ON (FAIL)"
                     : (inc_cnt == 0 ? "SMOG READY" : "INCOMPLETE"));
    uint16_t vcol = !obd->has_readiness ? COL_MUTED
                  : (dtcs->mil_on ? COL_RED : (inc_cnt == 0 ? COL_GREEN : COL_AMBER));
    lcd_draw_str(210, 48, vstr, vcol, COL_CARD, 1);

    for (int i = 0; i < 8; i++) {
        uint16_t px = (uint16_t)(16U + (uint16_t)(i & 3) * 73U);
        uint16_t py = (uint16_t)(64U + (uint16_t)(i >> 2) * 34U);
        draw_im_pill(px, py, MNAMES[i], av[i], inc[i]);
    }

    /* Bottom Card: Pro Engine Fuel Trims, Load & Intake Temp */
    lcd_fill_rect(12, 146, 296, 52, COL_CARD);
    static const char *PLBL[4] = { "ENG LOAD", "STFT B1", "LTFT B1", "INTAKE" };
    char pval[4][12];
    uint16_t pcol[4] = { COL_CYAN, COL_GREEN, COL_GREEN, COL_WHITE };
    for (int i = 0; i < 4; i++) { pval[i][0] = '-'; pval[i][1] = '-'; pval[i][2] = '\0'; }

    if (obd->has_load) {
        uint32_t pct = ((uint32_t)obd->load_raw * 100U + 127U) / 255U;
        fmt_u32_dec(pct, pval[0], 1); uint16_t n = str_len_u16(pval[0]); pval[0][n++] = '%'; pval[0][n] = '\0';
    }
    if (obd->has_stft) {
        fmt_trim_pct(obd->stft_raw, pval[1]);
        int32_t v = (((int32_t)obd->stft_raw - 128) * 100) / 128;
        if (v < -10 || v > 10) pcol[1] = COL_AMBER;
    }
    if (obd->has_ltft) {
        fmt_trim_pct(obd->ltft_raw, pval[2]);
        int32_t v = (((int32_t)obd->ltft_raw - 128) * 100) / 128;
        if (v < -10 || v > 10) pcol[2] = COL_AMBER;
    }
    if (obd->has_iat) {
        int tv = metric ? (int)obd->iat_c : (((int)obd->iat_c * 9) / 5 + 32);
        int p = 0; if (tv < 0) { pval[3][p++] = '-'; tv = -tv; }
        fmt_u32_dec((uint32_t)tv, &pval[3][p], 1); uint16_t n = str_len_u16(pval[3]);
        pval[3][n++] = metric ? 'C' : 'F'; pval[3][n] = '\0';
    }

    for (int i = 0; i < 4; i++) {
        uint16_t cx = (uint16_t)(48U + (uint16_t)i * 74U);
        lcd_draw_centered(cx, 152, PLBL[i], COL_MUTED, COL_CARD, 1);
        lcd_draw_centered(cx, 170, pval[i], pcol[i], COL_CARD, 2);
    }
}

static void update_menu_view(const dtc_state_t *dtcs, const esp32_status_t *esp,
                             const service_state_t *svc, const ui_nav_t *nav) {
    bb_stats_t bbs;
    bb_get_stats(&bbs);
    uint32_t key = ((uint32_t)nav->menu_cursor)
                 | ((uint32_t)(esp->ble_conn_id >= 0 || esp->tcp_client_id >= 0) << 4)
                 | ((uint32_t)(esp->state == ESP_READY) << 5)
                 | ((uint32_t)svc->pro_unlocked << 6)
                 | ((uint32_t)nav->bb_recording << 7)
                 | ((uint32_t)(dtcs->stored_cnt & 0xFU) << 8)
                 | ((bbs.count & 0xFFFFUL) << 12);
    if (key == g_c_menu) return;
    g_c_menu = key;

    static const char *TNAME[8] = {
        "1. CLUSTER",   "2. GRAPH/0-60",
        "3. ALL DTCS",  "4. SMOG READY",
        "5. CAN MON",   "6. WIRELESS",
        "7. BLACK-BOX", "8. PRO SERVICE"
    };
    static const char *TSUB[8] = {
        "6 LIVE GAUGES",   "SCOPE & TIMER",
        "OBD + UDS 19",    "I/M + TRIMS",
        "RAW BUS / U6",    "BLE + WIFI",
        "896KB RECORDER",  "BI-DIR TOOLS"
    };

    for (uint8_t i = 0; i < 8U; i++) {
        uint16_t col = (uint16_t)(i & 1U);
        uint16_t row = (uint16_t)(i >> 1);
        uint16_t x = (uint16_t)(8U + col * 154U);
        uint16_t y = (uint16_t)(40U + row * 41U);
        int sel = (i == nav->menu_cursor);
        uint16_t bg = sel ? COL_SEL_BG : COL_CARD;
        if (sel) {
            lcd_draw_box_thick(x, y, 150, 36, COL_SEL_BG, COL_CYAN);
            lcd_draw_str((uint16_t)(x + 6U), (uint16_t)(y + 6U), ">", COL_GREEN, bg, 1);
            lcd_draw_str((uint16_t)(x + 15U), (uint16_t)(y + 6U), TNAME[i], COL_WHITE, bg, 1);
        } else {
            lcd_draw_box(x, y, 150, 36, COL_CARD, COL_BORDER);
            lcd_draw_str((uint16_t)(x + 8U), (uint16_t)(y + 6U), TNAME[i], COL_CYAN, bg, 1);
        }

        const char *sub = TSUB[i];
        uint16_t scol = sel ? COL_WHITE : COL_MUTED;
        if (i == 2 && dtcs->stored_cnt > 0) {
            sub = "FAULTS FOUND!";
            scol = COL_RED;
        } else if (i == 5) {
            if (esp->ble_conn_id >= 0) { sub = "BLE CONNECTED"; scol = COL_GREEN; }
            else if (esp->tcp_client_id >= 0) { sub = "WIFI CONNECTED"; scol = COL_GREEN; }
            else if (esp->state == ESP_READY) { sub = "BLE+WIFI READY"; scol = COL_GREEN; }
            else { sub = "RADIO OFF"; scol = COL_AMBER; }
        } else if (i == 6) {
            if (nav->bb_recording) { sub = "REC ACTIVE"; scol = COL_RED; }
            else if (bbs.count > 0) { sub = "LOGS STORED"; scol = COL_GREEN; }
        } else if (i == 7 && svc->pro_unlocked) {
            sub = "PRO UNLOCKED!";
            scol = COL_RED;
        }
        lcd_draw_str((uint16_t)(x + (sel ? 15U : 8U)), (uint16_t)(y + 20U), sub, scol, bg, 1);
    }
}

static void update_blackbox_view(const ui_nav_t *nav) {
    bb_stats_t bbs;
    bb_get_stats(&bbs);
    uint32_t key = (bbs.count & 0xFFFFFUL)
                 | ((uint32_t)nav->bb_recording << 20)
                 | ((uint32_t)nav->bb_confirm_clear << 21)
                 | ((uint32_t)nav->bb_cleared_flag << 22);
    if (key == g_c_bb) return;
    g_c_bb = key;

    lcd_fill_rect(12, 44, 296, 154, COL_CARD);

    if (nav->bb_confirm_clear) {
        lcd_draw_box(18, 56, 284, 130, COL_HEADER, COL_RED);
        lcd_draw_centered(160, 70, "WIPE BLACK-BOX LOGS?", COL_RED, COL_HEADER, 2);
        lcd_draw_centered(160, 102, "ERASES ALL 896 KB BANK-2 RECORDS", COL_AMBER, COL_HEADER, 1);
        lcd_draw_centered(160, 128, "ENTER = WIPE ALL", COL_RED, COL_HEADER, 2);
        lcd_draw_centered(160, 162, "ANY OTHER BUTTON = CANCEL", COL_GREEN, COL_HEADER, 1);
        return;
    }

    lcd_draw_str(18, 50, "STANDALONE BANK-2 FLASH RECORDER", COL_MUTED, COL_CARD, 1);
    if (nav->bb_recording) {
        lcd_draw_str(18, 68, "REC ACTIVE (1 HZ)", COL_RED, COL_CARD, 2);
    } else if (nav->bb_cleared_flag) {
        lcd_draw_str(18, 68, "LOG CLEARED", COL_GREEN, COL_CARD, 2);
    } else {
        lcd_draw_str(18, 68, "STANDBY (AUTO ON CAR)", COL_CYAN, COL_CARD, 2);
    }

    char num[16];
    uint32_t pct = (bbs.max_records > 0U) ? ((bbs.count * 100U) / bbs.max_records) : 0U;
    if (bbs.count > 0U && pct == 0U) pct = 1U;
    lcd_draw_bar(18, 96, 284, 12, pct, nav->bb_recording ? COL_RED : COL_GREEN);

    lcd_draw_str(18, 118, "RECORDS:", COL_MUTED, COL_CARD, 1);
    fmt_u32_dec(bbs.count, num, 1);
    lcd_draw_str(74, 118, num, COL_WHITE, COL_CARD, 1);
    lcd_draw_str(132, 118, "/ 57344 MAX", COL_MUTED, COL_CARD, 1);

    /* Duration logged (1 record = 1 sec) */
    uint32_t hrs = bbs.count / 3600U;
    uint32_t mins = (bbs.count % 3600U) / 60U;
    uint32_t secs = bbs.count % 60U;
    char tbuf[16];
    fmt_u32_dec(hrs, tbuf, 2); tbuf[2] = ':';
    fmt_u32_dec(mins, &tbuf[3], 2); tbuf[5] = ':';
    fmt_u32_dec(secs, &tbuf[6], 2); tbuf[8] = '\0';
    lcd_draw_str(18, 138, "LOGGED:", COL_MUTED, COL_CARD, 1);
    lcd_draw_str(74, 138, tbuf, COL_GREEN, COL_CARD, 1);
    lcd_draw_str(140, 138, "(CAPACITY ~15.9 HR)", COL_MUTED, COL_CARD, 1);

    lcd_draw_str(18, 158, "STORAGE: 896 KB INTERNAL BANK 2", COL_MUTED, COL_CARD, 1);
    lcd_draw_str(18, 176, "DUMP: innova-bridge can-blackbox", COL_CYAN, COL_CARD, 1);
}

void lcd_update_live(int view, int can_mode, int auto_obd, uint32_t bitrate,
                     uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                     uint32_t esr, int usb_ok, int muted,
                     uint32_t last_id, int last_ext, const uint8_t *last_data, uint8_t last_dlc,
                     const obd_live_t *obd, const dtc_state_t *dtcs,
                     const esp32_status_t *esp, const service_state_t *svc,
                     const perf_graph_t *perf, const ui_nav_t *nav, uint32_t ms) {
    if (svc->pro_unlocked != g_prev_pro) {
        g_prev_pro = svc->pro_unlocked;
        draw_header(view, svc->pro_unlocked);
        g_prev_muted = -1;
        g_prev_hb = 0xFF;
    }

    if (view == 0) {
        update_cluster_view(can_mode, auto_obd, rx_cnt, usb_ok, obd, dtcs, esp, nav->metric_units);
    } else if (view == 1) {
        update_monitor_view(can_mode, auto_obd, bitrate, rx_cnt, tx_cnt, blk_cnt,
                            esr, usb_ok, last_id, last_ext, last_data, last_dlc);
    } else if (view == 2) {
        update_dtc_view(dtcs);
    } else if (view == 3) {
        update_wireless_view(esp);
    } else if (view == 4) {
        update_service_view(svc, ms);
    } else if (view == 5) {
        update_graph_view(obd, perf, nav->metric_units, ms);
    } else if (view == 6) {
        update_readiness_view(obd, dtcs, nav->metric_units);
    } else if (view == 7) {
        update_menu_view(dtcs, esp, svc, nav);
    } else {
        update_blackbox_view(nav);
    }

    int badge_state = (muted ? 1 : 0) | (nav->bb_recording ? 2 : 0);
    if (badge_state != g_prev_muted) {
        g_prev_muted = badge_state;
        lcd_fill_rect(200, 11, 32, 11, COL_HEADER);
        if (nav->bb_recording) lcd_draw_str(202, 13, "REC", COL_RED, COL_HEADER, 1);
        else if (muted)        lcd_draw_str(202, 13, "MUTE", COL_AMBER, COL_HEADER, 1);
    }

    uint8_t hb = (uint8_t)((ms / 500U) & 1U);
    if (hb != g_prev_hb) {
        g_prev_hb = hb;
        lcd_fill_rect((uint16_t)(g_lcd_w - 86), 13, 6, 6,
                      hb ? (svc->pro_unlocked ? COL_RED : (nav->bb_recording ? COL_AMBER : COL_GREEN)) : COL_BORDER);
    }
}
