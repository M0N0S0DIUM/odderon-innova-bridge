/* Dual-Bank Internal Flash Black-Box Drive Logger for STM32F427ZIT6 (2 MB).
 * Uses Bank 2 Sectors 17..23 (0x08120000..0x081FFFFF, 7 x 128 KB = 896 KB).
 *
 * RM0090 STM32F427 2 MB Dual-Bank SNB[4:0] mapping:
 *   Sector 17 (0x08120000) -> SNB = 21
 *   Sector 18 (0x08140000) -> SNB = 22
 *   ...
 *   Sector 23 (0x081E0000) -> SNB = 27
 * Dual-bank architecture allows erasing/programming Bank 2 while executing from Bank 1.
 */

#include "blackbox.h"

#define BB_START_ADDR    0x08120000UL
#define BB_END_ADDR      0x08200000UL
#define BB_SECTOR_SIZE   0x00020000UL /* 128 KB */
#define BB_NUM_SECTORS   7U
#define BB_SNB_BASE      21U          /* RM0090 Bank 2 Sector 17 */
#define BB_REC_SIZE      16U
#define BB_MAX_RECORDS   ((BB_END_ADDR - BB_START_ADDR) / BB_REC_SIZE)
#define BB_MAGIC         0x5DU

#define FLASH_KEYR (*(volatile uint32_t *)0x40023C04UL)
#define FLASH_SR   (*(volatile uint32_t *)0x40023C0CUL)
#define FLASH_CR   (*(volatile uint32_t *)0x40023C10UL)

static uint32_t g_bb_write_addr = BB_START_ADDR;
static uint32_t g_bb_count = 0;

static void bb_flash_wait(void) {
    uint32_t t = 50000000U;
    while ((FLASH_SR & (1UL << 16)) && t--) {}
}

static void bb_flash_unlock(void) {
    if (FLASH_CR & (1UL << 31)) {
        FLASH_KEYR = 0x45670123UL;
        FLASH_KEYR = 0xCDEF89ABUL;
    }
    FLASH_SR = 0x000001F2UL; /* Clear any prior error flags */
}

static void bb_flash_lock(void) {
    FLASH_CR |= (1UL << 31);
}

static int bb_erase_sector(uint32_t sec_idx) {
    if (sec_idx >= BB_NUM_SECTORS) return 0;
    uint32_t snb = BB_SNB_BASE + sec_idx;
    bb_flash_wait();
    bb_flash_unlock();
    /* PSIZE=10 (32-bit @ 3.3V), SER=1, SNB=snb */
    FLASH_CR = (2UL << 8) | (snb << 3) | (1UL << 1);
    FLASH_CR |= (1UL << 16); /* STRT */
    bb_flash_wait();
    uint32_t err = FLASH_SR & 0x000000F2UL;
    FLASH_CR = 0;
    bb_flash_lock();
    return (err == 0U);
}

static int bb_program_word(uint32_t addr, uint32_t word) {
    if (addr < BB_START_ADDR || addr >= BB_END_ADDR || (addr & 3U) != 0U) return 0;
    bb_flash_wait();
    bb_flash_unlock();
    FLASH_CR = (2UL << 8) | (1UL << 0); /* PSIZE=32-bit, PG=1 */
    *(volatile uint32_t *)addr = word;
    __asm__ volatile("dsb");
    bb_flash_wait();
    uint32_t err = FLASH_SR & 0x000000F2UL;
    FLASH_CR = 0;
    bb_flash_lock();
    return (err == 0U) && (*(volatile uint32_t *)addr == word);
}

static int bb_slot_is_erased(uint32_t addr) {
    const volatile uint32_t *w = (const volatile uint32_t *)addr;
    return (w[0] == 0xFFFFFFFFUL && w[1] == 0xFFFFFFFFUL
         && w[2] == 0xFFFFFFFFUL && w[3] == 0xFFFFFFFFUL);
}

void bb_init(void) {
    g_bb_count = 0;
    g_bb_write_addr = BB_START_ADDR;
    int found_erased = 0;
    for (uint32_t addr = BB_START_ADDR; addr < BB_END_ADDR; addr += BB_REC_SIZE) {
        uint32_t w0 = *(volatile uint32_t *)addr;
        if (bb_slot_is_erased(addr)) {
            if (!found_erased) {
                g_bb_write_addr = addr;
                found_erased = 1;
            }
        } else if ((w0 & 0xFFU) == BB_MAGIC) {
            g_bb_count++;
        }
    }
}

int bb_append(const bb_rec_t *rec) {
    if (!rec) return 0;
    if (g_bb_write_addr < BB_START_ADDR || g_bb_write_addr >= BB_END_ADDR) {
        g_bb_write_addr = BB_START_ADDR;
    }

    /* Require ALL 4 words erased before writing; otherwise erase target Bank-2 sector */
    if (!bb_slot_is_erased(g_bb_write_addr)) {
        uint32_t sec_idx = (g_bb_write_addr - BB_START_ADDR) / BB_SECTOR_SIZE;
        uint32_t sec_base = BB_START_ADDR + sec_idx * BB_SECTOR_SIZE;
        /* Count valid records being reclaimed from this sector */
        uint32_t reclaimed = 0;
        for (uint32_t a = sec_base; a < sec_base + BB_SECTOR_SIZE; a += BB_REC_SIZE) {
            if ((*(volatile uint32_t *)a & 0xFFU) == BB_MAGIC) reclaimed++;
        }
        if (!bb_erase_sector(sec_idx)) return 0;
        if (g_bb_count >= reclaimed) g_bb_count -= reclaimed;
        else g_bb_count = 0;
        g_bb_write_addr = sec_base;
    }

    /* Atomic commit: write payload words 3, 2, 1 first, then commit word 0 (magic=0x5D) LAST!
     * A power cut before word 0 leaves w0=0xFFFFFFFF so reboot scanning never accepts a torn record. */
    const uint32_t *words = (const uint32_t *)rec;
    for (int i = 3; i >= 0; i--) {
        if (!bb_program_word(g_bb_write_addr + (uint32_t)i * 4U, words[i])) return 0;
    }

    g_bb_write_addr += BB_REC_SIZE;
    if (g_bb_write_addr >= BB_END_ADDR) g_bb_write_addr = BB_START_ADDR;
    g_bb_count++;
    return 1;
}

void bb_clear_all(void) {
    for (uint32_t s = 0; s < BB_NUM_SECTORS; s++) {
        bb_erase_sector(s);
    }
    g_bb_write_addr = BB_START_ADDR;
    g_bb_count = 0;
}

void bb_get_stats(bb_stats_t *out) {
    if (!out) return;
    out->capacity_kb = (BB_END_ADDR - BB_START_ADDR) / 1024U;
    out->max_records = BB_MAX_RECORDS;
    out->count = g_bb_count;
    out->write_addr = g_bb_write_addr;
}

static void bb_putc(char c) {
    uint8_t b = (uint8_t)c;
    usb_cdc_write(&b, 1U);
}

static void put_u32(uint32_t v) {
    char buf[12];
    int n = 0;
    if (v == 0) buf[n++] = '0';
    while (v > 0 && n < 10) { buf[n++] = (char)('0' + (v % 10U)); v /= 10U; }
    while (n > 0) bb_putc(buf[--n]);
}

static void put_i32(int v) {
    if (v < 0) { bb_putc('-'); put_u32((uint32_t)(-v)); }
    else put_u32((uint32_t)v);
}

static void put_hex8(uint32_t v) {
    static const char H[] = "0123456789ABCDEF";
    for (int i = 7; i >= 0; i--) bb_putc(H[(v >> (i * 4)) & 0xFU]);
}

void bb_emit_status_json(void) {
    bb_stats_t st;
    bb_get_stats(&st);
    usb_cdc_puts("{\"capacity_kb\":"); put_u32(st.capacity_kb);
    usb_cdc_puts(",\"max_records\":"); put_u32(st.max_records);
    usb_cdc_puts(",\"records\":"); put_u32(st.count);
    usb_cdc_puts(",\"used_kb\":"); put_u32((st.count * BB_REC_SIZE + 1023U) / 1024U);
    usb_cdc_puts(",\"write_addr\":\"0x"); put_hex8(st.write_addr);
    usb_cdc_puts("\"}\r\n");
}

static void emit_one_rec(const bb_rec_t *r) {
    usb_cdc_puts("{\"t\":"); put_u32(r->uptime_s);
    usb_cdc_puts(",\"f\":"); put_u32(r->flags);
    if (r->flags & 0x01U) { usb_cdc_puts(",\"kph\":"); put_u32(r->speed_kph); }
    if (r->flags & 0x02U) { usb_cdc_puts(",\"rpm\":"); put_u32(r->rpm); }
    if (r->flags & 0x04U) {
        uint32_t p10 = ((uint32_t)r->soc_raw * 1000U + 127U) / 255U;
        usb_cdc_puts(",\"soc\":"); put_u32(p10 / 10U); bb_putc('.'); put_u32(p10 % 10U);
    }
    if (r->flags & 0x08U) {
        uint32_t p10 = ((uint32_t)r->fuel_raw * 1000U + 127U) / 255U;
        usb_cdc_puts(",\"fuel\":"); put_u32(p10 / 10U); bb_putc('.'); put_u32(p10 % 10U);
    }
    if (r->flags & 0x10U) { usb_cdc_puts(",\"cool_c\":"); put_i32((int)r->coolant_raw - 40); }
    if (r->flags & 0x20U) {
        usb_cdc_puts(",\"vbus_mv\":"); put_u32(r->vbus_mv);
    }
    if (r->flags & 0x40U) {
        uint32_t p10 = ((uint32_t)r->throttle_raw * 1000U + 127U) / 255U;
        usb_cdc_puts(",\"thr\":"); put_u32(p10 / 10U); bb_putc('.'); put_u32(p10 % 10U);
    }
    if (r->flags & 0x80U) {
        uint32_t p10 = ((uint32_t)r->load_raw * 1000U + 127U) / 255U;
        usb_cdc_puts(",\"load\":"); put_u32(p10 / 10U); bb_putc('.'); put_u32(p10 % 10U);
    }
    usb_cdc_puts("}\r\n");
}

void bb_dump_jsonl_usb(void) {
    /* Stream in chronological ring order: from current write_addr to end, then start to write_addr */
    uint32_t split = g_bb_write_addr;
    if (split < BB_START_ADDR || split >= BB_END_ADDR) split = BB_START_ADDR;
    for (int pass = 0; pass < 2; pass++) {
        uint32_t a0 = (pass == 0) ? split : BB_START_ADDR;
        uint32_t a1 = (pass == 0) ? BB_END_ADDR : split;
        for (uint32_t addr = a0; addr < a1; addr += BB_REC_SIZE) {
            const bb_rec_t *r = (const bb_rec_t *)addr;
            if (r->magic == BB_MAGIC) {
                emit_one_rec(r);
                usb_cdc_flush();
                /* Keep USB SOF/EP serviced during long dumps */
                for (volatile int k = 0; k < 200; k++) usb_cdc_poll();
            }
        }
    }
    usb_cdc_puts("END_BBDUMP\r\n");
    usb_cdc_flush();
}
