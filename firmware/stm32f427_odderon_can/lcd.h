#ifndef ODDERON_LCD_H
#define ODDERON_LCD_H

#include "usb_cdc.h"
#include "esp32.h"

typedef signed short int16_t;

#define MAX_STORED_DTCS 12

typedef struct {
    char    code[6];   /* e.g. "P0301" */
    uint8_t kind;      /* 3=Stored, 7=Pending, 10=Permanent */
} dtc_entry_t;

typedef struct {
    int         has_mil;
    int         mil_on;
    uint8_t     mil_dtc_cnt;
    uint8_t     stored_cnt;
    uint8_t     pending_cnt;
    uint8_t     perm_cnt;
    uint8_t     total_listed;
    dtc_entry_t list[MAX_STORED_DTCS];
    int         scanning;
    uint32_t    last_scan_ms;
} dtc_state_t;

typedef struct {
    int      has_speed;
    uint8_t  speed_kph;
    int      has_rpm;
    uint16_t rpm;
    int      has_soc;
    uint8_t  soc_raw;
    int      has_fuel;
    uint8_t  fuel_raw;
    int      has_coolant;
    int16_t  coolant_c;
    int      has_vbus;
    uint16_t vbus_mv;
    int      has_throttle;
    uint8_t  throttle_raw;
    uint32_t last_obd_ms;
} obd_live_t;

void lcd_hw_init(void);
void lcd_probe_report(void);
void lcd_init_display(void);
void lcd_set_madctl(uint8_t madctl, int invert);
void lcd_show_banner(const char *title, const char *sub);

/* view: 0 = CLUSTER, 1 = MONITOR, 2 = DTCS, 3 = WIRELESS */
void lcd_draw_view(int view, int can_mode, int auto_obd, uint32_t bitrate,
                   uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                   uint32_t esr, uint8_t u6_r0b, int usb_ok, int muted,
                   const obd_live_t *obd, const dtc_state_t *dtcs,
                   const esp32_status_t *esp);

void lcd_update_live(int view, int can_mode, int auto_obd, uint32_t bitrate,
                     uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                     uint32_t esr, int usb_ok, int muted,
                     uint32_t last_id, int last_ext, const uint8_t *last_data, uint8_t last_dlc,
                     const obd_live_t *obd, const dtc_state_t *dtcs,
                     const esp32_status_t *esp, uint32_t ms);

#endif
