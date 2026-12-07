#ifndef ODDERON_LCD_H
#define ODDERON_LCD_H

#include "usb_cdc.h"

typedef signed short int16_t;

typedef struct {
    int      has_speed;
    uint8_t  speed_kph;
    int      has_rpm;
    uint16_t rpm;
    int      has_soc;
    uint8_t  soc_raw;       /* 0..255 -> % = raw * 100 / 255 */
    int      has_fuel;
    uint8_t  fuel_raw;      /* 0..255 -> % = raw * 100 / 255 */
    int      has_coolant;
    int16_t  coolant_c;     /* A - 40 */
    int      has_vbus;
    uint16_t vbus_mv;       /* (A*256 + B) mV */
    int      has_throttle;
    uint8_t  throttle_raw;  /* 0..255 */
    uint32_t last_obd_ms;
    uint8_t  ecu_count;
} obd_live_t;

void lcd_hw_init(void);
void lcd_probe_report(void);
void lcd_init_display(void);
void lcd_set_madctl(uint8_t madctl, int invert);

/* view: 0 = Odderon Hybrid Gauge Cluster, 1 = CAN/SLCAN Engineering Monitor */
void lcd_draw_view(int view, int can_mode, int auto_obd, uint32_t bitrate,
                   uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                   uint32_t esr, uint8_t u6_r0b, int usb_ok,
                   const obd_live_t *obd);

void lcd_update_live(int view, int can_mode, int auto_obd, uint32_t bitrate,
                     uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                     uint32_t esr, int usb_ok,
                     uint32_t last_id, int last_ext, const uint8_t *last_data, uint8_t last_dlc,
                     const obd_live_t *obd, uint32_t ms);

#endif
