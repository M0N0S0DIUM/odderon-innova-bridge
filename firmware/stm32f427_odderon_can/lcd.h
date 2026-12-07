#ifndef ODDERON_LCD_H
#define ODDERON_LCD_H

#include "usb_cdc.h"

void lcd_hw_init(void);
void lcd_probe_report(void);
void lcd_init_display(void);
void lcd_set_madctl(uint8_t madctl, int invert);
void lcd_draw_dashboard(int can_mode, uint32_t bitrate, uint32_t rx_cnt, uint32_t tx_cnt,
                        uint32_t blk_cnt, uint32_t esr, uint8_t u6_r0b, int usb_ok);
void lcd_update_live(int can_mode, uint32_t bitrate, uint32_t rx_cnt, uint32_t tx_cnt,
                     uint32_t blk_cnt, uint32_t esr, int usb_ok,
                     uint32_t last_id, int last_ext, const uint8_t *last_data, uint8_t last_dlc,
                     uint32_t ms);

#endif
