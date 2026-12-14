#ifndef ODDERON_LCD_H
#define ODDERON_LCD_H

#include "usb_cdc.h"
#include "esp32.h"
#include "blackbox.h"
#include <diagnostic_contract.generated.h>

typedef signed short int16_t;
typedef signed int   int32_t;

#define MAX_STORED_DTCS DIAG_MAX_DTCS

typedef struct {
    char    code[9];   /* "P0301" or "U0100-87" */
    uint8_t kind;      /* 3=Stored, 7=Pending, 10=Perm, 19=UDS Confirmed, 20=UDS Pending */
    uint32_t ecu_key;  /* CAN ID with bit 31 marking 29-bit format */
} dtc_entry_t;

typedef struct {
    int         has_mil;
    int         mil_on;
    uint8_t     mil_dtc_cnt;
    uint8_t     stored_cnt;
    uint8_t     pending_cnt;
    uint8_t     perm_cnt;
    uint8_t     uds_cnt;
    uint8_t     modules_found;
    uint8_t     total_listed;
    uint8_t     dtc_replies;
    uint8_t     coverage_probed;
    uint8_t     scroll_top;
    dtc_entry_t list[MAX_STORED_DTCS];
    int         scanning;
    int         confirm_erase;
    uint32_t    confirm_start_ms;
    int         erase_done_flag;
    int         has_scanned;
    uint32_t    last_scan_ms;
} dtc_state_t;

typedef struct {
    uint8_t  cursor;             /* 0..5 selected service item */
    int      confirm_action;     /* -1 = none, 0..5 = confirming item */
    uint32_t confirm_start_ms;
    int      pro_unlocked;       /* 1 = timed 5-min Pro UDS/Write mode active */
    uint32_t pro_expire_ms;
    int      bus_mscan;          /* 0 = HS-CAN P6/14, 1 = MS-CAN P3/11 */
    char     status_msg[36];     /* Last service action outcome */
} service_state_t;

#define GRAPH_SAMPLES 70

typedef struct {
    uint8_t  channel;           /* 0=SPEED, 1=RPM, 2=HV SOC, 3=12V BUS, 4=THROTTLE, 5=COOLANT */
    uint8_t  samples[GRAPH_SAMPLES]; /* 0..100 normalized plot height */
    uint8_t  head;
    uint8_t  count;
    uint8_t  run_state;         /* 0=IDLE, 1=ARMED, 2=RUNNING, 3=DONE */
    uint32_t launch_ms;
    uint32_t t0_30_ms;
    uint32_t t0_60_ms;
    uint32_t best_0_60_ms;
    uint8_t  peak_mph;
    uint16_t peak_rpm;
} perf_graph_t;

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
    uint16_t vbus_min_mv;
    uint16_t vbus_max_mv;
    int      has_throttle;
    uint8_t  throttle_raw;
    int      has_load;
    uint8_t  load_raw;
    int      has_stft;
    uint8_t  stft_raw;
    int      has_ltft;
    uint8_t  ltft_raw;
    int      has_iat;
    int16_t  iat_c;
    int      has_readiness;
    uint8_t  im_b;
    uint8_t  im_c;
    uint8_t  im_d;
    uint32_t last_obd_ms;
    uint32_t last_speed_ms;
} obd_live_t;

typedef struct {
    uint8_t menu_cursor;      /* 0..7 highlight in View 7 (TOOLS MENU) */
    int     bb_confirm_clear; /* 1 when 2-step Erase Black-Box modal is active */
    uint32_t bb_confirm_ms;
    int     bb_cleared_flag;
    int     bb_recording;     /* 1 when live car is being logged to Bank-2 Flash */
    int     metric_units;     /* 0 = Imperial (MPH/F), 1 = Metric (KPH/C) */
} ui_nav_t;

void lcd_hw_init(void);
void lcd_probe_report(void);
void lcd_init_display(void);
void lcd_set_backlight(int on);
void lcd_set_madctl(uint8_t madctl, int invert);
void lcd_show_banner(const char *title, const char *sub);

/* view: 0=CLUSTER, 1=MONITOR, 2=DTCS, 3=WIRELESS, 4=SERVICE, 5=GRAPH, 6=READINESS, 7=MENU, 8=BLACKBOX */
void lcd_draw_view(int view, int can_mode, int auto_obd, uint32_t bitrate,
                   uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                   uint32_t esr, uint8_t u6_r0b, int usb_ok, int muted,
                   const obd_live_t *obd, const dtc_state_t *dtcs,
                   const esp32_status_t *esp, const service_state_t *svc,
                   const perf_graph_t *perf, const ui_nav_t *nav, uint32_t ms);

void lcd_update_live(int view, int can_mode, int auto_obd, uint32_t bitrate,
                     uint32_t rx_cnt, uint32_t tx_cnt, uint32_t blk_cnt,
                     uint32_t esr, int usb_ok, int muted,
                     uint32_t last_id, int last_ext, const uint8_t *last_data, uint8_t last_dlc,
                     const obd_live_t *obd, const dtc_state_t *dtcs,
                     const esp32_status_t *esp, const service_state_t *svc,
                     const perf_graph_t *perf, const ui_nav_t *nav, uint32_t ms);

#endif
