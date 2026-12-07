#ifndef ODDERON_BLACKBOX_H
#define ODDERON_BLACKBOX_H

#include "usb_cdc.h"

/* 16-byte compact telemetry record (4x 32-bit Flash words) stored in STM32F427 Bank 2
 * Sectors 17..23 (0x08120000..0x081FFFFF = 7 x 128 KB = 896 KB = 57,344 records = ~15.9 hr @ 1 Hz).
 * Never touches Bank 1 (Sector 0 bootloader or Sectors 1..3 application code).
 */
typedef struct __attribute__((packed)) {
    uint8_t  magic;        /* 0x5D = valid record, 0xFF = erased Flash */
    uint8_t  flags;        /* bit0:spd 1:rpm 2:soc 3:fuel 4:cool 5:vbus 6:thr 7:load */
    uint16_t rpm;          /* Engine RPM */
    uint32_t uptime_s;     /* Seconds since boot */
    uint8_t  speed_kph;    /* Vehicle speed (km/h) */
    uint8_t  soc_raw;      /* HV SOC raw (0..255) */
    uint8_t  fuel_raw;     /* Fuel raw (0..255) */
    uint8_t  coolant_raw;  /* Coolant raw (C = raw - 40, range -40..215 C) */
    uint16_t vbus_mv;      /* 12V bus voltage (mV) */
    uint8_t  throttle_raw; /* Throttle raw (0..255) */
    uint8_t  load_raw;     /* Engine load raw (0..255) */
} bb_rec_t;

typedef struct {
    uint32_t capacity_kb;
    uint32_t max_records;
    uint32_t count;
    uint32_t write_addr;
} bb_stats_t;

void bb_init(void);
int  bb_append(const bb_rec_t *rec);
void bb_clear_all(void);
void bb_get_stats(bb_stats_t *out);
void bb_emit_status_json(void);
void bb_dump_jsonl_usb(void);

#endif
