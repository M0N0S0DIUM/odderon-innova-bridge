#ifndef ODDERON_ESP32_H
#define ODDERON_ESP32_H

#include "usb_cdc.h"

typedef enum {
    ESP_OFF = 0,
    ESP_BOOTING = 1,
    ESP_CONFIG = 2,
    ESP_READY = 3,
} esp_state_t;

typedef enum {
    ESP_CHAN_NONE = 0,
    ESP_CHAN_TCP  = 1,
    ESP_CHAN_BLE  = 2,
} esp_chan_t;

typedef struct {
    esp_state_t state;
    int         wifi_ok;
    int         ble_ok;
    int         tcp_client_id;   /* -1 if none, 0..4 if connected */
    int         ble_conn_id;     /* -1 if none, 0 if BLE central connected */
    uint32_t    rx_cmds;
    uint32_t    tx_packets;
} esp32_status_t;

void esp32_hw_init(void);
void esp32_set_enabled(int on, uint32_t now_ms);
void esp32_poll(uint32_t now_ms);
const esp32_status_t *esp32_get_status(void);

/* Pop a complete incoming command line from either Wi-Fi TCP:35000 or BLE 0xFFE9. */
int esp32_pop_cmd(char *out_buf, int max_len, esp_chan_t *out_chan, int *out_link_id);

/* Send a reply over Wi-Fi TCP (AT+CIPSEND) or BLE 0xFFE4 Notify (AT+BLEGATTSNTFY=id,1,1,len). */
void esp32_send_reply(esp_chan_t chan, int link_id, const char *data, uint32_t len);

#endif
