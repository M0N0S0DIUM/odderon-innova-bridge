/* Non-blocking ESP32-WROOM-32D (ESP-AT v1.1.3) Dual Wireless Bridge:
 *   1. Standard Wi-Fi ELM327/SLCAN AP: SSID "Odderon-5310" (WPA2 "odderon5310"), TCP 192.168.4.1:35000
 *   2. Standard BLE ELM327 GATT:       Name "Odderon5310", Service 0xFFE0 (0xFFE4 Notify, 0xFFE9 Write)
 *
 * Wired over STM32F427 USART6 (PG14 TX, PG9 RX @ 115200 baud) and PG2 (ESP32_EN).
 */

#include "esp32.h"

#define RCC_AHB1ENR (*(volatile uint32_t *)0x40023830UL)
#define RCC_APB2ENR (*(volatile uint32_t *)0x40023844UL)

typedef struct {
    volatile uint32_t MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2];
} ESP_GPIO_t;

#define GPIOG_E ((ESP_GPIO_t *)0x40021800UL)

#define USART6_BASE 0x40011400UL
#define USART6_SR   (*(volatile uint32_t *)(USART6_BASE + 0x00))
#define USART6_DR   (*(volatile uint32_t *)(USART6_BASE + 0x04))
#define USART6_BRR  (*(volatile uint32_t *)(USART6_BASE + 0x08))
#define USART6_CR1  (*(volatile uint32_t *)(USART6_BASE + 0x0C))

static esp32_status_t g_esp;
static uint8_t  g_cfg_step = 0;
static uint32_t g_step_ms = 0;

static char     g_rx_line[192];
static int      g_rx_len = 0;

/* Incoming +IPD (Wi-Fi TCP) payload capture */
static int      g_ipd_active = 0;
static int      g_ipd_link = -1;
static int      g_ipd_rem = 0;

/* Unified command queue (single pending command slot) */
static char       g_cmd_buf[96];
static int        g_cmd_len = 0;
static int        g_cmd_ready = 0;
static esp_chan_t g_cmd_chan = ESP_CHAN_NONE;
static int        g_cmd_link = -1;

static void esp_en_pin(int val) {
    GPIOG_E->BSRR  = val ? (1UL << 2) : (1UL << (2 + 16U));
    GPIOG_E->MODER = (GPIOG_E->MODER & ~(3UL << 4)) | (1UL << 4);
}

static void u6_putc(uint8_t c) {
    uint32_t t = 100000;
    while (!(USART6_SR & (1UL << 7)) && t--) {}
    USART6_DR = c;
}

static void u6_puts(const char *s) {
    while (*s) u6_putc((uint8_t)*s++);
}

static void u6_put_dec(uint32_t v) {
    char tmp[12];
    int n = 0;
    if (v == 0) tmp[n++] = '0';
    while (v > 0 && n < 10) { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; }
    while (n > 0) u6_putc((uint8_t)tmp[--n]);
}

static void u6_send_at(const char *cmd) {
    u6_puts(cmd);
    u6_putc('\r');
    u6_putc('\n');
}

void esp32_hw_init(void) {
    RCC_AHB1ENR |= (1UL << 6);
    RCC_APB2ENR |= (1UL << 5);

    GPIOG_E->MODER = (GPIOG_E->MODER & ~((3UL << 28) | (3UL << 18))) | (2UL << 28) | (2UL << 18);
    GPIOG_E->AFR[1] = (GPIOG_E->AFR[1] & ~((0xFUL << 24) | (0xFUL << 4))) | (8UL << 24) | (8UL << 4);
    GPIOG_E->PUPDR = (GPIOG_E->PUPDR & ~((3UL << 28) | (3UL << 18))) | (1UL << 28) | (1UL << 18);
    USART6_BRR = 0x02D9UL;
    USART6_CR1 = (1UL << 13) | (1UL << 3) | (1UL << 2);

    g_esp.state = ESP_OFF;
    g_esp.wifi_ok = 0;
    g_esp.ble_ok = 0;
    g_esp.tcp_client_id = -1;
    g_esp.ble_conn_id = -1;
    g_esp.rx_cmds = 0;
    g_esp.tx_packets = 0;
}

void esp32_set_enabled(int on, uint32_t now_ms) {
    g_rx_len = 0;
    g_ipd_active = 0;
    g_cmd_ready = 0;
    g_cmd_len = 0;
    g_esp.tcp_client_id = -1;
    g_esp.ble_conn_id = -1;
    g_esp.wifi_ok = 0;
    g_esp.ble_ok = 0;

    if (!on) {
        esp_en_pin(0);
        g_esp.state = ESP_OFF;
        return;
    }
    esp_en_pin(0);
    for (volatile uint32_t i = 0; i < 400000U; i++) __asm__ volatile("nop");
    esp_en_pin(1);
    g_esp.state = ESP_BOOTING;
    g_cfg_step = 0;
    g_step_ms = now_ms;
}

static int str_starts_with(const char *s, const char *pfx) {
    while (*pfx) { if (*s++ != *pfx++) return 0; }
    return 1;
}

static int str_contains(const char *s, const char *sub) {
    for (; *s; s++) {
        const char *a = s, *b = sub;
        while (*a && *b && *a == *b) { a++; b++; }
        if (!*b) return 1;
    }
    return 0;
}

static void queue_command(esp_chan_t chan, int link, const char *s, int len) {
    if (g_cmd_ready || len <= 0) return;
    int out = 0;
    for (int i = 0; i < len && out < (int)sizeof(g_cmd_buf) - 1; i++) {
        char c = s[i];
        if (c == '\r' || c == '\n') continue;
        g_cmd_buf[out++] = c;
    }
    if (out > 0) {
        g_cmd_buf[out] = '\0';
        g_cmd_chan = chan;
        g_cmd_link = link;
        g_cmd_ready = 1;
        g_esp.rx_cmds++;
    }
}

static void handle_at_line(const char *line) {
    if (line[0] >= '0' && line[0] <= '4' && line[1] == ',') {
        int id = line[0] - '0';
        if (str_contains(line, "CONNECT")) g_esp.tcp_client_id = id;
        else if (str_contains(line, "CLOSED") && g_esp.tcp_client_id == id) g_esp.tcp_client_id = -1;
        return;
    }
    if (str_starts_with(line, "+BLECONN:")) {
        int id = line[9] - '0';
        if (id >= 0 && id <= 4) g_esp.ble_conn_id = id;
        return;
    }
    if (str_starts_with(line, "+BLEDISCONN:")) {
        g_esp.ble_conn_id = -1;
        /* Automatically resume BLE advertising after central disconnects */
        if (g_esp.state == ESP_READY) u6_send_at("AT+BLEADVSTART");
        return;
    }
    /* BLE GATT write event: +WRITE:<conn_id>,<srv_idx>,<char_idx>,<desc_idx>,<len>,<data> */
    if (str_starts_with(line, "+WRITE:")) {
        int conn_id = line[7] - '0';
        /* Count 5 commas to reach <data> payload */
        int commas = 0;
        const char *p = line + 7;
        int srv = 0, chr = 0, desc = 0;
        if (p[0] >= '0' && p[0] <= '9') conn_id = p[0] - '0';
        while (*p && commas < 5) {
            if (*p == ',') {
                commas++;
                if (commas == 1 && p[1] >= '0' && p[1] <= '9') srv = p[1] - '0';
                else if (commas == 2 && p[1] >= '0' && p[1] <= '9') chr = p[1] - '0';
                else if (commas == 3 && p[1] >= '0' && p[1] <= '9') desc = p[1] - '0';
            }
            p++;
        }
        /* Ignore CCCD descriptor enable writes (desc != 0); accept char 2 (0xFFE9) commands */
        if (commas == 5 && srv == 1 && chr == 2 && desc == 0) {
            g_esp.ble_conn_id = conn_id;
            int plen = 0;
            while (p[plen]) plen++;
            queue_command(ESP_CHAN_BLE, conn_id, p, plen);
        }
    }
}

static void feed_uart_byte(uint8_t b) {
    if (g_ipd_active) {
        if (b == '\r' || b == '\n') {
            if (g_cmd_len > 0) {
                queue_command(ESP_CHAN_TCP, g_ipd_link, g_cmd_buf, g_cmd_len);
                g_cmd_len = 0;
            }
        } else if (!g_cmd_ready && g_cmd_len < (int)sizeof(g_cmd_buf) - 1) {
            g_cmd_buf[g_cmd_len++] = (char)b;
        }
        g_ipd_rem--;
        if (g_ipd_rem <= 0) {
            if (g_cmd_len > 0) {
                queue_command(ESP_CHAN_TCP, g_ipd_link, g_cmd_buf, g_cmd_len);
                g_cmd_len = 0;
            }
            g_ipd_active = 0;
        }
        return;
    }

    if (b == '\r' || b == '\n') {
        if (g_rx_len > 0) {
            g_rx_line[g_rx_len] = '\0';
            handle_at_line(g_rx_line);
            g_rx_len = 0;
        }
        return;
    }

    if (g_rx_len < (int)sizeof(g_rx_line) - 1) {
        g_rx_line[g_rx_len++] = (char)b;
        g_rx_line[g_rx_len] = '\0';
    }

    if (b == ':' && str_starts_with(g_rx_line, "+IPD,")) {
        int link = g_rx_line[5] - '0';
        int len = 0, i = 7;
        while (g_rx_line[i] >= '0' && g_rx_line[i] <= '9') {
            len = len * 10 + (g_rx_line[i] - '0');
            i++;
        }
        if (link >= 0 && link <= 4 && len > 0) {
            g_esp.tcp_client_id = link;
            g_ipd_active = 1;
            g_ipd_link = link;
            g_ipd_rem = len;
            g_cmd_len = 0;
        }
        g_rx_len = 0;
    }
}

void esp32_poll(uint32_t now_ms) {
    while (USART6_SR & (1UL << 5)) {
        uint8_t b = (uint8_t)(USART6_DR & 0xFFU);
        feed_uart_byte(b);
    }
    if (USART6_SR & (1UL << 3)) (void)USART6_DR;

    if (g_esp.state == ESP_OFF || g_esp.state == ESP_READY) return;

    if (g_esp.state == ESP_BOOTING) {
        if ((now_ms - g_step_ms) >= 1100U) {
            g_esp.state = ESP_CONFIG;
            g_cfg_step = 0;
            g_step_ms = now_ms;
        }
        return;
    }

    static const struct { const char *cmd; uint32_t wait_ms; } SEQ[] = {
        { "ATE0",                                                                  150 },
        { "AT+CWMODE=2",                                                           250 },
        { "AT+CWSAP=\"Odderon-5310\",\"odderon5310\",6,3",                         750 },
        { "AT+CIPMUX=1",                                                           200 },
        { "AT+CIPSERVER=1,35000",                                                  250 },
        { "AT+BLEINIT=2",                                                          450 },
        { "AT+BLENAME=\"Odderon5310\"",                                            200 },
        { "AT+BLEGATTSSRVCRE",                                                     250 },
        { "AT+BLEGATTSSRVSTART",                                                   250 },
        /* Flags (LE Gen Disc, no BR/EDR) + Complete Name "Odderon5310" + 16-bit UUID 0xFFE0 */
        { "AT+BLEADVDATA=\"0201060C094F646465726F6E353331300303E0FF\"",            200 },
        { "AT+BLEADVSTART",                                                        250 },
    };
    const uint8_t nsteps = (uint8_t)(sizeof(SEQ) / sizeof(SEQ[0]));

    if (g_cfg_step == 0) {
        u6_send_at(SEQ[0].cmd);
        g_cfg_step = 1;
        g_step_ms = now_ms;
        return;
    }
    if ((now_ms - g_step_ms) < SEQ[g_cfg_step - 1].wait_ms) return;

    if (g_cfg_step == 5) g_esp.wifi_ok = 1;
    if (g_cfg_step >= nsteps) {
        g_esp.ble_ok = 1;
        g_esp.state = ESP_READY;
        return;
    }
    u6_send_at(SEQ[g_cfg_step].cmd);
    g_cfg_step++;
    g_step_ms = now_ms;
}

const esp32_status_t *esp32_get_status(void) {
    return &g_esp;
}

int esp32_pop_cmd(char *out_buf, int max_len, esp_chan_t *out_chan, int *out_link_id) {
    if (!g_cmd_ready) return 0;
    int i = 0;
    while (g_cmd_buf[i] && i < max_len - 1) { out_buf[i] = g_cmd_buf[i]; i++; }
    out_buf[i] = '\0';
    if (out_chan) *out_chan = g_cmd_chan;
    if (out_link_id) *out_link_id = g_cmd_link;
    g_cmd_ready = 0;
    return i;
}

static void wait_gt_prompt(void) {
    for (volatile uint32_t i = 0; i < 600000U; i++) {
        if (USART6_SR & (1UL << 5)) {
            if ((uint8_t)(USART6_DR & 0xFFU) == '>') break;
        }
    }
}

void esp32_send_reply(esp_chan_t chan, int link_id, const char *data, uint32_t len) {
    if (g_esp.state != ESP_READY || link_id < 0 || link_id > 4 || len == 0) return;
    if (chan == ESP_CHAN_TCP) {
        u6_puts("AT+CIPSEND=");
        u6_putc((uint8_t)('0' + link_id));
        u6_putc(',');
        u6_put_dec(len);
        u6_putc('\r'); u6_putc('\n');
        wait_gt_prompt();
        for (uint32_t i = 0; i < len; i++) u6_putc((uint8_t)data[i]);
        g_esp.tx_packets++;
    } else if (chan == ESP_CHAN_BLE) {
        /* Chunk BLE notifications into <=20-byte MTU packets on 0xFFE4 (srv=1, char=1) */
        uint32_t off = 0;
        while (off < len) {
            uint32_t chunk = (len - off > 20U) ? 20U : (len - off);
            u6_puts("AT+BLEGATTSNTFY=");
            u6_putc((uint8_t)('0' + link_id));
            u6_puts(",1,1,");
            u6_put_dec(chunk);
            u6_putc('\r'); u6_putc('\n');
            wait_gt_prompt();
            for (uint32_t i = 0; i < chunk; i++) u6_putc((uint8_t)data[off + i]);
            /* Brief pacing (~8ms) between BLE notify chunks */
            for (volatile uint32_t d = 0; d < 320000U; d++) __asm__ volatile("nop");
            off += chunk;
            g_esp.tx_packets++;
        }
    }
}
