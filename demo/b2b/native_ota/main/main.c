// Native C baseline, board to board (b2b): to change the rule on another board, a native
// node must send a whole new firmware image. This app is the native control rule (the same
// code as the paper's native baseline) plus an ESP-NOW image transfer:
//
//   sender:   "SEND <a|b> <size> <dst-mac-12-hex>\n" on USB -> streams the staged image from
//             partition img_a / img_b to dst over ESP-NOW unicast (802.11 ACK + up to 5 retries
//             per frame), 200 B per frame, checking with the receiver every 64 frames (go-back-N).
//   receiver: writes the image to its spare OTA slot (esp_ota_*), which verifies it, sets it as
//             the boot image and restarts. The new image prints "NAT <tag> control ..." at boot.
//
// Frames: 'B' size(4) | 'D' idx(2) payload | 'Q' | 'E'   (to receiver)
//         'R' | 'K' expected(2) | 'F' ok(1)                (to sender)
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "bench_params.h"

#define FRAG 200
#define WINDOW 64

// ---------------------------------------------------------------- the rule (native baseline)
static void control_bench(void) {
    volatile double r[8] = {21.5, 22.0, 22.4, 23.1, 24.8, 26.2, 27.9, 29.5};
    int64_t t0 = esp_timer_get_time();
    double s = 0;
    for (int i = 0; i < 8; i++) s += r[i];
    double avg = s / 8;
    int alarm = avg > BENCH_TH;
    gpio_set_level(BENCH_PIN, alarm);
    int64_t t1 = esp_timer_get_time();
    printf("NAT %s control %d %lld\n", BENCH_TAG, alarm, (long long)(t1 - t0));
}

// ---------------------------------------------------------------- radio
typedef struct { uint8_t src[6]; uint16_t len; uint8_t d[4 + FRAG]; } rx_t;
static QueueHandle_t s_rxq;            // receiver-side frames
static QueueHandle_t s_ctlq;           // sender-side replies
static SemaphoreHandle_t s_sent;
static volatile bool s_sent_ok;

static void on_sent(const wifi_tx_info_t *info, esp_now_send_status_t st) {
    (void)info;
    s_sent_ok = (st == ESP_NOW_SEND_SUCCESS);
    xSemaphoreGive(s_sent);
}

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *d, int len) {
    if (len < 1 || len > 4 + FRAG) return;
    rx_t m;
    memcpy(m.src, info->src_addr, 6);
    m.len = (uint16_t)len;
    memcpy(m.d, d, len);
    if (d[0] == 'R' || d[0] == 'K' || d[0] == 'F') xQueueSend(s_ctlq, &m, 0);
    else xQueueSend(s_rxq, &m, 0);
}

static void add_peer(const uint8_t mac[6]) {
    if (esp_now_is_peer_exist(mac)) return;
    esp_now_peer_info_t p = { .channel = 1, .ifidx = WIFI_IF_STA, .encrypt = false };
    memcpy(p.peer_addr, mac, 6);
    esp_now_add_peer(&p);
}

static int s_retries;
static bool send_wait(const uint8_t mac[6], const uint8_t *d, size_t len) {
    for (int t = 0; t < 6; t++) {
        if (t) s_retries++;
        xSemaphoreTake(s_sent, 0);
        if (esp_now_send(mac, d, len) != ESP_OK) { vTaskDelay(1); continue; }
        if (xSemaphoreTake(s_sent, pdMS_TO_TICKS(100)) == pdTRUE && s_sent_ok) return true;
    }
    return false;
}

static bool wait_ctl(char type, rx_t *out, int ms) {
    int64_t end = esp_timer_get_time() + (int64_t)ms * 1000;
    while (esp_timer_get_time() < end) {
        if (xQueueReceive(s_ctlq, out, pdMS_TO_TICKS(5)) == pdTRUE && out->d[0] == (uint8_t)type) return true;
    }
    return false;
}

// ---------------------------------------------------------------- sender
static void do_send(char which, uint32_t size, const uint8_t dst[6]) {
    const esp_partition_t *img = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, which == 'a' ? 0x40 : 0x41, NULL);
    if (!img || size > img->size) { printf("NOTA ERROR no staged image\n"); return; }
    add_peer(dst);
    s_retries = 0;
    xQueueReset(s_ctlq);
    int64_t t0 = esp_timer_get_time();
    uint8_t f[4 + FRAG];
    rx_t r;
    f[0] = 'B'; memcpy(f + 1, &size, 4);
    bool ready = false;
    for (int t = 0; t < 5 && !ready; t++) { send_wait(dst, f, 5); ready = wait_ctl('R', &r, 3000); }
    if (!ready) { printf("NOTA ERROR receiver not ready\n"); return; }
    int64_t t_ready = esp_timer_get_time();
    uint16_t frames = (uint16_t)((size + FRAG - 1) / FRAG), next = 0;
    uint32_t sent_bytes = 0, resent = 0;
    while (next < frames) {
        uint16_t end = next + WINDOW < frames ? next + WINDOW : frames;
        for (uint16_t i = next; i < end; i++) {
            uint32_t off = (uint32_t)i * FRAG, pl = size - off < FRAG ? size - off : FRAG;
            f[0] = 'D'; memcpy(f + 1, &i, 2);
            esp_partition_read(img, off, f + 3, pl);
            send_wait(dst, f, 3 + pl);
            sent_bytes += 3 + pl;
        }
        uint16_t got = next;
        bool k = false;
        for (int t = 0; t < 10 && !k; t++) { f[0] = 'Q'; send_wait(dst, f, 1); k = wait_ctl('K', &r, 300); }
        if (!k) { printf("NOTA ERROR no window ack at %u\n", next); return; }
        memcpy(&got, r.d + 1, 2);
        if (got < end) resent += end - got;
        next = got;
    }
    f[0] = 'E';
    bool fin = false;
    for (int t = 0; t < 5 && !fin; t++) { send_wait(dst, f, 1); fin = wait_ctl('F', &r, 5000); }
    int64_t t1 = esp_timer_get_time();
    printf("NOTA SENT frames=%u bytes=%lu image=%lu prep_ms=%lld total_ms=%lld retries=%d resent=%lu ok=%d\n",
           frames, (unsigned long)sent_bytes, (unsigned long)size, (long long)(t_ready - t0) / 1000,
           (long long)(t1 - t0) / 1000, s_retries, (unsigned long)resent, fin && r.d[1]);
}

// ---------------------------------------------------------------- receiver
static void rx_task(void *arg) {
    (void)arg;
    esp_ota_handle_t h = 0;
    const esp_partition_t *part = NULL;
    uint16_t expect = 0;
    uint32_t size = 0;
    rx_t m;
    uint8_t o[3];
    while (1) {
        if (xQueueReceive(s_rxq, &m, portMAX_DELAY) != pdTRUE) continue;
        add_peer(m.src);
        switch (m.d[0]) {
        case 'B':
            memcpy(&size, m.d + 1, 4);
            if (h) { esp_ota_abort(h); h = 0; }
            part = esp_ota_get_next_update_partition(NULL);
            printf("NOTA BEGIN %lu B -> %s\n", (unsigned long)size, part ? part->label : "?");
            if (part && esp_ota_begin(part, size, &h) == ESP_OK) {    // erases just the sectors needed
                expect = 0;
                o[0] = 'R'; send_wait(m.src, o, 1);
            }
            break;
        case 'D': {
            uint16_t idx; memcpy(&idx, m.d + 1, 2);
            if (h && idx == expect) {
                if (esp_ota_write(h, m.d + 3, m.len - 3) == ESP_OK) expect++;
            }
            break;
        }
        case 'Q':
            o[0] = 'K'; memcpy(o + 1, &expect, 2); send_wait(m.src, o, 3);
            break;
        case 'E': {
            esp_err_t e = h ? esp_ota_end(h) : ESP_FAIL;                // verifies the image
            h = 0;
            if (e == ESP_OK) e = esp_ota_set_boot_partition(part);
            o[0] = 'F'; o[1] = (e == ESP_OK); send_wait(m.src, o, 2);
            printf("NOTA END %s\n", e == ESP_OK ? "ok, restarting" : esp_err_to_name(e));
            fflush(stdout);
            if (e == ESP_OK) { vTaskDelay(pdMS_TO_TICKS(20)); esp_restart(); }
            break;
        }
        }
    }
}

static void radio_init(void) {
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { nvs_flash_erase(); nvs_flash_init(); }
    esp_netif_init();
    esp_event_loop_create_default();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_start();
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    s_rxq = xQueueCreate(160, sizeof(rx_t));
    s_ctlq = xQueueCreate(8, sizeof(rx_t));
    s_sent = xSemaphoreCreateBinary();
    esp_now_init();
    esp_now_register_recv_cb(on_recv);
    esp_now_register_send_cb(on_sent);
    xTaskCreate(rx_task, "nota_rx", 6144, NULL, 5, NULL);
}

static int hex2(const char *s) {
    int v = 0;
    for (int i = 0; i < 2; i++) {
        char c = s[i];
        v = v * 16 + (c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : 0);
    }
    return v;
}

void app_main(void) {
    gpio_reset_pin(BENCH_PIN);
    gpio_set_direction(BENCH_PIN, GPIO_MODE_OUTPUT);
    control_bench();                                   // the rule runs at boot
    radio_init();
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    const esp_partition_t *run = esp_ota_get_running_partition();
    printf("NOTA ready %02X:%02X:%02X:%02X:%02X:%02X running %s\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
           run ? run->label : "?");
    fflush(stdout);
    uart_driver_install(UART_NUM_0, 2048, 0, 0, NULL, 0);
    char line[96];
    size_t n = 0;
    while (1) {
        uint8_t c;
        if (uart_read_bytes(UART_NUM_0, &c, 1, pdMS_TO_TICKS(50)) != 1) continue;
        if (c == '\r') continue;
        if (c != '\n') { if (n < sizeof(line) - 1) line[n++] = (char)c; continue; }
        line[n] = 0; n = 0;
        char which; unsigned long size; char m12[16];
        if (sscanf(line, "SEND %c %lu %12s", &which, &size, m12) == 3 && strlen(m12) == 12) {
            uint8_t dst[6];
            for (int i = 0; i < 6; i++) dst[i] = (uint8_t)hex2(m12 + 2 * i);
            do_send(which, (uint32_t)size, dst);
        } else if (strcmp(line, "P") == 0) {
            printf("NOTA pong %s\n", BENCH_TAG);
        } else if (strcmp(line, "RULE") == 0) {
            control_bench();
        }
        fflush(stdout);
    }
}
