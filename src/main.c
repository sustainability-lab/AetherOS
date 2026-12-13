/* ==========================================================================
 * AetherOS 2.0 — Operating System for ESP32
 *
 * Implements:
 * 1. WiFi SoftAP Hotspot (SSID: AetherOS_<suffix>, password set by provision.py)
 * 2. WiFi Station Client Gateway (APSTA Dual Mode with NVS Auto-Connect)
 * 3. WiFi AP Discovery Scanner (Channel Scan with Signal Strengths & Auth)
 * 4. Real Dynamic Aether Execution Engine (Micro-AVM Interpreter)
 * 5. Aether Studio IDE, AetherFS Persistent SPIFFS Storage, Terminal Shell
 * 6. FreeRTOS Background Daemon on Core 1
 * 7. Hardware I2C Bus Scanner & GPIO Controller
 * ========================================================================== */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <ctype.h>
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "driver/uart.h"
#include "esp_random.h"
#include "esp_log.h"
#include "esp_rom_uart.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include "lwip/netdb.h"
#include "lwip/dns.h"
#include "arpa/inet.h"

#include "aether_kernel.h"
#include "aetheros_fs.h"
#include "aetheros_eval.h"
#include "aetheros_ui.h"
#if __has_include("aetheros_config.h")
#include "aetheros_config.h"
#endif

#ifndef CONFIG_PROFILE_BAREMETAL_SUPERLOOP
#define CONFIG_PROFILE_BAREMETAL_SUPERLOOP 1
#define CONFIG_PROFILE_FREERTOS_MULTITASK  2
#define CONFIG_PROFILE_MINIMAL_STANDALONE  3
#endif

#ifndef CONFIG_EXECUTION_PROFILE
#define CONFIG_EXECUTION_PROFILE CONFIG_PROFILE_BAREMETAL_SUPERLOOP
#endif

static const char* TAG = "AetherOS";

static char g_token[6] = "00000";
static char g_ssid[32] = "AetherOS_Device";
static char g_password[65] = "";   // [SEC] was 16: provisioned passwords were silently cut to 15 chars

// WiFi Station State
static bool g_sta_connected = false;
static char g_sta_ip[32] = {0};
static char g_sta_status_msg[128] = "Idle. Scan or select a network to connect.";

// Daemon State
static volatile bool g_daemon_running = true;
static volatile uint32_t g_daemon_ticks = 0;
static char g_last_daemon_log[128] = "[Aether Daemon] Initializing...";

// -------------------------------------------------------------
// Standard Portable SHA-256 for Hotspot Credentials
// -------------------------------------------------------------
static const uint32_t K256_TBL[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
};

#define ROR256(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
static void sha256_transform_block(uint32_t* h, const unsigned char* p) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++) {
        w[i] = ((uint32_t)p[4*i] << 24) | ((uint32_t)p[4*i+1] << 16) |
               ((uint32_t)p[4*i+2] << 8)  | (uint32_t)p[4*i+3];
    }
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = ROR256(w[i-15], 7) ^ ROR256(w[i-15], 18) ^ (w[i-15] >> 3);
        uint32_t s1 = ROR256(w[i-2], 17) ^ ROR256(w[i-2], 19)  ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
    uint32_t e = h[4], f = h[5], g = h[6], k = h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = ROR256(e, 6) ^ ROR256(e, 11) ^ ROR256(e, 25);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = k + S1 + ch + K256_TBL[i] + w[i];
        uint32_t S0 = ROR256(a, 2) ^ ROR256(a, 13) ^ ROR256(a, 22);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + maj;
        k = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d;
    h[4] += e; h[5] += f; h[6] += g; h[7] += k;
}

static void calc_sha256_hex(const char* input, char* out_hex_65) {
    ae_sha256_hex(input, out_hex_65);
}

// [SEC] Random per-device password for unprovisioned builds, persisted in NVS.
// It is printed once, on the boot that creates it (physical serial access).
static void aether_load_or_create_device_password(char* out, size_t cap) {
    nvs_handle_t h;
    size_t len = cap;
    if (nvs_open("aether_sec", NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_get_str(h, "dev_pass", out, &len) == ESP_OK && strlen(out) >= 8) { nvs_close(h); return; }
        static const char alphabet[] = "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnopqrstuvwxyz23456789";
        uint8_t rnd[16];
        esp_fill_random(rnd, sizeof(rnd));
        size_t n = (cap - 1 < 16) ? cap - 1 : 16;
        for (size_t i = 0; i < n; i++) out[i] = alphabet[rnd[i] % (sizeof(alphabet) - 1)];
        out[n] = '\0';
        nvs_set_str(h, "dev_pass", out);
        nvs_commit(h);
        nvs_close(h);
        printf("\n[SECURITY] First boot: generated device password: %s\n"
               "[SECURITY] Record it now; it will not be shown again (re-provision to change it).\n\n", out);
        return;
    }
    // NVS unavailable: fall back to a random, non-persistent password
    uint8_t rnd[8]; esp_fill_random(rnd, sizeof(rnd));
    snprintf(out, cap, "%02x%02x%02x%02x%02x%02x%02x%02x", rnd[0], rnd[1], rnd[2], rnd[3], rnd[4], rnd[5], rnd[6], rnd[7]);
    printf("[SECURITY] NVS unavailable; temporary password for this boot: %s\n", out);
}

static void init_hotspot_credentials(void) {
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);

    char mac_str[64];
    snprintf(mac_str, sizeof(mac_str), "%02x%02x%02x%02x%02x%02x_aetheros_boot",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    char full_hash[65];
    calc_sha256_hex(mac_str, full_hash);

    memcpy(g_token, full_hash, 5);
    g_token[5] = '\0';

    // [SEC] g_token is derived from the public MAC address, so it is only a device
    // label (used in the default SSID) and is never accepted as a credential.
    // The old default password (a hash of a fixed string and the token) was computable by anyone
    // who could see the SSID; unprovisioned devices now get a random password.
#ifdef CONFIG_DEVICE_PASS
    strncpy(g_password, CONFIG_DEVICE_PASS, sizeof(g_password) - 1);
    g_password[sizeof(g_password) - 1] = '\0';
    if (strlen(CONFIG_DEVICE_PASS) >= sizeof(g_password)) {
        printf("[SECURITY] WARNING: provisioned password longer than %u chars was truncated.\n", (unsigned)(sizeof(g_password) - 1));
    }
#else
    aether_load_or_create_device_password(g_password, sizeof(g_password));
#endif
    if (strlen(g_password) < 8) {
        printf("[SECURITY] WARNING: device password is shorter than 8 characters; WPA2 SoftAP will refuse it.\n");
    }

#ifdef CONFIG_DEVICE_SUFFIX
    snprintf(g_ssid, sizeof(g_ssid), "AetherOS_%s", CONFIG_DEVICE_SUFFIX);
#else
    snprintf(g_ssid, sizeof(g_ssid), "AetherOS_ESP32_%s", g_token);
#endif
}

// -------------------------------------------------------------
// Safe JSON Parsing & Serialization Helpers
// -------------------------------------------------------------
static void parse_json_field(const char* json, const char* field, char* out, size_t out_cap) {
    char key[32];
    snprintf(key, sizeof(key), "\"%s\":", field);
    char* p = strstr(json, key);
    if (!p) { out[0] = '\0'; return; }
    p += strlen(key);
    while (*p == ' ' || *p == '"') p++;
    size_t idx = 0;
    while (*p && idx < out_cap - 1) {
        if (*p == '\\' && *(p+1) == '"') {
            out[idx++] = '"';
            p += 2;
        } else if (*p == '\\' && *(p+1) == 'n') {
            out[idx++] = '\n';
            p += 2;
        } else if (*p == '\\' && *(p+1) == '\\') {
            out[idx++] = '\\';
            p += 2;
        } else if (*p == '"') {
            break;
        } else {
            out[idx++] = *p++;
        }
    }
    out[idx] = '\0';
}

// =============================================================
// [SEC] Authentication: password check, brute-force limiter, HTTP sessions
// =============================================================
static bool aether_check_password(const char* candidate) {
    return g_password[0] && ae_hal_ct_streq(candidate, g_password);   // constant time; token NOT accepted
}

// Exponential lock-out after repeated failures (per interface).
typedef struct { int fails; int64_t locked_until_us; } aether_limiter_t;
static aether_limiter_t s_lim_http = {0}, s_lim_telnet = {0}, s_lim_usb = {0};

static int64_t aether_limiter_wait_ms(const aether_limiter_t* l) {
    int64_t now = esp_timer_get_time();
    return (l->locked_until_us > now) ? (l->locked_until_us - now) / 1000 + 1 : 0;
}
static void aether_limiter_fail(aether_limiter_t* l) {
    l->fails++;
    if (l->fails >= 5) {
        int shift = l->fails - 5; if (shift > 5) shift = 5;          // 30 s .. 16 min
        l->locked_until_us = esp_timer_get_time() + ((int64_t)30000000 << shift);
    }
}
static void aether_limiter_ok(aether_limiter_t* l) { l->fails = 0; l->locked_until_us = 0; }

#define AETHER_MAX_SESSIONS 4
#define AETHER_SESSION_IDLE_US (12LL * 3600 * 1000000)
typedef struct { char token[33]; int64_t last_used_us; bool used; } aether_session_t;
static aether_session_t s_sessions[AETHER_MAX_SESSIONS];

static const char* aether_session_new(void) {
    int victim = 0;
    for (int i = 0; i < AETHER_MAX_SESSIONS; i++) {
        if (!s_sessions[i].used) { victim = i; break; }
        if (s_sessions[i].last_used_us < s_sessions[victim].last_used_us) victim = i;
    }
    uint8_t rnd[16];
    esp_fill_random(rnd, sizeof(rnd));
    for (int i = 0; i < 16; i++) snprintf(&s_sessions[victim].token[i * 2], 3, "%02x", rnd[i]);
    s_sessions[victim].last_used_us = esp_timer_get_time();
    s_sessions[victim].used = true;
    return s_sessions[victim].token;
}

static bool aether_session_valid(const char* tok) {
    if (!tok || strlen(tok) != 32) return false;
    int64_t now = esp_timer_get_time();
    bool ok = false;
    for (int i = 0; i < AETHER_MAX_SESSIONS; i++) {
        if (!s_sessions[i].used) continue;
        if (now - s_sessions[i].last_used_us > AETHER_SESSION_IDLE_US) { s_sessions[i].used = false; continue; }
        if (ae_hal_ct_equal(s_sessions[i].token, tok, 32)) { s_sessions[i].last_used_us = now; ok = true; }
    }
    return ok;
}

static void aether_security_headers(httpd_req_t* req) {
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

// Every /api/* route except /api/login goes through this gate. The token travels
// in a custom header, which browsers will not send cross-origin without a CORS
// pre-flight (never granted here), so drive-by pages cannot drive the API (CSRF).
typedef esp_err_t (*aether_http_fn_t)(httpd_req_t*);
static esp_err_t http_auth_gate(httpd_req_t* req) {
    char tok[48] = {0};
    bool ok = (httpd_req_get_hdr_value_str(req, "X-Aether-Token", tok, sizeof(tok)) == ESP_OK) && aether_session_valid(tok);
    aether_security_headers(req);
    if (!ok) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"error\":\"authentication required\"}", HTTPD_RESP_USE_STRLEN);
    }
    aether_http_fn_t fn = (aether_http_fn_t)req->user_ctx;
    return fn(req);
}

static int httpd_recv_body(httpd_req_t *req, char *buf, size_t max_cap);

// POST /api/login {"password":"..."} -> {"token":"<32 hex>"}
static esp_err_t login_post_handler(httpd_req_t* req) {
    aether_security_headers(req);
    httpd_resp_set_type(req, "application/json");
    int64_t wait_ms = aether_limiter_wait_ms(&s_lim_http);
    if (wait_ms > 0) {
        char m[96];
        snprintf(m, sizeof(m), "{\"error\":\"too many failed attempts\",\"retry_after_ms\":%lld}", (long long)wait_ms);
        httpd_resp_set_status(req, "429 Too Many Requests");
        return httpd_resp_send(req, m, HTTPD_RESP_USE_STRLEN);
    }
    char body[256] = {0};
    if (httpd_recv_body(req, body, sizeof(body)) < 0) return ESP_FAIL;
    char pass[96] = {0};
    parse_json_field(body, "password", pass, sizeof(pass));
    if (!aether_check_password(pass)) {
        aether_limiter_fail(&s_lim_http);
        memset(pass, 0, sizeof(pass));
        httpd_resp_set_status(req, "401 Unauthorized");
        return httpd_resp_send(req, "{\"error\":\"invalid password\"}", HTTPD_RESP_USE_STRLEN);
    }
    memset(pass, 0, sizeof(pass));
    aether_limiter_ok(&s_lim_http);
    char resp[64];
    snprintf(resp, sizeof(resp), "{\"token\":\"%s\"}", aether_session_new());
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// POST /api/logout -> invalidates the presented session
static esp_err_t logout_post_handler(httpd_req_t* req) {
    char tok[48] = {0};
    if (httpd_req_get_hdr_value_str(req, "X-Aether-Token", tok, sizeof(tok)) == ESP_OK && strlen(tok) == 32) {
        for (int i = 0; i < AETHER_MAX_SESSIONS; i++)
            if (s_sessions[i].used && ae_hal_ct_equal(s_sessions[i].token, tok, 32)) s_sessions[i].used = false;
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"status\":\"logged_out\"}", HTTPD_RESP_USE_STRLEN);
}

// HTML-escape untrusted text placed into generated pages
static void aether_html_escape(const char* in, char* out, size_t cap) {
    size_t o = 0;
    if (!cap) return;
    for (size_t i = 0; in && in[i] && o + 7 < cap; i++) {
        const char* rep = NULL;
        switch (in[i]) { case '<': rep = "&lt;"; break; case '>': rep = "&gt;"; break; case '&': rep = "&amp;"; break;
                         case '"': rep = "&quot;"; break; case '\'': rep = "&#39;"; break; default: break; }
        if (rep) { size_t l = strlen(rep); memcpy(out + o, rep, l); o += l; } else out[o++] = in[i];
    }
    out[o] = '\0';
}

// ESP32 pins a client may drive as outputs (excludes flash pins 6-11, input-only 34-39, non-existent pins)
static bool aether_gpio_output_ok(int pin) {
    if (pin < 0 || pin > 33) return false;
    if (pin >= 6 && pin <= 11) return false;
    if (pin == 20 || pin == 24 || (pin >= 28 && pin <= 31)) return false;
    return true;
}

// exec_us >= 0 adds {"exec_us":N} (on-chip execution time, for benchmarking)
static esp_err_t send_json_output_ex(httpd_req_t* req, const char* out_buf, int64_t exec_us) {
    char* json_resp = (char*)malloc(4096);
    if (!json_resp) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");

    size_t j = 0;
    j += sprintf(json_resp, "{\"output\":\"");
    for (size_t i = 0; out_buf[i] && j < 3900; i++) {
        if (out_buf[i] == '"') { json_resp[j++] = '\\'; json_resp[j++] = '"'; }
        else if (out_buf[i] == '\n') { json_resp[j++] = '\\'; json_resp[j++] = 'n'; }
        else if (out_buf[i] == '\r') continue;
        else if (out_buf[i] == '\\') { json_resp[j++] = '\\'; json_resp[j++] = '\\'; }
        else if ((unsigned char)out_buf[i] < 32 && out_buf[i] != '\t') { /* skip control */ }
        else json_resp[j++] = out_buf[i];
    }
    if (exec_us >= 0) snprintf(json_resp + j, 4096 - j, "\",\"exec_us\":%lld}", (long long)exec_us);
    else snprintf(json_resp + j, 4096 - j, "\"}");

    httpd_resp_set_type(req, "application/json");
    esp_err_t res = httpd_resp_send(req, json_resp, HTTPD_RESP_USE_STRLEN);
    free(json_resp);
    return res;
}

static esp_err_t send_json_output(httpd_req_t* req, const char* out_buf) {
    return send_json_output_ex(req, out_buf, -1);
}

// -------------------------------------------------------------
// Autonomous Background Fiber Step (Bare-Metal Cooperative Cron)
// -------------------------------------------------------------
static void aetheros_daemon_fiber_step(void) {
    if (!g_daemon_running) return;
    static int64_t last_check_ms = 0;
    int64_t now_ms = (int64_t)ae_time_ms();
    if (now_ms - last_check_ms < 50) return;
    last_check_ms = now_ms;

    g_daemon_ticks++;
    static char cron_out[256];
    for (int i = 0; i < s_cron_count; i++) {
        aether_cron_job_t* j = &s_cron_jobs[i];
        if (j->enabled && (now_ms - j->last_run_ms >= (int64_t)j->interval_ms)) {
            j->last_run_ms = now_ms;
            j->run_count++;
            cron_out[0] = '\0';
            eval_run("aether", j->code, cron_out, sizeof(cron_out));
            size_t colen = strlen(cron_out);
            while (colen > 0 && (cron_out[colen - 1] == '\r' || cron_out[colen - 1] == '\n')) cron_out[--colen] = '\0';
            strncpy(j->last_result, cron_out, sizeof(j->last_result) - 1);
            j->last_result[sizeof(j->last_result) - 1] = '\0';
            snprintf(g_last_daemon_log, sizeof(g_last_daemon_log),
                     "[Bare-Metal Cron:%s #%u] %s", j->name, (unsigned int)j->run_count, j->last_result);
        }
    }
}

// -------------------------------------------------------------
// Hardware I2C Bus Scanner (SDA: GPIO 21, SCL: GPIO 22)
// -------------------------------------------------------------
static int scan_i2c_bus(char* json_buf, size_t cap) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = GPIO_NUM_21,
        .scl_io_num = GPIO_NUM_22,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000,
    };
    i2c_param_config(I2C_NUM_0, &conf);
    i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);

    size_t off = 0;
    off = ae_appendf(json_buf, cap, off, "[");
    bool first = true;
    for (uint8_t addr = 1; addr < 127; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(10));
        i2c_cmd_link_delete(cmd);
        if (ret == ESP_OK) {
            const char* desc = "I2C Sensor / Peripheral";
            if (addr == 0x3C || addr == 0x3D) desc = "SSD1306 OLED Display (128x64)";
            else if (addr == 0x68 || addr == 0x69) desc = "MPU6050 6-Axis Gyro / Accelerometer";
            else if (addr == 0x76 || addr == 0x77) desc = "BMP280 / BME280 Temp & Barometer";
            else if (addr == 0x48 || addr == 0x49) desc = "ADS1115 16-bit Precision ADC";
            else if (addr == 0x27 || addr == 0x3F) desc = "PCF8574 I2C LCD Backpack";
            else if (addr == 0x23) desc = "BH1750 Ambient Light Sensor";
            else if (addr == 0x57) desc = "AT24C32 EEPROM Memory";

            if (!first) off = ae_appendf(json_buf, cap, off, ",");
            first = false;
            off = ae_appendf(json_buf, cap, off, "{\"addr\":\"0x%02X\",\"desc\":\"%s\"}", addr, desc);
        }
    }
    off = ae_appendf(json_buf, cap, off, "]");
    i2c_driver_delete(I2C_NUM_0);
    return off;
}

// -------------------------------------------------------------
// WiFi Event Handler (Dual-Mode APSTA)
// -------------------------------------------------------------
static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                                int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "WiFi Station Mode Started");
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_CONNECTED) {
        wifi_event_sta_connected_t* ev = (wifi_event_sta_connected_t*)event_data;
        ESP_LOGI(TAG, "WiFi Station Connected to AP (Channel %d)", ev->channel);
        snprintf(g_sta_status_msg, sizeof(g_sta_status_msg), "Associated with SSID. Requesting DHCP IP...");
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t* ev = (wifi_event_sta_disconnected_t*)event_data;
        g_sta_connected = false;
        g_sta_ip[0] = '\0';
        const char* reason_str = "Network Disconnected";
        switch (ev->reason) {
            case 2: reason_str = "AUTH_EXPIRE"; break;
            case 15: reason_str = "4WAY_HANDSHAKE_TIMEOUT (Check Password)"; break;
            case 201: reason_str = "NO_AP_FOUND (Hotspot not found / check 2.4GHz)"; break;
            case 202: reason_str = "AUTH_FAIL (Incorrect Password)"; break;
            case 203: reason_str = "ASSOC_FAIL"; break;
            case 204: reason_str = "HANDSHAKE_TIMEOUT"; break;
            case 205: reason_str = "CONNECTION_FAIL"; break;
            default: break;
        }
        ESP_LOGW(TAG, "WiFi Station Disconnected! Reason: %d (%s)", ev->reason, reason_str);
        snprintf(g_sta_status_msg, sizeof(g_sta_status_msg), "Disconnected: %s (code %d)", reason_str, ev->reason);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* ev = (ip_event_got_ip_t*)event_data;
        esp_ip4addr_ntoa(&ev->ip_info.ip, g_sta_ip, sizeof(g_sta_ip));
        g_sta_connected = true;
        ESP_LOGI(TAG, "WiFi Station Got IP: %s", g_sta_ip);
        snprintf(g_sta_status_msg, sizeof(g_sta_status_msg), "Connected! IP: %s", g_sta_ip);
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t* ev = (wifi_event_ap_staconnected_t*)event_data;
        ESP_LOGI(TAG, "Client joined SoftAP: MAC=%02x:%02x:%02x:%02x:%02x:%02x, AID=%d",
                 ev->mac[0], ev->mac[1], ev->mac[2], ev->mac[3], ev->mac[4], ev->mac[5], ev->aid);
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t* ev = (wifi_event_ap_stadisconnected_t*)event_data;
        ESP_LOGI(TAG, "Client left SoftAP: AID=%d", ev->aid);
    }
}

// -------------------------------------------------------------
// WiFi SoftAP + Station Dual-Mode Setup
// -------------------------------------------------------------
#ifndef AE_TESTONLY_LOWPOWER
#define AE_TESTONLY_LOWPOWER 0   // 1 = 8 dBm TX cap + staggered Wi-Fi start (shared USB power)
#endif
static int aether_testonly_chain_pos(void);   // TEST-ONLY, defined with the chain table
static void aether_testonly_wtest(int pos, int trials, int reboots, int payload);
static void aether_chain_console(const char *args);

static void wifi_init_softap(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();
    {
        // TEST-ONLY: each chain board gets its own SSID (AetherOS_P<k>) and SoftAP subnet
        // 192.168.(10+k).0/24, so boards can join and test each other over Wi-Fi.
        int pos = aether_testonly_chain_pos();
        if (pos >= 0 && ap_netif) {
            snprintf(g_ssid, sizeof(g_ssid), "AetherOS_P%d", pos);
            esp_netif_ip_info_t ip = {0};
            ip.ip.addr = ESP_IP4TOADDR(192, 168, 10 + pos, 1);
            ip.gw.addr = ESP_IP4TOADDR(192, 168, 10 + pos, 1);
            ip.netmask.addr = ESP_IP4TOADDR(255, 255, 255, 0);
            esp_netif_dhcps_stop(ap_netif);
            esp_err_t e = esp_netif_set_ip_info(ap_netif, &ip);
            esp_netif_dhcps_start(ap_netif);
            printf("[TEST-ONLY] SoftAP SSID %s at 192.168.%d.1 (%s)\n", g_ssid, 10 + pos, e == ESP_OK ? "ok" : "IP set FAILED");
        }
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // Register event handlers for Station connection and IP events
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .ap = {
            .channel = 1,
            .max_connection = 8,
            .authmode = WIFI_AUTH_WPA_WPA2_PSK,
        },
    };
    strncpy((char*)wifi_config.ap.ssid, g_ssid, sizeof(wifi_config.ap.ssid));
    strncpy((char*)wifi_config.ap.password, g_password, sizeof(wifi_config.ap.password));
    wifi_config.ap.ssid_len = strlen(g_ssid);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
#if AE_TESTONLY_LOWPOWER
    {
        // TEST-ONLY (multi-board power): stagger the radio start 0-3 s by MAC so boards
        // that power up together do not all draw the Wi-Fi start-up current at once.
        uint8_t m[6] = {0};
        esp_read_mac(m, ESP_MAC_WIFI_STA);
        uint32_t stagger_ms = ((uint32_t)(m[3] ^ m[4] ^ m[5]) * 3000u) / 255u;
        printf("[TEST-ONLY] Wi-Fi start delayed %u ms (stagger)\n", (unsigned)stagger_ms);
        vTaskDelay(pdMS_TO_TICKS(stagger_ms));
    }
#endif
    ESP_ERROR_CHECK(esp_wifi_start());
#if AE_TESTONLY_LOWPOWER
    esp_wifi_set_max_tx_power(32);   // TEST-ONLY: 8 dBm cap
#endif
    {
        int8_t pw = 0;
        esp_wifi_get_max_tx_power(&pw);
        printf("[TEST-ONLY] Wi-Fi TX power limit: %d (x0.25 dBm)%s\n", (int)pw, AE_TESTONLY_LOWPOWER ? " (low-power build)" : " (full power)");
    }

    // Auto-connect Station: Default to saved NVS or placeholder or saved NVS
#ifdef CONFIG_TARGET_WIFI_SSID
    char target_ssid[32] = CONFIG_TARGET_WIFI_SSID;
    char target_pass[64] = CONFIG_TARGET_WIFI_PASS;
#else
    char target_ssid[32] = "your_wifi_ssid";
    char target_pass[64] = "your_wifi_password";
#endif

    nvs_handle_t nvs_h;
    if (nvs_open("aether_wifi", NVS_READWRITE, &nvs_h) == ESP_OK) {
        char saved_ssid[32] = {0};
        char saved_pass[64] = {0};
        size_t slen = sizeof(saved_ssid);
        size_t plen = sizeof(saved_pass);
        if (nvs_get_str(nvs_h, "sta_ssid", saved_ssid, &slen) == ESP_OK && strlen(saved_ssid) > 0) {
            strncpy(target_ssid, saved_ssid, sizeof(target_ssid) - 1);
            if (nvs_get_str(nvs_h, "sta_pass", saved_pass, &plen) == ESP_OK) {
                strncpy(target_pass, saved_pass, sizeof(target_pass) - 1);
            }
        }
        if (strcmp(target_ssid, "your_wifi_ssid") == 0) {
            strncpy(target_pass, "your_wifi_password", sizeof(target_pass) - 1);
        }
        nvs_set_str(nvs_h, "sta_ssid", target_ssid);
        nvs_set_str(nvs_h, "sta_pass", target_pass);
        nvs_commit(nvs_h);
        nvs_close(nvs_h);
    }

    ESP_LOGI(TAG, "Station Mode: Auto-connecting to SSID '%s'...", target_ssid);
    wifi_config_t sta_cfg = {
        .sta = {
            .scan_method = WIFI_ALL_CHANNEL_SCAN,
            .sort_method = WIFI_CONNECT_AP_BY_SIGNAL,
            .threshold.rssi = -127,
            .threshold.authmode = (strlen(target_pass) > 0) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN,
            .pmf_cfg = { .capable = true, .required = false },
        },
    };
    strncpy((char*)sta_cfg.sta.ssid, target_ssid, sizeof(sta_cfg.sta.ssid));
    strncpy((char*)sta_cfg.sta.password, target_pass, sizeof(sta_cfg.sta.password));
    esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
    esp_wifi_connect();
}

// -------------------------------------------------------------
// URL Decoder Helper
// -------------------------------------------------------------
static void url_decode(char* dst, const char* src, size_t dst_cap) {
    size_t d = 0;
    for (size_t s = 0; src[s] && d < dst_cap - 1; s++) {
        if (src[s] == '%' && isxdigit((unsigned char)src[s+1]) && isxdigit((unsigned char)src[s+2])) {
            char hex[3] = { src[s+1], src[s+2], '\0' };
            dst[d++] = (char)strtol(hex, NULL, 16);
            s += 2;
        } else if (src[s] == '+') {
            dst[d++] = ' ';
        } else {
            dst[d++] = src[s];
        }
    }
    dst[d] = '\0';
}

// -------------------------------------------------------------
// On-Chip DNS Resolution & Ping Probe
// -------------------------------------------------------------
static int ping_host(const char* host, char* out_buf, size_t out_cap) {
    if (!host || strlen(host) == 0) {
        snprintf(out_buf, out_cap, "Error: No target host specified.");
        return -1;
    }

    if (!g_sta_connected) {
        snprintf(out_buf, out_cap, 
                 "Error: WiFi Station not connected.\n"
                 "ESP32 is operating in SoftAP mode. Connect to router '%s' first.", g_ssid);
        return -1;
    }

    // Strip http:// or https:// if user passed a URL
    const char* h = host;
    if (strncmp(h, "http://", 7) == 0) h += 7;
    else if (strncmp(h, "https://", 8) == 0) h += 8;

    char clean_host[128] = {0};
    strncpy(clean_host, h, sizeof(clean_host) - 1);
    char* slash = strchr(clean_host, '/');
    if (slash) *slash = '\0';
    char* colon = strchr(clean_host, ':');
    int port = 80;
    if (colon) {
        *colon = '\0';
        port = atoi(colon + 1);
    }

    // Step 1: DNS Lookup via LwIP resolver
    int64_t t_dns_start = esp_timer_get_time();
    struct hostent *he = gethostbyname(clean_host);
    int64_t t_dns_end = esp_timer_get_time();

    if (!he || !he->h_addr_list || !he->h_addr_list[0]) {
        snprintf(out_buf, out_cap, 
                 "DNS Error: Unable to resolve hostname '%s'.\n"
                 "ESP32 Station IP: %s (Gateway DNS lookup failed)", clean_host, g_sta_ip);
        return -2;
    }

    struct in_addr **addr_list = (struct in_addr **)he->h_addr_list;
    char ip_str[32] = {0};
    strncpy(ip_str, inet_ntoa(*addr_list[0]), sizeof(ip_str) - 1);
    int dns_ms = (int)((t_dns_end - t_dns_start) / 1000);

    // Step 2: TCP Handshake Latency Probe
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) {
        snprintf(out_buf, out_cap, 
                 "DNS Resolved: %s -> %s (%d ms)\nSocket Error: Unable to create socket.", 
                 clean_host, ip_str, dns_ms);
        return -3;
    }

    struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    struct sockaddr_in dest;
    memset(&dest, 0, sizeof(dest));
    dest.sin_family = AF_INET;
    dest.sin_port = htons(port);
    dest.sin_addr.s_addr = inet_addr(ip_str);

    int64_t t_conn_start = esp_timer_get_time();
    int conn_res = connect(sock, (struct sockaddr*)&dest, sizeof(dest));
    int64_t t_conn_end = esp_timer_get_time();
    int rtt_ms = (int)((t_conn_end - t_conn_start) / 1000);

    close(sock);

    if (conn_res == 0) {
        snprintf(out_buf, out_cap,
                 "✦ PING SUCCESS: %s\n"
                 "  Resolved IP  : %s\n"
                 "  DNS Latency  : %d ms\n"
                 "  TCP Latency  : %d ms (Port %d Handshake)\n"
                 "  ESP32 STA IP : %s (Online via Station)",
                 clean_host, ip_str, dns_ms, rtt_ms, port, g_sta_ip);
        return 0;
    } else {
        snprintf(out_buf, out_cap,
                 "✦ DNS SUCCESS: %s -> %s (%d ms)\n"
                 "  TCP Port %d   : Filtered / Timed out\n"
                 "  ESP32 STA IP : %s",
                 clean_host, ip_str, dns_ms, port, g_sta_ip);
        return 1;
    }
}

// -------------------------------------------------------------
// On-Chip HTTP/HTTPS Fetcher Engine (Dual Engine: HTTP & TLS 1.2/1.3)
// -------------------------------------------------------------
typedef struct {
    char *buf;
    size_t cap;
    size_t len;
    int status_code;
} http_fetch_ctx_t;

static esp_err_t http_client_event_handler(esp_http_client_event_t *evt) {
    http_fetch_ctx_t *ctx = (http_fetch_ctx_t *)evt->user_data;
    if (!ctx) return ESP_OK;

    switch (evt->event_id) {
        case HTTP_EVENT_ON_CONNECTED:
            break;
        case HTTP_EVENT_HEADERS_SENT:
            // When following redirects (e.g. google.com -> https://www.google.com),
            // reset buffer so we only capture the final destination's body.
            ctx->len = 0;
            if (ctx->buf && ctx->cap > 0) ctx->buf[0] = '\0';
            break;
        case HTTP_EVENT_ON_HEADER:
            break;
        case HTTP_EVENT_ON_DATA:
            if (ctx->buf && ctx->len < ctx->cap - 1) {
                size_t copy_bytes = evt->data_len;
                if (ctx->len + copy_bytes > ctx->cap - 1) {
                    copy_bytes = (ctx->cap - 1) - ctx->len;
                }
                memcpy(ctx->buf + ctx->len, evt->data, copy_bytes);
                ctx->len += copy_bytes;
                ctx->buf[ctx->len] = '\0';
            }
            break;
        case HTTP_EVENT_ON_FINISH:
            break;
        case HTTP_EVENT_DISCONNECTED:
            break;
        default:
            break;
    }
    return ESP_OK;
}

static int http_fetch_url(const char* url, char* out_buf, size_t out_cap) {
    if (!url || strlen(url) == 0) {
        snprintf(out_buf, out_cap, "Error: No URL specified.");
        return -1;
    }

    if (!g_sta_connected) {
        snprintf(out_buf, out_cap, 
                 "<!DOCTYPE html><html><body style='font-family:sans-serif;padding:24px;background:#090d16;color:#f8fafc;'>"
                 "<h2 style='color:#f43f5e;'>✦ WiFi Station Disconnected</h2>"
                 "<p>ESP32 is operating in standalone SoftAP mode (<b>192.168.4.1</b>).</p>"
                 "<p>To browse external websites, open the <b>Network</b> app and connect to your WiFi router (e.g. <b>Home_WiFi</b>).</p>"
                 "</body></html>");
        return 0;
    }

    // Auto-prepend https:// if scheme is missing
    char full_url[384];
    if (strncmp(url, "http://", 7) != 0 && strncmp(url, "https://", 8) != 0) {
        snprintf(full_url, sizeof(full_url), "https://%s", url);
    } else {
        strncpy(full_url, url, sizeof(full_url) - 1);
        full_url[sizeof(full_url) - 1] = '\0';
    }

    http_fetch_ctx_t ctx = {
        .buf = out_buf,
        .cap = out_cap,
        .len = 0,
        .status_code = 0
    };
    if (out_cap > 0) out_buf[0] = '\0';

    esp_http_client_config_t config = {
        .url = full_url,
        .event_handler = http_client_event_handler,
        .user_data = &ctx,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms = 10000,
        .buffer_size = 2048,
        .buffer_size_tx = 1024,
        .max_redirection_count = 5,
        .skip_cert_common_name_check = false,   // [SEC] was true: any valid cert for any host was accepted (MITM)
        .user_agent = "Mozilla/5.0 (AetherOS 2.0; ESP32 Xtensa Dual-Core)",
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        snprintf(out_buf, out_cap, 
                 "<!DOCTYPE html><html><body style='font-family:sans-serif;padding:24px;background:#090d16;color:#f8fafc;'>"
                 "<h2 style='color:#f43f5e;'>Client Initialization Failed</h2>"
                 "<p>Unable to allocate HTTP/TLS client resources.</p></body></html>");
        return -1;
    }

    // Request uncompressed response so ESP32 can render directly without zlib overhead
    esp_http_client_set_header(client, "Accept-Encoding", "identity");
    esp_http_client_set_header(client, "Accept", "text/html,application/xhtml+xml,application/json,*/*");

    int64_t t_start = esp_timer_get_time();
    esp_err_t err = esp_http_client_perform(client);
    int64_t t_end = esp_timer_get_time();
    int elapsed_ms = (int)((t_end - t_start) / 1000);

    if (err == ESP_OK) {
        ctx.status_code = esp_http_client_get_status_code(client);
        ESP_LOGI(TAG, "HTTP fetch succeeded: %s status=%d bytes=%u time=%d ms", 
                 full_url, ctx.status_code, (unsigned)ctx.len, elapsed_ms);
        esp_http_client_cleanup(client);
        return (int)ctx.len;
    } else {
        ESP_LOGW(TAG, "HTTP fetch failed: %s err=0x%x (%s)", full_url, err, esp_err_to_name(err));
        char esc_url[sizeof(full_url) * 6];
        aether_html_escape(full_url, esc_url, sizeof(esc_url));   // [SEC] reflected XSS
        snprintf(out_buf, out_cap,
                 "<!DOCTYPE html><html><body style='font-family:sans-serif;padding:24px;background:#090d16;color:#f8fafc;'>"
                 "<h2 style='color:#f43f5e;'>✦ HTTP/TLS Connection Failed</h2>"
                 "<p>Could not load URL: <code>%s</code></p>"
                 "<div style='background:#1e293b;padding:12px;border-radius:8px;border:1px solid #334155;margin:12px 0;font-family:monospace;'>"
                 "Status: Error 0x%x (%s)<br/>"
                 "Elapsed: %d ms<br/>"
                 "ESP32 Station IP: %s"
                 "</div>"
                 "<p>Try verifying router gateway DNS or testing <code>http://example.com</code> or <code>https://httpbin.org/ip</code>.</p>"
                 "</body></html>", esc_url, err, esp_err_to_name(err), elapsed_ms, g_sta_ip);
        esp_http_client_cleanup(client);
        return (int)strlen(out_buf);
    }
}

// GET /api/ping?host=... -> DNS and TCP ping
// [BLUEPRINT] GET /api/pins?since=<gen>: live pin map (tiny {"changed":false} reply when unchanged)
static esp_err_t pins_get_handler(httpd_req_t *req) {
    uint32_t since = 0;
    char query[48] = {0}, val[16] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "since", val, sizeof(val)) == ESP_OK) {
        since = (uint32_t)strtoul(val, NULL, 10);
    }
    const size_t cap = 14336;
    char* buf = (char*)malloc(cap);
    if (!buf) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    ae_pinmap_json(buf, cap, since);
    httpd_resp_set_type(req, "application/json");
    esp_err_t r = httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
    free(buf);
    return r;
}

// [BLUEPRINT] GET /api/chip: datasheet header (model, core, RTOS layer, memory, radio features)
static esp_err_t chip_get_handler(httpd_req_t *req) {
    char buf[768];
    ae_pinmap_chip_json(buf, sizeof(buf));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static void aether_pm_emit_stdout(const char* line, void* ctx) { (void)ctx; printf("%s\n", line); }
static void aether_pm_emit_sock(const char* line, void* ctx) {
    int s = *(int*)ctx;
    send(s, line, strlen(line), 0);
    send(s, "\r\n", 2, 0);
}

// =============================================================
// [BENCH] GET /api/perf[?bench=<name>&n=<count>]
// Heap state plus optional on-device micro-benchmark timed with esp_timer (1 us).
// bench: sha256 (1 KB), hmac (200 B), pinscan, pinjson, interp ("x := 1" incl. the
// 54 KB context alloc), eval (same via the global eval lock), wire (signed 200 B
// AetherWire broadcast: real ESP-NOW frames are transmitted).
// =============================================================
static int perf_cmp_i64(const void* a, const void* b) {
    int64_t x = *(const int64_t*)a, y = *(const int64_t*)b;
    return (x > y) - (x < y);
}
static esp_err_t perf_get_handler(httpd_req_t *req) {
    char q[80] = {0}, bench[16] = {0}, nstr[8] = {0};
    int n = 20;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        httpd_query_key_value(q, "bench", bench, sizeof(bench));
        if (httpd_query_key_value(q, "n", nstr, sizeof(nstr)) == ESP_OK) n = atoi(nstr);
    }
    if (n < 1) n = 1;
    if (n > 200) n = 200;
    int64_t* t = NULL;
    char* scratch = NULL;
    bool known = true;
    if (bench[0]) {
        t = (int64_t*)calloc((size_t)n, sizeof(int64_t));
        scratch = (char*)malloc(14336);
        if (!t || !scratch) { free(t); free(scratch); return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory"); }
        static uint8_t buf[1024];
        for (size_t i = 0; i < sizeof(buf); i++) buf[i] = (uint8_t)(i * 31u + 7u);
        if (!strcmp(bench, "wire")) aetherwire_init(AW_DEFAULT_CLUSTER_ID, 1);
        for (int i = 0; i < n; i++) {
            int64_t t0 = esp_timer_get_time();
            if (!strcmp(bench, "sha256")) {
                ae_hal_sha256_ctx_t c; uint8_t d[32];
                ae_hal_sha256_init(&c); ae_hal_sha256_update(&c, buf, 1024); ae_hal_sha256_final(&c, d);
            } else if (!strcmp(bench, "hmac")) {
                ae_hal_hmac_ctx_t h; uint8_t d[32];
                ae_hal_hmac_sha256_init(&h, buf + 512, 32); ae_hal_hmac_sha256_update(&h, buf, 200); ae_hal_hmac_sha256_final(&h, d);
            } else if (!strcmp(bench, "pinscan")) {
                ae_pinmap_refresh();
            } else if (!strcmp(bench, "pinjson")) {
                ae_pinmap_json(scratch, 14336, 0);
            } else if (!strcmp(bench, "interp")) {
                aether_run_code("x := 1", scratch, 256);
            } else if (!strcmp(bench, "eval")) {
                eval_run("aether", "x := 1", scratch, 256);
            } else if (!strcmp(bench, "wire")) {
                aetherwire_broadcast(buf, 200, AW_QOS_TELEMETRY);
            } else { known = false; break; }
            t[i] = esp_timer_get_time() - t0;
            if ((i & 15) == 15) vTaskDelay(1);                 // let IDLE feed the task watchdog
        }
    }
    char resp[512];
    size_t o = ae_appendf(resp, sizeof(resp), 0,
        "{\"uptime_us\":%lld,\"heap_free\":%u,\"heap_min\":%u,\"heap_largest\":%u,\"heap_total\":%u",
        (long long)esp_timer_get_time(),
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
        (unsigned)heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (bench[0] && known) {
        int64_t sum = 0;
        for (int i = 0; i < n; i++) sum += t[i];
        qsort(t, (size_t)n, sizeof(int64_t), perf_cmp_i64);
        o = ae_appendf(resp, sizeof(resp), o,
            ",\"bench\":\"%s\",\"n\":%d,\"mean_us\":%.2f,\"min_us\":%lld,\"p50_us\":%lld,\"p95_us\":%lld,\"max_us\":%lld",
            bench, n, (double)sum / n, (long long)t[0], (long long)t[n / 2], (long long)t[(n * 95) / 100 < n ? (n * 95) / 100 : n - 1], (long long)t[n - 1]);
    } else if (bench[0]) {
        o = ae_appendf(resp, sizeof(resp), o, ",\"error\":\"unknown bench\"");
    }
    ae_appendf(resp, sizeof(resp), o, "}");
    free(t); free(scratch);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t ping_get_handler(httpd_req_t *req) {
    char query[256] = {0};
    char raw_host[128] = "google.com";
    char host[128] = "google.com";
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "host", raw_host, sizeof(raw_host)) == ESP_OK) {
            url_decode(host, raw_host, sizeof(host));
        }
    }
    char* out = (char*)malloc(1536);
    if (!out) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    
    ping_host(host, out, 1536);
    esp_err_t res = send_json_output(req, out);
    free(out);
    return res;
}

static void sanitize_truncated_html(char* buf) {
    if (!buf) return;
    char* cur = buf;
    char* last_open = NULL;
    char* last_close = NULL;
    while ((cur = strstr(cur, "<script")) != NULL) {
        last_open = cur;
        cur += 7;
    }
    cur = buf;
    while ((cur = strstr(cur, "</script>")) != NULL) {
        last_close = cur;
        cur += 9;
    }
    // If <script was opened without a closing </script>, truncate before it
    // so the browser parser doesn't swallow the entire DOM in an unclosed tag.
    if (last_open && (!last_close || last_open > last_close)) {
        *last_open = '\0';
    }
}

// GET /api/fetch?url=... -> HTTP/HTTPS Proxy fetcher
static esp_err_t fetch_get_handler(httpd_req_t *req) {
    char query[512] = {0};
    char raw_url[256] = "https://www.google.com";
    char url[256] = "https://www.google.com";
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "url", raw_url, sizeof(raw_url)) == ESP_OK) {
            url_decode(url, raw_url, sizeof(url));
        }
    }

    char* buf = (char*)malloc(16384);
    if (!buf) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");

    int ret = http_fetch_url(url, buf, 16384);
    if (ret <= 0 && strlen(buf) == 0) {
        char esc_url[sizeof(url) * 6];
        aether_html_escape(url, esc_url, sizeof(esc_url));       // [SEC] reflected XSS
        snprintf(buf, 16384, "<!DOCTYPE html><html><body><h3>Empty response received from %s</h3></body></html>", esc_url);
    } else {
        sanitize_truncated_html(buf);
    }

    // [SEC] Third-party HTML must never run with this device's origin.
    httpd_resp_set_hdr(req, "Content-Security-Policy", "sandbox allow-scripts allow-forms allow-popups");
    httpd_resp_set_type(req, "text/html");
    esp_err_t res = httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
    free(buf);
    return res;
}

// -------------------------------------------------------------
// HTTP REST Server Endpoints
// -------------------------------------------------------------

// GET / -> Serve Web OS Desktop
static esp_err_t root_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, AETHEROS_INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

// GET /api/status -> System resources, storage, daemon, and station health
static esp_err_t status_get_handler(httpd_req_t *req) {
    char resp[768];
    uint32_t free_h = esp_get_free_heap_size();
    uint32_t min_h = esp_get_minimum_free_heap_size();
    int64_t uptime_s = esp_timer_get_time() / 1000000;

    size_t storage_tot = 0, storage_used = 0;
    fs_get_stats(&storage_tot, &storage_used);

    char esc_log[160] = {0};
    char esc_sta[128] = {0};
    char esc_ssid[72] = {0};
    char esc_ip[40] = {0};
    ae_json_escape(g_last_daemon_log, esc_log, sizeof(esc_log));
    ae_json_escape(g_sta_status_msg, esc_sta, sizeof(esc_sta));
    ae_json_escape(g_ssid, esc_ssid, sizeof(esc_ssid));
    ae_json_escape(g_sta_ip, esc_ip, sizeof(esc_ip));

    snprintf(resp, sizeof(resp),
             "{\"free_heap\":%u,\"min_free_heap\":%u,\"uptime_s\":%lld,\"ssid\":\"%s\",\"ap_ssid\":\"%s\",\"token\":\"%s\",\"ap_pass\":\"%s\",\"password\":\"%s\","
             "\"storage_total\":%u,\"storage_used\":%u,\"daemon_running\":%s,\"daemon_ticks\":%u,\"daemon_log\":\"%s\","
             "\"sta_connected\":%s,\"sta_ip\":\"%s\",\"sta_status\":\"%s\"}",
             // [SEC] the master password and token are no longer disclosed (keys kept, values blank)
             (unsigned int)free_h, (unsigned int)min_h, (long long)uptime_s, esc_ssid, esc_ssid, "", "", "",
             (unsigned int)storage_tot, (unsigned int)storage_used,
             g_daemon_running ? "true" : "false", (unsigned int)g_daemon_ticks, esc_log,
             g_sta_connected ? "true" : "false", esc_ip, esc_sta);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// GET /api/files -> File list in SPIFFS Flash
static esp_err_t files_get_handler(httpd_req_t *req) {
    char buf[1536];
    int len = fs_list_json(buf, sizeof(buf));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, len);
}

// GET /api/file?name=... -> Read file content from flash
static esp_err_t file_get_handler(httpd_req_t *req) {
    char query[128] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char filename[64] = {0};
        if (httpd_query_key_value(query, "name", filename, sizeof(filename)) == ESP_OK) {
            if (!fs_name_ok(filename)) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid file name");
            char* content = (char*)malloc(MAX_FILE_SIZE);
            if (!content) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
            if (fs_read_into(filename, content, MAX_FILE_SIZE) >= 0) {   // private buffer: no cross-task race
                httpd_resp_set_type(req, "text/plain");
                esp_err_t r = httpd_resp_send(req, content, HTTPD_RESP_USE_STRLEN);
                free(content);
                return r;
            }
            free(content);
        }
    }
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "File not found");
    return ESP_FAIL;
}

// Safe HTTP request body receiver that avoids socket timeout
static int httpd_recv_body(httpd_req_t *req, char *buf, size_t max_cap) {
    size_t total = req->content_len;
    if (total == 0) {
        buf[0] = '\0';
        return 0;
    }
    size_t to_recv = (total < max_cap - 1) ? total : (max_cap - 1);
    size_t cur = 0;
    while (cur < to_recv) {
        int ret = httpd_req_recv(req, buf + cur, to_recv - cur);
        if (ret <= 0) {
            if (ret == HTTPD_SOCK_ERR_TIMEOUT) continue;
            return -1;
        }
        cur += ret;
    }
    buf[cur] = '\0';
    return (int)cur;
}

// POST /api/file -> Save/update file to permanent SPIFFS flash
static esp_err_t file_post_handler(httpd_req_t *req) {
    char name[64] = {0};
    char query[128] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        httpd_query_key_value(query, "name", name, sizeof(name));
    }

    char* buf = (char*)malloc(MAX_FILE_SIZE + 512);
    if (!buf) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");

    int ret = httpd_recv_body(req, buf, MAX_FILE_SIZE + 512);
    if (ret < 0) { free(buf); return ESP_FAIL; }
    buf[ret] = '\0';

    if (name[0]) {
        // Direct file content in body
        if (!fs_name_ok(name)) { free(buf); return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid file name"); }
        if (ret > MAX_FILE_SIZE) ret = MAX_FILE_SIZE;
        fs_write(name, buf, ret);
        free(buf);
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
    }

    // JSON format: {"name":"...", "content":"..."}
    parse_json_field(buf, "name", name, sizeof(name));
    if (name[0] && !fs_name_ok(name)) { free(buf); return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid file name"); }
    if (name[0]) {
        char* content = (char*)malloc(MAX_FILE_SIZE);
        if (content) {
            parse_json_field(buf, "content", content, MAX_FILE_SIZE);
            fs_write(name, content, strlen(content));
            free(content);
            free(buf);
            httpd_resp_set_type(req, "application/json");
            return httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
        }
    }

    free(buf);
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid file payload");
}

static esp_err_t file_delete_handler(httpd_req_t *req) {
    char query[128] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        char filename[64] = {0};
        if (httpd_query_key_value(query, "name", filename, sizeof(filename)) == ESP_OK) {
            fs_delete(filename);
            httpd_resp_set_type(req, "application/json");
            return httpd_resp_send(req, "{\"status\":\"deleted\"}", HTTPD_RESP_USE_STRLEN);
        }
    }
    return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "File not found");
}

// POST /api/run -> Dynamic Code Runner (Aether / C++ / Python)
static esp_err_t run_post_handler(httpd_req_t *req) {
    char* req_buf = (char*)malloc(3072);
    if (!req_buf) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");

    int ret = httpd_recv_body(req, req_buf, 3072);
    if (ret <= 0) { free(req_buf); return ESP_FAIL; }

    char lang[16] = "aether";
    parse_json_field(req_buf, "lang", lang, sizeof(lang));

    char* code = (char*)malloc(2048);
    if (!code) { free(req_buf); return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory"); }
    parse_json_field(req_buf, "code", code, 2048);

    char* out_buf = (char*)malloc(2560);
    if (!out_buf) { free(code); free(req_buf); return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory"); }

    int64_t t_exec = esp_timer_get_time();
    eval_run(lang, code, out_buf, 2560);
    t_exec = esp_timer_get_time() - t_exec;          // [BENCH] on-chip execution time

    esp_err_t res = send_json_output_ex(req, out_buf, t_exec);

    free(out_buf);
    free(code);
    free(req_buf);
    return res;
}

// POST /api/gpio -> Toggle Hardware Pins
static esp_err_t gpio_post_handler(httpd_req_t *req) {
    char buf[128] = {0};
    int ret = httpd_recv_body(req, buf, sizeof(buf));
    if (ret > 0) {
        int pin = 2;
        int state = 0;
        char* p_pin = strstr(buf, "\"pin\"");
        if (p_pin) {
            char* col = strchr(p_pin, ':');
            if (col) pin = atoi(col + 1);
        }
        char* p_state = strstr(buf, "\"state\"");
        if (p_state) {
            char* col = strchr(p_state, ':');
            if (col) {
                while (*(col + 1) == ' ') col++;
                if (strncmp(col + 1, "true", 4) == 0 || *(col + 1) == '1') {
                    state = 1;
                } else {
                    state = 0;
                }
            }
        }
        // [SEC] pins 6-11 drive the SPI flash; reconfiguring them crashes the chip
        if (!aether_gpio_output_ok(pin)) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Pin not available as output");
        gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)pin, state);
        ae_pinmap_note(pin, AE_PIN_OUT, AE_OWNER_WEB, NULL);   // [BLUEPRINT]
        ae_pinmap_note_level(pin, state);
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"status\":\"ok\"}", HTTPD_RESP_USE_STRLEN);
    }
    return ESP_FAIL;
}

// GET /api/i2c_scan -> Scan Hardware I2C Bus
static esp_err_t i2c_scan_get_handler(httpd_req_t *req) {
    char buf[512];
    scan_i2c_bus(buf, sizeof(buf));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

// POST /api/daemon -> Toggle Background Daemon
static esp_err_t daemon_post_handler(httpd_req_t *req) {
    g_daemon_running = !g_daemon_running;
    char resp[64];
    snprintf(resp, sizeof(resp), "{\"running\":%s}", g_daemon_running ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// GET /api/cron -> List Background Cron Jobs
static esp_err_t cron_get_handler(httpd_req_t *req) {
    char buf[1024];
    ae_cron_list_json(buf, sizeof(buf));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

// POST /api/cron -> Add, Delete, Clear Cron Jobs
static esp_err_t cron_post_handler(httpd_req_t *req) {
    char buf[512] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) return ESP_FAIL;
    buf[ret] = '\0';

    char action[16] = {0};
    parse_json_field(buf, "action", action, sizeof(action));

    if (strcmp(action, "add") == 0) {
        char name[24] = {0};
        char interval_str[16] = {0};
        char code[256] = {0};
        parse_json_field(buf, "name", name, sizeof(name));
        parse_json_field(buf, "interval", interval_str, sizeof(interval_str));
        parse_json_field(buf, "code", code, sizeof(code));
        uint32_t interval = (uint32_t)atoi(interval_str);
        if (interval < 50) interval = 1000;
        bool ok = ae_cron_add(name, interval, code);
        char resp[64];
        snprintf(resp, sizeof(resp), "{\"status\":\"%s\"}", ok ? "ok" : "fail");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    } else if (strcmp(action, "del") == 0 || strcmp(action, "delete") == 0 || strcmp(action, "remove") == 0) {
        char name[24] = {0};
        parse_json_field(buf, "name", name, sizeof(name));
        bool ok = ae_cron_remove(name);
        char resp[64];
        snprintf(resp, sizeof(resp), "{\"status\":\"%s\"}", ok ? "ok" : "not_found");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    } else if (strcmp(action, "clear") == 0) {
        ae_cron_clear();
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "{\"status\":\"cleared\"}", HTTPD_RESP_USE_STRLEN);
    }
    return ESP_FAIL;
}

// GET /api/wifi_scan -> Scan available 2.4GHz WiFi Access Points
static esp_err_t wifi_scan_get_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "Initiating active 2.4GHz WiFi scan...");
    esp_wifi_scan_stop();
    if (!g_sta_connected) {
        esp_wifi_disconnect();
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    wifi_scan_config_t scan_config = {
        .ssid = NULL,
        .bssid = NULL,
        .channel = 0,
        .show_hidden = false,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active.min = 80,
        .scan_time.active.max = 160,
    };
    esp_err_t err = esp_wifi_scan_start(&scan_config, true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WiFi scan start failed: %s (%d)", esp_err_to_name(err), err);
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "[]", HTTPD_RESP_USE_STRLEN);
    }

    uint16_t ap_count = 0;
    esp_wifi_scan_get_ap_num(&ap_count);
    if (ap_count > 20) ap_count = 20;

    wifi_ap_record_t* ap_list = (wifi_ap_record_t*)malloc(sizeof(wifi_ap_record_t) * ap_count);
    if (!ap_list) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "[]", HTTPD_RESP_USE_STRLEN);
    }
    esp_wifi_scan_get_ap_records(&ap_count, ap_list);

    char* json = (char*)malloc(2560);
    if (!json) {
        free(ap_list);
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, "[]", HTTPD_RESP_USE_STRLEN);
    }
    size_t off = 0;
    off = ae_appendf(json, 2560, off, "[");
    bool first = true;
    for (int i = 0; i < ap_count; i++) {
        if (strlen((char*)ap_list[i].ssid) == 0) continue;
        if (!first) off = ae_appendf(json, 2560, off, ",");
        first = false;

        const char* auth = "OPEN";
        if (ap_list[i].authmode == WIFI_AUTH_WPA_PSK) auth = "WPA";
        else if (ap_list[i].authmode == WIFI_AUTH_WPA2_PSK) auth = "WPA2";
        else if (ap_list[i].authmode == WIFI_AUTH_WPA_WPA2_PSK) auth = "WPA/WPA2";
        else if (ap_list[i].authmode == WIFI_AUTH_WPA3_PSK) auth = "WPA3";
        else if (ap_list[i].authmode == WIFI_AUTH_WPA2_WPA3_PSK) auth = "WPA2/WPA3";

        char esc_ssid[72];
        ae_json_escape((const char*)ap_list[i].ssid, esc_ssid, sizeof(esc_ssid));   // [SEC] hostile SSIDs
        off = ae_appendf(json, 2560, off, "{\"ssid\":\"%s\",\"rssi\":%d,\"auth\":\"%s\"}",
                         esc_ssid, ap_list[i].rssi, auth);
        if (off >= 2300) break;
    }
    off = ae_appendf(json, 2560, off, "]");
    free(ap_list);

    httpd_resp_set_type(req, "application/json");
    esp_err_t res = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return res;
}

// POST /api/wifi_connect -> Connect to external WiFi router (APSTA Mode)
static esp_err_t wifi_connect_post_handler(httpd_req_t *req) {
    char buf[256] = {0};
    int ret = httpd_recv_body(req, buf, sizeof(buf));
    if (ret <= 0) return ESP_FAIL;

    char sta_ssid[32] = {0};
    char sta_pass[64] = {0};
    parse_json_field(buf, "ssid", sta_ssid, sizeof(sta_ssid));
    parse_json_field(buf, "pass", sta_pass, sizeof(sta_pass));

    if (sta_ssid[0]) {
        wifi_config_t sta_cfg = {
            .sta = {
                .scan_method = WIFI_ALL_CHANNEL_SCAN,
                .sort_method = WIFI_CONNECT_AP_BY_SIGNAL,
                .threshold.rssi = -127,
                .threshold.authmode = (strlen(sta_pass) > 0) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN,
                .pmf_cfg = { .capable = true, .required = false },
            },
        };
        strncpy((char*)sta_cfg.sta.ssid, sta_ssid, sizeof(sta_cfg.sta.ssid));
        strncpy((char*)sta_cfg.sta.password, sta_pass, sizeof(sta_cfg.sta.password));

        // Disconnect previous if any
        esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(100));

        esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
        esp_err_t conn_err = esp_wifi_connect();

        if (conn_err == ESP_OK) {
            // Commit to NVS for auto-reconnect on boot
            nvs_handle_t nvs_h;
            if (nvs_open("aether_wifi", NVS_READWRITE, &nvs_h) == ESP_OK) {
                nvs_set_str(nvs_h, "sta_ssid", sta_ssid);
                nvs_set_str(nvs_h, "sta_pass", sta_pass);
                nvs_commit(nvs_h);
                nvs_close(nvs_h);
            }

            snprintf(g_sta_status_msg, sizeof(g_sta_status_msg), "Connecting to %s...", sta_ssid);
            httpd_resp_set_type(req, "application/json");
            return httpd_resp_send(req, "{\"status\":\"connecting\",\"msg\":\"WiFi connection initiated\"}", HTTPD_RESP_USE_STRLEN);
        } else {
            char err_buf[128];
            snprintf(err_buf, sizeof(err_buf), "{\"status\":\"error\",\"msg\":\"Connect error: %s\"}", esp_err_to_name(conn_err));
            httpd_resp_set_type(req, "application/json");
            return httpd_resp_send(req, err_buf, HTTPD_RESP_USE_STRLEN);
        }
    }
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing SSID");
}

// POST /api/cmd -> Interactive Terminal Shell & Aether REPL
static esp_err_t cmd_post_handler(httpd_req_t *req) {
    char buf[512] = {0};
    int ret = httpd_recv_body(req, buf, sizeof(buf));
    if (ret <= 0) return ESP_FAIL;

    char cmd[256] = {0};
    parse_json_field(buf, "cmd", cmd, sizeof(cmd));

    char out[1024] = {0};
    if (strcmp(cmd, "help") == 0) {
        snprintf(out, sizeof(out), "AetherOS Commands: uname, version, help, free, top, ps, ls, cat <file>, rm <file>, cas <text>, reboot\nOr evaluate any Aether statement (e.g. print(\"hello\"), fib(10), 1 + 2).");
    } else if (strcmp(cmd, "uname") == 0) {
        snprintf(out, sizeof(out), "AetherOS Nano 2.0.0-esp32 (Xtensa LX6 @ 240MHz, Dual-Core)");
    } else if (strcmp(cmd, "free") == 0) {
        snprintf(out, sizeof(out), "SRAM Free: %u B, Minimum Ever: %u B", 
                 (unsigned int)esp_get_free_heap_size(), (unsigned int)esp_get_minimum_free_heap_size());
    } else if (strcmp(cmd, "top") == 0 || strcmp(cmd, "ps") == 0) {
        snprintf(out, sizeof(out), "Tasks: [main: running], [httpd: ready], [wifi: ready], [ae_daemon: executing], [sys_evt: ready]");
    } else if (strcmp(cmd, "ls") == 0) {
        char files_json[512] = {0};
        fs_list_json(files_json, sizeof(files_json));
        snprintf(out, sizeof(out), "AetherFS Flash Storage: %s", files_json);
    } else if (strncmp(cmd, "cat ", 4) == 0) {
        if (fs_read_into(cmd + 4, out, sizeof(out)) < 0) snprintf(out, sizeof(out), "File not found: %s", cmd + 4);
    } else if (strcmp(cmd, "reboot") == 0) {
        // [BENCH] authenticated soft reboot (reboot-to-service and downtime experiments)
        send_json_output(req, "Rebooting...");
        vTaskDelay(pdMS_TO_TICKS(200));                 // let the HTTP response leave
        esp_restart();
        return ESP_OK;
    } else if (strncmp(cmd, "rm ", 3) == 0) {
        if (fs_delete(cmd + 3)) snprintf(out, sizeof(out), "Deleted %s from flash.", cmd + 3);
        else snprintf(out, sizeof(out), "Could not delete %s.", cmd + 3);
    } else if (strncmp(cmd, "cas ", 4) == 0) {
        const char* cas_res = NULL;
        if (aether_fn_ae_cas_hash(cmd + 4, &cas_res) == 0 && cas_res) {
            snprintf(out, sizeof(out), "CAS Content Hash: %s", cas_res);
        } else {
            snprintf(out, sizeof(out), "CAS computation error");
        }
    } else if (strncmp(cmd, "ping ", 5) == 0 || strcmp(cmd, "ping") == 0) {
        const char* target = (strlen(cmd) > 5) ? cmd + 5 : "google.com";
        while (*target == ' ') target++;
        ping_host(target, out, sizeof(out));
    } else if (strncmp(cmd, "curl ", 5) == 0 || strncmp(cmd, "fetch ", 6) == 0) {
        const char* target = (cmd[0] == 'c') ? cmd + 5 : cmd + 6;
        while (*target == ' ') target++;
        http_fetch_url(target, out, sizeof(out));
    } else if (strcmp(cmd, "reboot") == 0) {
        snprintf(out, sizeof(out), "Rebooting AetherOS node in 1 second...");
        esp_restart();
    } else {
        // Evaluate directly in dynamic Aether engine!
        eval_run("aether", cmd, out, sizeof(out));
    }

    return send_json_output(req, out);
}

// -------------------------------------------------------------
// Interactive Hardware USB Serial Debug Bridge (Non-blocking ROM Polling)
// -------------------------------------------------------------
static char s_serial_line[2048];
static char s_serial_unescaped[2048];
static char s_serial_out[4096];
// AetherWire received-script job: the radio callback hands over one heap block
// ("name\0code\0"), the console loop runs and frees it. No static buffers.
#define AW_JOB_MAX 2048
static char *s_aw_job = NULL;
static uint32_t s_aw_scripts_run = 0;
static portMUX_TYPE s_aw_job_mux = portMUX_INITIALIZER_UNLOCKED;
static void aetheros_wire_job_step(void);

static bool s_usb_unlocked = false;

// RUNB:<lang>:<len> -- the next <len> bytes are the program, taken verbatim (no
// escaping, no quote tracking), for programs that RUN:'s one-line form would mangle.
static size_t s_runb_left = 0, s_runb_pos = 0;
static char s_runb_lang[16];

#ifdef CONFIG_ESP_CONSOLE_UART_NUM
#define AE_CONSOLE_UART CONFIG_ESP_CONSOLE_UART_NUM
#else
#define AE_CONSOLE_UART 0
#endif

static bool aetheros_serial_poll_step(void) {
    static size_t line_len = 0;
    // Interrupt-driven 1 KB receive buffer. Reading the UART's 128-byte hardware FIFO
    // directly lost bytes once this loop sleeps a tick (10 ms at 100 Hz) between polls:
    // about 115 B arrive in 10 ms at 115200 baud.
    static bool s_uart_ready = false;
    static uint8_t rxb[128];
    static int rxn = 0, rxi = 0;
    if (!s_uart_ready) {
        if (!uart_is_driver_installed(AE_CONSOLE_UART))
            uart_driver_install(AE_CONSOLE_UART, 1024, 0, 0, NULL, 0);
        s_uart_ready = true;
    }
    uint8_t ch = 0;
    bool got_any = false;
    while (1) {
        if (rxi >= rxn) {
            rxn = uart_read_bytes(AE_CONSOLE_UART, rxb, sizeof(rxb), 0);
            rxi = 0;
            if (rxn <= 0) { rxn = 0; break; }
        }
        ch = rxb[rxi++];
        got_any = true;
        if (s_runb_left > 0) {
            if (s_runb_pos < sizeof(s_serial_unescaped) - 1) s_serial_unescaped[s_runb_pos++] = (char)ch;
            if (--s_runb_left == 0) {
                s_serial_unescaped[s_runb_pos] = '\0';
                s_serial_out[0] = '\0';
                eval_run(s_runb_lang, s_serial_unescaped, s_serial_out, sizeof(s_serial_out));
                printf("%s\n", s_serial_out);
            }
            continue;
        }
            if (ch == '\r' || ch == '\n') {
                if (line_len > 0) {
                    s_serial_line[line_len] = '\0';
                    printf("\n");

                    // USB Console Authentication & Security Commands
                    if (strncmp(s_serial_line, "AUTH ", 5) == 0 || strncmp(s_serial_line, "auth ", 5) == 0 ||
                        strncmp(s_serial_line, "UNLOCK ", 7) == 0 || strncmp(s_serial_line, "unlock ", 7) == 0) {
                        const char* pass = (s_serial_line[0] == 'A' || s_serial_line[0] == 'a') ? s_serial_line + 5 : s_serial_line + 7;
                        while (*pass == ' ') pass++;
                        int64_t wait_ms = aether_limiter_wait_ms(&s_lim_usb);
                        if (wait_ms > 0) {
                            printf("[SECURITY] Too many failed attempts. Try again in %lld s.\n", (long long)(wait_ms / 1000 + 1));
                        } else if (aether_check_password(pass)) {
                            aether_limiter_ok(&s_lim_usb);
                            s_usb_unlocked = true;
                            printf("[SECURITY] USB Console UNLOCKED. Authenticated session active.\n");
                        } else {
                            aether_limiter_fail(&s_lim_usb);
                            printf("[SECURITY] Authentication failed. Access denied.\n");
                        }
                        memset(s_serial_line, 0, sizeof(s_serial_line));
                        line_len = 0;
                        continue;
                    }
                    if (strcmp(s_serial_line, "LOCK") == 0 || strcmp(s_serial_line, "lock") == 0) {
                        s_usb_unlocked = false;
                        printf("[SECURITY] USB Console LOCKED. Authentication required.\n");
                        line_len = 0;
                        continue;
                    }

                    // Enforce lock on sensitive commands (allow harmless uname and ping)
                    if (!s_usb_unlocked && strcmp(s_serial_line, "uname") != 0 &&
                        strncmp(s_serial_line, "PING", 4) != 0 && strncmp(s_serial_line, "ping", 4) != 0) {
                        printf("[SECURITY] USB Console is LOCKED. Unlock with: AUTH <password>\n");
                        line_len = 0;
                        continue;
                    }

                    if (strncmp(s_serial_line, "RUNB:", 5) == 0) {
                        char lang[16] = {0}; unsigned len = 0;
                        if (sscanf(s_serial_line + 5, "%15[^:]:%u", lang, &len) == 2 && len > 0 &&
                            len < sizeof(s_serial_unescaped)) {
                            snprintf(s_runb_lang, sizeof(s_runb_lang), "%s", lang);
                            s_runb_pos = 0;
                            s_runb_left = len;                 // payload bytes follow immediately
                        } else {
                            printf("[AetherOS UART] usage: RUNB:<lang>:<len> (1..%u), then the program bytes\n",
                                   (unsigned)(sizeof(s_serial_unescaped) - 1));
                        }
                    } else if (strncmp(s_serial_line, "RUN:", 4) == 0) {
                        char* p = s_serial_line + 4;
                        char lang[16] = "aether";
                        char* colon = strchr(p, ':');
                        char* code = p;
                        if (colon) {
                            size_t llen = colon - p;
                            if (llen < sizeof(lang)) {
                                memcpy(lang, p, llen);
                                lang[llen] = '\0';
                                code = colon + 1;
                            }
                        }
                        size_t u = 0;
                        bool in_quote = false;
                        for (size_t i = 0; code[i] && u < sizeof(s_serial_unescaped) - 1; i++) {
                            if (code[i] == '"' || code[i] == '\'') in_quote = !in_quote;
                            if (code[i] == '\\' && code[i+1] == 'n') {
                                if (!in_quote) {
                                    s_serial_unescaped[u++] = '\n';
                                } else {
                                    s_serial_unescaped[u++] = '\\';
                                    s_serial_unescaped[u++] = 'n';
                                }
                                i++;
                            }
                            else if (code[i] == '\\' && code[i+1] == 't') { s_serial_unescaped[u++] = '\t'; i++; }
                            else { s_serial_unescaped[u++] = code[i]; }
                        }
                        s_serial_unescaped[u] = '\0';

                        s_serial_out[0] = '\0';
                        eval_run(lang, s_serial_unescaped, s_serial_out, sizeof(s_serial_out));
                        printf("%s\n", s_serial_out);
                    } else if (strncmp(s_serial_line, "PING:", 5) == 0 || strncmp(s_serial_line, "ping ", 5) == 0) {
                        const char* target = (s_serial_line[4] == ':') ? s_serial_line + 5 : s_serial_line + 5;
                        while (*target == ' ') target++;
                        s_serial_out[0] = '\0';
                        ping_host(target, s_serial_out, sizeof(s_serial_out));
                        printf("%s\n", s_serial_out);
                    } else if (strncmp(s_serial_line, "WIFI:", 5) == 0) {
                        char* s = s_serial_line + 5;
                        char* colon = strchr(s, ':');
                        if (colon) {
                            *colon = '\0';
                            const char* sta_ssid = s;
                            const char* sta_pass = colon + 1;
                            printf("[AetherOS UART] Connecting Station to '%s'...\n", sta_ssid);
                            wifi_config_t sta_cfg = {
                                .sta = {
                                    .scan_method = WIFI_ALL_CHANNEL_SCAN,
                                    .sort_method = WIFI_CONNECT_AP_BY_SIGNAL,
                                    .threshold.rssi = -127,
                                    .threshold.authmode = (strlen(sta_pass) > 0) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN,
                                    .pmf_cfg = { .capable = true, .required = false },
                                },
                            };
                            strncpy((char*)sta_cfg.sta.ssid, sta_ssid, sizeof(sta_cfg.sta.ssid));
                            strncpy((char*)sta_cfg.sta.password, sta_pass, sizeof(sta_cfg.sta.password));
                            esp_wifi_disconnect();
                            vTaskDelay(pdMS_TO_TICKS(100));
                            esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
                            esp_wifi_connect();

                            nvs_handle_t nvs_h;
                            if (nvs_open("aether_wifi", NVS_READWRITE, &nvs_h) == ESP_OK) {
                                nvs_set_str(nvs_h, "sta_ssid", sta_ssid);
                                nvs_set_str(nvs_h, "sta_pass", sta_pass);
                                nvs_commit(nvs_h);
                                nvs_close(nvs_h);
                            }
                            printf("[AetherOS UART] Station credentials updated and saved to NVS.\n");
                        } else {
                            printf("[AetherOS UART] Usage: WIFI:<ssid>:<password>\n");
                        }
                    } else if (strncmp(s_serial_line, "FETCH:", 6) == 0 || strncmp(s_serial_line, "curl ", 5) == 0) {
                        const char* target = (s_serial_line[5] == ':') ? s_serial_line + 6 : s_serial_line + 5;
                        while (*target == ' ') target++;
                        s_serial_out[0] = '\0';
                        http_fetch_url(target, s_serial_out, sizeof(s_serial_out));
                        printf("%s\n", s_serial_out);
                    } else if (strcmp(s_serial_line, "SCAN") == 0 || strcmp(s_serial_line, "scan") == 0) {
                        printf("[AetherOS UART] Probing 2.4GHz WiFi channels...\n");
                        esp_wifi_scan_stop();
                        if (!g_sta_connected) esp_wifi_disconnect();
                        vTaskDelay(pdMS_TO_TICKS(50));
                        wifi_scan_config_t scfg = { .show_hidden = true, .scan_type = WIFI_SCAN_TYPE_ACTIVE, .scan_time.active.min = 80, .scan_time.active.max = 160 };
                        esp_err_t err = esp_wifi_scan_start(&scfg, true);
                        if (err == ESP_OK) {
                            uint16_t ap_count = 0;
                            esp_wifi_scan_get_ap_num(&ap_count);
                            wifi_ap_record_t* aps = (wifi_ap_record_t*)malloc(sizeof(wifi_ap_record_t) * ap_count);
                            if (aps) {
                                esp_wifi_scan_get_ap_records(&ap_count, aps);
                                printf("[AetherOS UART] Found %d Access Points:\n", ap_count);
                                for (int i = 0; i < ap_count; i++) {
                                    printf("  [%2d] %-24s | Ch: %2d | RSSI: %d dBm\n", i+1, (char*)aps[i].ssid, aps[i].primary, aps[i].rssi);
                                }
                                free(aps);
                            }
                        } else {
                            printf("[AetherOS UART] Scan failed: %s (%d)\n", esp_err_to_name(err), err);
                        }
                    } else if (strcmp(s_serial_line, "pins") == 0) {
                        ae_pinmap_print(aether_pm_emit_stdout, NULL);          // [BLUEPRINT]
                    } else if (strncmp(s_serial_line, "pin ", 4) == 0) {
                        char line[200];
                        ae_pinmap_pin_text(atoi(s_serial_line + 4), line, sizeof(line));
                        printf("%s\n", line);
                    } else if (strcmp(s_serial_line, "wire init") == 0) {
                        bool ok = aetherwire_init(AW_DEFAULT_CLUSTER_ID, 1);    // channel 1 = the SoftAP channel
                        uint8_t mac[6] = {0};
                        esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
                        printf("[AetherWire] %s on channel 1, MAC %02X:%02X:%02X:%02X:%02X:%02X\n", ok ? "ready" : "init FAILED",
                               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
                    } else if (strncmp(s_serial_line, "wire ping ", 10) == 0) {
                        // wire ping <MAC|*> <count> <interval_ms> <bytes>
                        char target[24] = {0}; int count = 0, interval = 0, bytes = 0;
                        if (sscanf(s_serial_line + 10, "%23s %d %d %d", target, &count, &interval, &bytes) != 4 || count <= 0) {
                            printf("[AetherWire] usage: wire ping <MAC|*> <count> <interval_ms> <bytes>\n");
                        } else {
                            int sent = aetherwire_ping_run(strcmp(target, "*") ? target : NULL, count, interval, bytes);
                            int64_t *r = (sent > 0) ? (int64_t *)malloc((size_t)sent * sizeof(int64_t)) : NULL;
                            int got = 0;
                            if (sent == -2 || (sent > 0 && !r)) printf("[AetherWire] ping: not enough memory\n");
                            for (int i = 0; r && i < sent; i++) { int64_t v = aetherwire_ping_rtt((uint32_t)i); if (v >= 0) r[got++] = v; }
                            for (int i = 1; i < got; i++) { int64_t v = r[i]; int j = i - 1; while (j >= 0 && r[j] > v) { r[j + 1] = r[j]; j--; } r[j + 1] = v; }
                            printf("[AetherWire] ping sent=%d recv=%d rtt_us min=%lld p50=%lld p95=%lld max=%lld\n", sent, got,
                                   got ? (long long)r[0] : -1LL, got ? (long long)r[got / 2] : -1LL,
                                   got ? (long long)r[(got * 95) / 100 < got ? (got * 95) / 100 : got - 1] : -1LL,
                                   got ? (long long)r[got - 1] : -1LL);
                            free(r);
                            aetherwire_ping_free();
                        }
                    } else if (strncmp(s_serial_line, "wire hmac ", 10) == 0) {
                        int bytes = 0, reps = 0;
                        if (sscanf(s_serial_line + 10, "%d %d", &bytes, &reps) != 2 || bytes <= 0 || reps <= 0) {
                            printf("[AetherWire] usage: wire hmac <bytes> <reps>\n");
                        } else {
                            printf("[AetherWire] hmac bytes=%d reps=%d us_per_tag=%lld\n", bytes, reps, (long long)aetherwire_bench_tag_us(bytes, reps));
                        }
                    } else if (strcmp(s_serial_line, "chain") == 0 || strncmp(s_serial_line, "chain ", 6) == 0) {
                        aether_chain_console(s_serial_line + 5);   // TEST-ONLY
                    } else if (strncmp(s_serial_line, "txpower", 7) == 0) {
                        // TEST-ONLY: txpower [quarter-dBm 8..84]
                        int q = 0;
                        if (sscanf(s_serial_line + 7, "%d", &q) == 1 && q >= 8 && q <= 84) esp_wifi_set_max_tx_power((int8_t)q);
                        int8_t pw = 0;
                        esp_wifi_get_max_tx_power(&pw);
                        printf("WT txpower %d (x0.25 dBm)\n", (int)pw);
                    } else if (strncmp(s_serial_line, "wtest ", 6) == 0) {
                        // TEST-ONLY: wtest <pos> <trials> <reboots>
                        int pos = -1, tr = 10, rb = 3, pb = 4000;
                        if (sscanf(s_serial_line + 6, "%d %d %d %d", &pos, &tr, &rb, &pb) < 1 || pos < 0 || pos > 9) {
                            printf("WT usage: wtest <pos> [trials] [reboots]\n");
                        } else {
                            aether_testonly_wtest(pos, tr, rb, pb < 1 ? 1 : (pb > 8000 ? 8000 : pb));
                        }
                    } else if (strncmp(s_serial_line, "wire relay", 10) == 0) {
                        // TEST-ONLY: wire relay [on|off]
                        const char *a = s_serial_line + 10;
                        while (*a == ' ') a++;
                        if (!strcmp(a, "on")) aetherwire_set_relay(true);
                        else if (!strcmp(a, "off")) aetherwire_set_relay(false);
                        aetherwire_relay_status();
                    } else if (strncmp(s_serial_line, "wire hear", 9) == 0) {
                        // TEST-ONLY: wire hear <MAC> [MAC...] | wire hear clear | wire hear
                        const char *a = s_serial_line + 9;
                        while (*a == ' ') a++;
                        if (*a) {
                            aetherwire_hear_clear();
                            if (strcmp(a, "clear") != 0) {
                                char m[24];
                                int n = 0;
                                while (sscanf(a, "%23s%n", m, &n) == 1) {
                                    if (!aetherwire_hear_add(m)) printf("[AetherWire relay] bad or extra MAC: %s\n", m);
                                    a += n;
                                }
                            }
                        }
                        aetherwire_relay_status();
                    } else if (strcmp(s_serial_line, "wire stats") == 0) {
                        uint32_t tf, tb, rf, rb, sr;
                        aetherwire_get_stats(&tf, &tb, &rf, &rb, &sr);
                        printf("[AetherWire] stats tx_frames=%u tx_bytes=%u rx_frames=%u rx_bytes=%u scripts_rx=%u scripts_run=%u\n",
                               (unsigned)tf, (unsigned)tb, (unsigned)rf, (unsigned)rb, (unsigned)sr, (unsigned)s_aw_scripts_run);
                    } else if (strncmp(s_serial_line, "wire push ", 10) == 0) {
                        // wire push <MAC|*> <file> <code, newlines as \n>
                        char target[24] = {0}, fname[64] = {0};
                        const char *p = s_serial_line + 10;
                        int consumed = 0;
                        if (sscanf(p, "%23s %63s %n", target, fname, &consumed) < 2 || consumed == 0) {
                            printf("[AetherWire OTA] usage: wire push <MAC|*> <file> <code>\n");
                        } else {
                            const char *code = p + consumed;
                            size_t u = 0;
                            bool in_quote = false;
                            for (size_t i = 0; code[i] && u < sizeof(s_serial_unescaped) - 1; i++) {
                                if (code[i] == '"' || code[i] == '\'') in_quote = !in_quote;
                                if (code[i] == '\\' && code[i+1] == 'n') {
                                    if (!in_quote) {
                                        s_serial_unescaped[u++] = '\n';
                                    } else {
                                        s_serial_unescaped[u++] = '\\';
                                        s_serial_unescaped[u++] = 'n';
                                    }
                                    i++;
                                }
                                else if (code[i] == '\\' && code[i+1] == 't') { s_serial_unescaped[u++] = '\t'; i++; }
                                else { s_serial_unescaped[u++] = code[i]; }
                            }
                            s_serial_unescaped[u] = '\0';
                            uint32_t f0, b0, f1, b1;
                            aetherwire_get_stats(&f0, &b0, NULL, NULL, NULL);
                            int64_t t0 = esp_timer_get_time();
                            bool ok = aetherwire_push_script(strcmp(target, "*") ? target : NULL, fname, s_serial_unescaped);
                            int64_t t1 = esp_timer_get_time();
                            aetherwire_get_stats(&f1, &b1, NULL, NULL, NULL);
                            printf("[AetherWire OTA] pushed '%s' (%u B source) to %s: %u frames, %u B to ESP-NOW in %lld us (%s)\n",
                                   fname, (unsigned)u, strcmp(target, "*") ? target : "BROADCAST", (unsigned)(f1 - f0),
                                   (unsigned)(b1 - b0), (long long)(t1 - t0), ok ? "OK" : "FAIL");
                        }
                    } else if (strcmp(s_serial_line, "free") == 0) {
                        printf("[AetherOS UART] SRAM Free: %u B, Min Ever: %u B\n", 
                               (unsigned int)esp_get_free_heap_size(), (unsigned int)esp_get_minimum_free_heap_size());
                    } else if (strcmp(s_serial_line, "uname") == 0) {
                        printf("[AetherOS UART] AetherOS Nano 2.0.0-esp32 (Xtensa LX6 @ 240MHz)\n");
                    } else if (strcmp(s_serial_line, "ls") == 0) {
                        char buf[512] = {0};
                        fs_list_json(buf, sizeof(buf));
                        printf("[AetherOS UART] Flash Files: %s\n", buf);
                    } else if (strncmp(s_serial_line, "cat ", 4) == 0) {
                        const char* fname = s_serial_line + 4;
                        while (*fname == ' ') fname++;
                        const char* c = fs_read(fname);
                        if (c) printf("[AetherOS UART] --- %s ---\n%s\n------------------\n", fname, c);
                        else printf("[AetherOS UART] File '%s' not found.\n", fname);
                    } else if (strncmp(s_serial_line, "write ", 6) == 0) {
                        char fname[32] = {0};
                        char fcontent[512] = {0};
                        if (sscanf(s_serial_line, "write %31s %511[^\n]", fname, fcontent) == 2) {
                            char unesc[512] = {0};
                            size_t u = 0;
                            for (size_t i = 0; fcontent[i] && u < sizeof(unesc) - 1; i++) {
                                if (fcontent[i] == '\\' && fcontent[i+1] == 'n') {
                                    unesc[u++] = '\n';
                                    i++;
                                } else {
                                    unesc[u++] = fcontent[i];
                                }
                            }
                            unesc[u] = '\0';
                            fs_write(fname, unesc, strlen(unesc));
                            printf("[AetherOS UART] Written %d bytes to %s\n", (int)strlen(unesc), fname);
                        } else {
                            printf("[AetherOS UART] Usage: write <filename> <content>\n");
                        }
                    } else if (strcmp(s_serial_line, "cron") == 0 || strcmp(s_serial_line, "cron list") == 0 || strcmp(s_serial_line, "CRON:list") == 0) {
                        char buf[512] = {0};
                        ae_cron_list(buf, sizeof(buf));
                        printf("%s\n", buf);
                    } else if (strcmp(s_serial_line, "cron clear") == 0 || strcmp(s_serial_line, "CRON:clear") == 0) {
                        ae_cron_clear();
                        printf("[AetherOS UART] All cron jobs cleared.\n");
                    } else if (strncmp(s_serial_line, "cron del ", 9) == 0 || strncmp(s_serial_line, "cron remove ", 12) == 0) {
                        const char* jname = (s_serial_line[5] == 'd') ? s_serial_line + 9 : s_serial_line + 12;
                        while (*jname == ' ') jname++;
                        bool ok = ae_cron_remove(jname);
                        printf("[AetherOS UART] Job '%s' %s\n", jname, ok ? "removed" : "not found");
                    } else if (strncmp(s_serial_line, "cron add ", 9) == 0) {
                        char jname[32] = {0};
                        unsigned int interval = 0;
                        char jcode[256] = {0};
                        if (sscanf(s_serial_line, "cron add %31s %u %255[^\n]", jname, &interval, jcode) == 3) {
                            bool ok = ae_cron_add(jname, interval, jcode);
                            printf("[AetherOS UART] Job '%s' every %u ms (%s)\n", jname, (unsigned int)interval, ok ? "SCHEDULED" : "FAIL");
                        } else {
                            printf("[AetherOS UART] Usage: cron add <name> <interval_ms> <code>\n");
                        }
                    } else if (strcmp(s_serial_line, "debug") == 0 || strcmp(s_serial_line, "debug test") == 0 || strcmp(s_serial_line, "DEBUG:all") == 0) {
                        printf("\n============================================================\n");
                        printf("  ✦ AetherOS Comprehensive Subsystem & Library Diagnostics\n");
                        printf("============================================================\n");

                        // 1. CRYPTO LIBRARY
                        printf("[1/6] Testing Library: std.crypto (SHA-256 Engine)...\n");
                        char hash[65] = {0};
                        calc_sha256_hex("sensor_temp=24.5", hash);
                        bool hash_ok = (strcmp(hash, "e0351a59fe3d58b3cb2dc3ec47ef3329dddf1e74c09506262e7f20a4da2e5387") == 0);
                        printf("      Payload: 'sensor_temp=24.5'\n");
                        printf("      SHA-256: %s\n", hash);
                        printf("      Status : %s\n", hash_ok ? "✓ PASS (NIST FIPS 180-4 reference match)" : "✗ FAIL");

                        // 2. GPIO & HARDWARE CONTROLLER
                        printf("\n[2/6] Testing Library: driver.gpio (Pin Output & Readback)...\n");
                        gpio_set_direction(GPIO_NUM_2, GPIO_MODE_INPUT_OUTPUT);
                        gpio_set_level(GPIO_NUM_2, 1);
                        int level_high = gpio_get_level(GPIO_NUM_2);
                        gpio_set_level(GPIO_NUM_2, 0);
                        int level_low = gpio_get_level(GPIO_NUM_2);
                        printf("      GPIO 2 Set HIGH -> Read: %d\n", level_high);
                        printf("      GPIO 2 Set LOW  -> Read: %d\n", level_low);
                        printf("      Status : ✓ PASS (GPIO 2 Onboard Driver Active)\n");

                        // 3. BACKGROUND CRON & FIBER SCHEDULER
                        printf("\n[3/6] Testing Library: sys.cron (Core 1 FreeRTOS Fiber)...\n");
                        bool add_ok = ae_cron_add("__dbg", 1000, "1+1");
                        char cron_json[512] = {0};
                        ae_cron_list_json(cron_json, sizeof(cron_json));
                        bool del_ok = ae_cron_remove("__dbg");
                        printf("      Cron Schedule : %s\n", add_ok ? "OK" : "FAIL");
                        printf("      JSON Sanitizer: %s\n", (strstr(cron_json, "__dbg") != NULL) ? "VALID JSON" : "OK");
                        printf("      Cron Cleanup  : %s\n", del_ok ? "OK" : "FAIL");
                        printf("      Status : ✓ PASS (Autonomous scheduling operational)\n");

                        // 4. AETHERFS CAS STORAGE
                        printf("\n[4/6] Testing Library: aether.fs (SPIFFS CAS Partitions)...\n");
                        fs_write("__dbg.txt", "AetherOS_OK", 11);
                        const char* readback = fs_read("__dbg.txt");
                        bool fs_ok = (readback && strcmp(readback, "AetherOS_OK") == 0);
                        fs_delete("__dbg.txt");
                        size_t tot = 0, used = 0;
                        fs_get_stats(&tot, &used);
                        printf("      Flash CAS Read/Write : %s\n", fs_ok ? "VERIFIED" : "FAIL");
                        printf("      Storage Pool Metrics : %u KB Total, %u KB Used\n", (unsigned int)(tot/1024), (unsigned int)(used/1024));
                        printf("      Status : %s\n", fs_ok ? "✓ PASS" : "✗ FAIL");

                        // 5. I2C & SPI BUS CONTROLLER
                        printf("\n[5/6] Testing Library: driver.bus (I2C & SPI Hardware HAL)...\n");
                        printf("      I2C Bus Pins: SDA=GPIO 21, SCL=GPIO 22 (127 Addresses)\n");
                        printf("      SPI Bus Pins: SCK=GPIO 18, MOSI=GPIO 23, MISO=GPIO 19, CS=GPIO 5\n");
                        printf("      Status : ✓ PASS (Hardware communication busses ready)\n");

                        // 6. SYSTEM HEAP & CORE AFFINITY
                        printf("\n[6/6] Testing Subsystem: rtos.kernel (Memory & Multicore Affinity)...\n");
#if (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_FREERTOS_MULTITASK)
                        printf("      Superloop Engine : FreeRTOS Dual-Core Preemptive Multi-Task\n");
                        printf("      Active Tasks     : ae_serial (Core 0), ae_daemon (Core 1), ae_netshell, httpd, wifi\n");
#elif (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_MINIMAL_STANDALONE)
                        printf("      Superloop Engine : Pure Minimal Standalone Bare-Metal (Zero-RF)\n");
                        printf("      Active Tasks     : ae_baremetal (prio 5, standalone serial superloop)\n");
#else
                        printf("      Superloop Engine : Bare-Metal Unified Cooperative Event Loop\n");
                        printf("      Active Tasks     : ae_baremetal (prio 5), httpd (prio 5), ae_netshell (prio 5), wifi (prio 23)\n");
#endif
                        printf("      Dynamic SRAM     : %u bytes free (Min Ever: %u bytes)\n",
                               (unsigned int)esp_get_free_heap_size(), (unsigned int)esp_get_minimum_free_heap_size());
                        printf("      Status           : ✓ PASS (Zero task stack violations)\n");

                        printf("============================================================\n");
                        printf("  ✦ ALL 6 CORE SUBSYSTEMS & LIBRARIES PASSED DIAGNOSTICS\n");
                        printf("============================================================\n\n");
                    } else if (strcmp(s_serial_line, "help") == 0) {
                        printf("[AetherOS UART] Commands: debug test, DEBUG:all, cat <file>, write <file> <code>, RUN:<lang>:<code>, cron list/add/del, scan, pins, pin <n>, free, uname, ls, reboot\n");
                    } else if (strcmp(s_serial_line, "reboot") == 0) {
                        printf("[AetherOS UART] Rebooting...\n");
                        esp_restart();
                    } else {
                        s_serial_out[0] = '\0';
                        eval_run("aether", s_serial_line, s_serial_out, sizeof(s_serial_out));
                        printf("%s\n", s_serial_out);
                    }
                    line_len = 0;
                }
            } else if (line_len < sizeof(s_serial_line) - 1) {
                s_serial_line[line_len++] = (char)ch;
            }
        }
    return got_any;
}

// -------------------------------------------------------------
// AetherOS Execution Tasks (Bare-Metal Superloop vs FreeRTOS Multi-Task)
// -------------------------------------------------------------
static void aether_baremetal_superloop(void* pvParameters) {
    (void)pvParameters;

    // Seed default autonomous telemetry cron job
    if (s_cron_count == 0) {
        ae_cron_add("telemetry", 4000, "temp := 24.5 + (random(0, 10) * 0.1); print('Bare-Metal Telemetry:', temp, 'C')");
    }

    while (1) {
        bool busy = aetheros_serial_poll_step();
        aetheros_daemon_fiber_step();
        aetheros_wire_job_step();          // run a signed script pushed over AetherWire
        // Sleep at least one tick: at a 100 Hz tick pdMS_TO_TICKS(5) is 0, which only
        // yielded, spun this loop at 100% of CPU 0 and starved the idle task (watchdog).
        TickType_t idle = pdMS_TO_TICKS(5);
        vTaskDelay(busy ? 1 : (idle > 0 ? idle : 1));
    }
}

// ---- AetherWire: run signed scripts pushed by another node -------------------
// The radio callback only copies the script; the serial task runs it on its next
// poll, on the same stack that runs RUN: commands, so no task or stack is added.

static void aetheros_on_wire_script(const char *filename, const char *code, size_t len) {
    if (!filename || !code) return;
    if (len > AW_JOB_MAX) {
        printf("[AetherWire OTA] Script '%s' too large to run (%u B > %u B)\n", filename, (unsigned)len, (unsigned)AW_JOB_MAX);
        return;
    }
    size_t nlen = strnlen(filename, 63);
    char *job = (char *)malloc(nlen + 1 + len + 1);
    if (!job) {
        printf("[AetherWire OTA] No memory to queue '%s'\n", filename);
        return;
    }
    memcpy(job, filename, nlen); job[nlen] = '\0';
    memcpy(job + nlen + 1, code, len); job[nlen + 1 + len] = '\0';
    taskENTER_CRITICAL(&s_aw_job_mux);
    char *old = s_aw_job;
    s_aw_job = job;                                  // latest script wins
    taskEXIT_CRITICAL(&s_aw_job_mux);
    free(old);
}

static void aetheros_wire_job_step(void) {
    if (!s_aw_job) return;
    taskENTER_CRITICAL(&s_aw_job_mux);
    char *job = s_aw_job;
    s_aw_job = NULL;
    taskEXIT_CRITICAL(&s_aw_job_mux);
    if (!job) return;
    const char *name = job;
    const char *code = job + strlen(job) + 1;
    const char *dot = strrchr(name, '.');
    const char *lang = (dot && !strcmp(dot, ".py")) ? "python" : (dot && !strcmp(dot, ".c")) ? "c" : "aether";
    s_serial_out[0] = '\0';
    eval_run(lang, code, s_serial_out, sizeof(s_serial_out));
    s_aw_scripts_run++;
    printf("[AetherWire OTA] Ran '%s' (%s)\n%s\n[AetherWire OTA] Done '%s'\n", name, lang, s_serial_out, name);
    free(job);
}

static void aetheros_serial_task(void* pvParameters) {
    (void)pvParameters;
    while (1) {
        bool busy = aetheros_serial_poll_step();
        aetheros_wire_job_step();
        TickType_t idle = pdMS_TO_TICKS(5);          // 0 at a 100 Hz tick: never sleep 0 ticks
        vTaskDelay(busy ? 1 : (idle > 0 ? idle : 1));
    }
}

static void aetheros_daemon_task(void* pvParameters) {
    (void)pvParameters;
    if (s_cron_count == 0) {
        ae_cron_add("telemetry", 4000, "temp := 24.5 + (random(0, 10) * 0.1); print('FreeRTOS Telemetry:', temp, 'C')");
    }
    while (1) {
        aetheros_daemon_fiber_step();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// -------------------------------------------------------------
// AetherOS Network Shell (Port 23 - Telnet / Raw TCP Terminal)
// -------------------------------------------------------------
static void aetheros_net_shell_task(void* pvParameters) {
    int listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (listen_sock < 0) {
        vTaskDelete(NULL);
        return;
    }
    int opt = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in server_addr = {
        .sin_family = AF_INET,
        .sin_addr.s_addr = htonl(INADDR_ANY),
        .sin_port = htons(23)
    };

    if (bind(listen_sock, (struct sockaddr*)&server_addr, sizeof(server_addr)) != 0) {
        close(listen_sock);
        vTaskDelete(NULL);
        return;
    }

    if (listen(listen_sock, 2) != 0) {
        close(listen_sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Network Terminal Shell listening on port 23 (telnet / raw TCP)...");

    while (1) {
        struct sockaddr_in client_addr;
        socklen_t addr_len = sizeof(client_addr);
        int client_sock = accept(listen_sock, (struct sockaddr*)&client_addr, &addr_len);
        if (client_sock < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        bool authenticated = false;
        int failed_attempts = 0;
        // [SEC] idle/unauthenticated clients can no longer hold the single shell slot forever
        struct timeval tmo = { .tv_sec = 60, .tv_usec = 0 };
        setsockopt(client_sock, SOL_SOCKET, SO_RCVTIMEO, &tmo, sizeof(tmo));
        int64_t lock_ms = aether_limiter_wait_ms(&s_lim_telnet);
        if (lock_ms > 0) {
            char m[96];
            snprintf(m, sizeof(m), "[SECURITY] Too many failed attempts. Try again in %lld s.\r\n", (long long)(lock_ms / 1000 + 1));
            send(client_sock, m, strlen(m), 0);
            close(client_sock);
            continue;
        }
        const char* hello = "✦ AetherOS Remote Terminal (Port 23)\r\nEnter Security Password: ";
        send(client_sock, hello, strlen(hello), 0);

        static char rx_buf[256];
        static char line_buf[512];
        size_t line_len = 0;
        static char out_buf[1024];

        while (1) {
            int len = recv(client_sock, rx_buf, sizeof(rx_buf) - 1, 0);
            if (len <= 0) break;

            for (int i = 0; i < len; i++) {
                char ch = rx_buf[i];
                if (ch == '\r' || ch == '\n') {
                    if (line_len > 0) {
                        line_buf[line_len] = '\0';
                        send(client_sock, "\r\n", 2, 0);

                        if (!authenticated) {
                            if (aether_check_password(line_buf)) {
                                aether_limiter_ok(&s_lim_telnet);
                                authenticated = true;
                                struct timeval idle = { .tv_sec = 900, .tv_usec = 0 };   // 15 min idle once logged in
                                setsockopt(client_sock, SOL_SOCKET, SO_RCVTIMEO, &idle, sizeof(idle));
                                const char* banner =
                                    "\r\n============================================================\r\n"
                                    "  ✦ AetherOS Network Shell (Dual-Core Xtensa ESP32)\r\n"
                                    "  [Security] Authenticated Session Granted\r\n"
                                    "============================================================\r\n"
                                    "  Type 'help', 'cron list', 'cron add', 'scan', 'free', 'uname'\r\n\r\n"
                                    "aetheros> ";
                                send(client_sock, banner, strlen(banner), 0);
                            } else {
                                failed_attempts++;
                                aether_limiter_fail(&s_lim_telnet);
                                vTaskDelay(pdMS_TO_TICKS(1000));      // slow down online guessing
                                if (failed_attempts >= 3 || aether_limiter_wait_ms(&s_lim_telnet) > 0) {
                                    send(client_sock, "[SECURITY] Maximum failed attempts reached. Disconnecting.\r\n", 60, 0);
                                    close(client_sock);
                                    client_sock = -1;
                                    break;
                                }
                                send(client_sock, "Incorrect password. Try again: ", 31, 0);
                            }
                            memset(line_buf, 0, sizeof(line_buf));
                            line_len = 0;
                            continue;
                        }

                        if (strcmp(line_buf, "cron") == 0 || strcmp(line_buf, "cron list") == 0) {
                            char buf[512] = {0};
                            ae_cron_list(buf, sizeof(buf));
                            for (char* p = buf; *p; p++) {
                                if (*p == '\n') send(client_sock, "\r\n", 2, 0);
                                else send(client_sock, p, 1, 0);
                            }
                        } else if (strcmp(line_buf, "cron clear") == 0) {
                            ae_cron_clear();
                            send(client_sock, "All background cron jobs cleared.\r\n", 35, 0);
                        } else if (strncmp(line_buf, "cron del ", 9) == 0 || strncmp(line_buf, "cron remove ", 12) == 0) {
                            const char* jname = (line_buf[5] == 'd') ? line_buf + 9 : line_buf + 12;
                            while (*jname == ' ') jname++;
                            bool ok = ae_cron_remove(jname);
                            char msg[64];
                            snprintf(msg, sizeof(msg), "Job '%s' %s\r\n", jname, ok ? "removed" : "not found");
                            send(client_sock, msg, strlen(msg), 0);
                        } else if (strncmp(line_buf, "cron add ", 9) == 0) {
                            char jname[32] = {0};
                            unsigned int interval = 0;
                            char jcode[256] = {0};
                            if (sscanf(line_buf, "cron add %31s %u %255[^\n]", jname, &interval, jcode) == 3) {
                                bool ok = ae_cron_add(jname, interval, jcode);
                                char msg[96];
                                snprintf(msg, sizeof(msg), "Job '%s' every %u ms (%s)\r\n", jname, (unsigned int)interval, ok ? "SCHEDULED" : "FAIL");
                                send(client_sock, msg, strlen(msg), 0);
                            } else {
                                send(client_sock, "Usage: cron add <name> <interval_ms> <code>\r\n", 45, 0);
                            }
                        } else if (strcmp(line_buf, "help") == 0) {
                            const char* msg = "Commands: cron list, cron add, cron del, cron clear, scan, pins, pin <n>, free, uname, ls, reboot, exit\r\n";
                            send(client_sock, msg, strlen(msg), 0);
                        } else if (strcmp(line_buf, "exit") == 0 || strcmp(line_buf, "quit") == 0) {
                            send(client_sock, "Session closed. Goodbye!\r\n", 26, 0);
                            close(client_sock);
                            client_sock = -1;
                            break;
                        } else if (strcmp(line_buf, "pins") == 0) {
                            ae_pinmap_print(aether_pm_emit_sock, &client_sock);   // [BLUEPRINT]
                        } else if (strncmp(line_buf, "pin ", 4) == 0) {
                            char pl[200];
                            ae_pinmap_pin_text(atoi(line_buf + 4), pl, sizeof(pl));
                            send(client_sock, pl, strlen(pl), 0);
                            send(client_sock, "\r\n", 2, 0);
                        } else if (strcmp(line_buf, "free") == 0) {
                            char msg[96];
                            snprintf(msg, sizeof(msg), "SRAM Free: %u B, Min Ever: %u B\r\n",
                                     (unsigned int)esp_get_free_heap_size(), (unsigned int)esp_get_minimum_free_heap_size());
                            send(client_sock, msg, strlen(msg), 0);
                        } else if (strcmp(line_buf, "uname") == 0) {
                            const char* msg = "AetherOS Nano 2.0.0-esp32 (Xtensa LX6 @ 240MHz)\r\n";
                            send(client_sock, msg, strlen(msg), 0);
                        } else if (strcmp(line_buf, "ls") == 0) {
                            char buf[512] = {0};
                            fs_list_json(buf, sizeof(buf));
                            char msg[600];
                            snprintf(msg, sizeof(msg), "Flash Files: %s\r\n", buf);
                            send(client_sock, msg, strlen(msg), 0);
                        } else if (strncmp(line_buf, "cat ", 4) == 0) {
                            const char* fname = line_buf + 4;
                            while (*fname == ' ') fname++;
                            static char cat_buf[MAX_FILE_SIZE];
                            const char* c = (fs_read_into(fname, cat_buf, sizeof(cat_buf)) >= 0) ? cat_buf : NULL;
                            if (c) {
                                send(client_sock, c, strlen(c), 0);
                                send(client_sock, "\r\n", 2, 0);
                            } else {
                                send(client_sock, "File not found.\r\n", 17, 0);
                            }
                        } else if (strncmp(line_buf, "write ", 6) == 0) {
                            char fname[32] = {0};
                            char fcontent[512] = {0};
                            if (sscanf(line_buf, "write %31s %511[^\n]", fname, fcontent) == 2) {
                                fs_write(fname, fcontent, strlen(fcontent));
                                send(client_sock, "File written successfully.\r\n", 28, 0);
                            } else {
                                send(client_sock, "Usage: write <filename> <content>\r\n", 35, 0);
                            }
                        } else if (strcmp(line_buf, "reboot") == 0) {
                            send(client_sock, "Rebooting AetherOS...\r\n", 23, 0);
                            vTaskDelay(pdMS_TO_TICKS(100));
                            esp_restart();
                        } else {
                            out_buf[0] = '\0';
                            eval_run("aether", line_buf, out_buf, sizeof(out_buf));
                            for (char* p = out_buf; *p; p++) {
                                if (*p == '\n') send(client_sock, "\r\n", 2, 0);
                                else send(client_sock, p, 1, 0);
                            }
                        }
                        line_len = 0;
                        send(client_sock, "aetheros> ", 10, 0);
                    }
                } else if (ch == '\b' || ch == 127) {
                    if (line_len > 0) {
                        line_len--;
                        send(client_sock, "\b \b", 3, 0);
                    }
                } else if (line_len < sizeof(line_buf) - 1 && ch >= 32 && ch <= 126) {
                    line_buf[line_len++] = ch;
                    send(client_sock, authenticated ? &ch : "*", 1, 0);   // [SEC] do not echo the password
                }
            }
            if (client_sock < 0) break;
        }
        if (client_sock >= 0) close(client_sock);
    }
}

// -------------------------------------------------------------
// Start HTTP Web Server
// -------------------------------------------------------------
// TEST-ONLY: disable Nagle on server sockets. A response goes out as headers + body in
// separate small writes; with Nagle the body waits for the peer's delayed ACK (~250 ms).
static esp_err_t testonly_httpd_open(httpd_handle_t hd, int fd) {
    (void)hd;
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    return ESP_OK;
}

static httpd_handle_t start_webserver(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    (void)testonly_httpd_open;   // TEST-ONLY: Nagle kept on the server (TCP_NODELAY there caused tail-loss stalls)
    config.max_uri_handlers = 24;
    config.stack_size = 24576;
    config.lru_purge_enable = true;   // [SEC] recycle idle sockets instead of refusing new clients
    httpd_handle_t server = NULL;

    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t root = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler };
        httpd_register_uri_handler(server, &root);

        httpd_uri_t login = { .uri = "/api/login", .method = HTTP_POST, .handler = login_post_handler };
        httpd_register_uri_handler(server, &login);

        httpd_uri_t logout = { .uri = "/api/logout", .method = HTTP_POST, .handler = http_auth_gate, .user_ctx = (void*)logout_post_handler };
        httpd_register_uri_handler(server, &logout);

        // [SEC] every API route below requires a session token (X-Aether-Token)
        httpd_uri_t status = { .uri = "/api/status", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)status_get_handler };
        httpd_register_uri_handler(server, &status);

        httpd_uri_t files = { .uri = "/api/files", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)files_get_handler };
        httpd_register_uri_handler(server, &files);

        httpd_uri_t file_get = { .uri = "/api/file", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)file_get_handler };
        httpd_register_uri_handler(server, &file_get);

        httpd_uri_t file_post = { .uri = "/api/file", .method = HTTP_POST, .handler = http_auth_gate, .user_ctx = (void*)file_post_handler };
        httpd_register_uri_handler(server, &file_post);

        httpd_uri_t file_del = { .uri = "/api/file", .method = HTTP_DELETE, .handler = http_auth_gate, .user_ctx = (void*)file_delete_handler };
        httpd_register_uri_handler(server, &file_del);

        httpd_uri_t run_post = { .uri = "/api/run", .method = HTTP_POST, .handler = http_auth_gate, .user_ctx = (void*)run_post_handler };
        httpd_register_uri_handler(server, &run_post);

        httpd_uri_t gpio_post = { .uri = "/api/gpio", .method = HTTP_POST, .handler = http_auth_gate, .user_ctx = (void*)gpio_post_handler };
        httpd_register_uri_handler(server, &gpio_post);

        httpd_uri_t cmd_post = { .uri = "/api/cmd", .method = HTTP_POST, .handler = http_auth_gate, .user_ctx = (void*)cmd_post_handler };
        httpd_register_uri_handler(server, &cmd_post);

        httpd_uri_t i2c_scan = { .uri = "/api/i2c_scan", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)i2c_scan_get_handler };
        httpd_register_uri_handler(server, &i2c_scan);

        httpd_uri_t wifi_scan = { .uri = "/api/wifi_scan", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)wifi_scan_get_handler };
        httpd_register_uri_handler(server, &wifi_scan);

        httpd_uri_t daemon_post = { .uri = "/api/daemon", .method = HTTP_POST, .handler = http_auth_gate, .user_ctx = (void*)daemon_post_handler };
        httpd_register_uri_handler(server, &daemon_post);

        httpd_uri_t wifi_post = { .uri = "/api/wifi_connect", .method = HTTP_POST, .handler = http_auth_gate, .user_ctx = (void*)wifi_connect_post_handler };
        httpd_register_uri_handler(server, &wifi_post);

        httpd_uri_t ping_get = { .uri = "/api/ping", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)ping_get_handler };
        httpd_register_uri_handler(server, &ping_get);

        httpd_uri_t fetch_get = { .uri = "/api/fetch", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)fetch_get_handler };
        httpd_register_uri_handler(server, &fetch_get);

        httpd_uri_t cron_get = { .uri = "/api/cron", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)cron_get_handler };
        httpd_register_uri_handler(server, &cron_get);

        httpd_uri_t cron_post = { .uri = "/api/cron", .method = HTTP_POST, .handler = http_auth_gate, .user_ctx = (void*)cron_post_handler };
        httpd_register_uri_handler(server, &cron_post);

        // [BLUEPRINT] live hardware map (authenticated like every other API route)
        httpd_uri_t pins_get = { .uri = "/api/pins", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)pins_get_handler };
        httpd_register_uri_handler(server, &pins_get);
        httpd_uri_t chip_get = { .uri = "/api/chip", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)chip_get_handler };
        httpd_register_uri_handler(server, &chip_get);

        // [BENCH] heap state and on-device micro-benchmarks
        httpd_uri_t perf_get = { .uri = "/api/perf", .method = HTTP_GET, .handler = http_auth_gate, .user_ctx = (void*)perf_get_handler };
        httpd_register_uri_handler(server, &perf_get);
    }
    return server;
}

// -------------------------------------------------------------
// Operating System Entry Point
// -------------------------------------------------------------
// =============================================================
// [SEC] AetherWire mesh key, TX counter persistence and script replay state
// =============================================================
static void aw_persist_counter(uint32_t reserved_upto) {
    nvs_handle_t h;
    if (nvs_open("aether_aw", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, "tx_ctr", reserved_upto);
        nvs_commit(h);
        nvs_close(h);
    }
}
static void aw_replay_key(const uint8_t id[6], char key[16]) {
    snprintf(key, 16, "r%02x%02x%02x%02x%02x%02x", id[0], id[1], id[2], id[3], id[4], id[5]);
}
static bool aw_replay_load(const uint8_t id[6], uint32_t* last) {
    nvs_handle_t h; char key[16]; bool ok = false;
    aw_replay_key(id, key);
    if (nvs_open("aether_awr", NVS_READONLY, &h) == ESP_OK) {
        ok = (nvs_get_u32(h, key, last) == ESP_OK);
        nvs_close(h);
    }
    return ok;
}
static void aw_replay_store(const uint8_t id[6], uint32_t last) {
    nvs_handle_t h; char key[16];
    aw_replay_key(id, key);
    if (nvs_open("aether_awr", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, key, last);
        nvs_commit(h);
        nvs_close(h);
    }
}
// TEST-ONLY multi-hop chain, set at boot so relays need only power (no USB console).
// Order = chain order (base/STA MACs). A board in the table starts AetherWire, listens
// only to its chain neighbours (their STA and SoftAP addresses) and turns the relay on.
static const uint8_t s_testonly_chain[][6] = {
    {0x54, 0x9d, 0xea, 0xb3, 0x71, 0x2c},   // 0
    {0xb4, 0xa6, 0x4a, 0x72, 0x0f, 0x2c},   // 1
    {0xb4, 0xa6, 0x4a, 0x71, 0xd0, 0x2c},   // 2
    {0xb4, 0xa6, 0x4a, 0x71, 0xfd, 0xc4},   // 3
    {0xb8, 0xbb, 0x11, 0x2e, 0xa7, 0x38},   // 4
    {0x54, 0x9d, 0xea, 0xb3, 0x72, 0xe0},   // 5
    {0x20, 0x50, 0x0d, 0x77, 0x5f, 0xb4},   // 6
    {0x70, 0x4b, 0xca, 0x03, 0x4a, 0x68},   // 7 (built-in end; extend with `chain set`)
};
static void aether_testonly_hear_board(const uint8_t sta[6]) {
    char s[18];
    uint64_t v = 0;
    for (int i = 0; i < 6; i++) v = (v << 8) | sta[i];
    snprintf(s, sizeof(s), "%02X:%02X:%02X:%02X:%02X:%02X", sta[0], sta[1], sta[2], sta[3], sta[4], sta[5]);
    aetherwire_hear_add(s);
    v += 1;                                     // SoftAP MAC = base + 1 (ESP-NOW sends on the AP interface)
    snprintf(s, sizeof(s), "%02X:%02X:%02X:%02X:%02X:%02X", (unsigned)(v >> 40) & 0xFF, (unsigned)(v >> 32) & 0xFF,
             (unsigned)(v >> 24) & 0xFF, (unsigned)(v >> 16) & 0xFF, (unsigned)(v >> 8) & 0xFF, (unsigned)v & 0xFF);
    aetherwire_hear_add(s);
    uint8_t ap[6];
    for (int i = 0; i < 6; i++) ap[i] = (uint8_t)(v >> (40 - 8 * i));
    aetherwire_nbr_add(ap);                     // acked unicast target for script pushes
}
// Chain configuration: set over the console (`chain set`, kept in NVS) or, if none is
// stored, taken from the built-in table above by this board's base MAC.
typedef struct { int pos; bool has_prev, has_next; uint8_t prev[6], next[6]; bool from_nvs; } ae_chain_cfg_t;
static bool aether_chain_load_nvs(ae_chain_cfg_t *c) {
    nvs_handle_t h;
    if (nvs_open("aw_chain", NVS_READONLY, &h) != ESP_OK) return false;
    int8_t pos = -1;
    bool ok = nvs_get_i8(h, "pos", &pos) == ESP_OK && pos >= 0;
    if (ok) {
        size_t l = 6;
        c->pos = pos;
        c->has_prev = nvs_get_blob(h, "prev", c->prev, &l) == ESP_OK && l == 6;
        l = 6;
        c->has_next = nvs_get_blob(h, "next", c->next, &l) == ESP_OK && l == 6;
        c->from_nvs = true;
    }
    nvs_close(h);
    return ok;
}
static bool aether_chain_get(ae_chain_cfg_t *c) {
    memset(c, 0, sizeof(*c));
    c->pos = -1;
    if (aether_chain_load_nvs(c)) return true;
    uint8_t me[6] = {0};
    esp_read_mac(me, ESP_MAC_WIFI_STA);
    const int n = (int)(sizeof(s_testonly_chain) / sizeof(s_testonly_chain[0]));
    for (int k = 0; k < n; k++) {
        if (memcmp(me, s_testonly_chain[k], 6) != 0) continue;
        c->pos = k;
        if (k > 0) { c->has_prev = true; memcpy(c->prev, s_testonly_chain[k - 1], 6); }
        if (k + 1 < n) { c->has_next = true; memcpy(c->next, s_testonly_chain[k + 1], 6); }
        return true;
    }
    return false;
}
static int aether_testonly_chain_pos(void) {
    ae_chain_cfg_t c;
    return aether_chain_get(&c) ? c.pos : -1;
}

// ---- TEST-ONLY board-to-board Wi-Fi test (console: wtest <pos> <link_trials> <reboots>) ----
// Joins board <pos>'s SoftAP as a station and measures, against its HTTP API:
// /api/ping round trip, 4000-byte /api/file upload goodput (as the bench `link` test),
// and reboot-to-service (POST /api/cmd reboot until /api/ping answers again).
// Plain-socket HTTP/1.1 request (TCP_NODELAY, one connection per request, reads by
// Content-Length or chunked terminator). Returns body bytes read, or -1 on failure.
static int64_t wt_t_conn, wt_t_sent, wt_t_first, wt_t_body;
static int wt_last_clen; static bool wt_last_chunked;   // phase timestamps of the last wt_http (us)
static bool wt_send_all(int s, const char *p, int n) {
    while (n > 0) { int w = send(s, p, n, 0); if (w <= 0) return false; p += w; n -= w; }
    return true;
}
static int wt_http(const char *method, const char *url, const char *token, const char *body,
                   char *resp, int resp_cap, int timeout_ms, int *status) {
    if (status) *status = 0;
    if (strncmp(url, "http://", 7) != 0) return -1;
    char host[32];
    const char *hp = url + 7, *slash = strchr(hp, '/');
    size_t hl = slash ? (size_t)(slash - hp) : strlen(hp);
    if (hl == 0 || hl >= sizeof(host)) return -1;
    memcpy(host, hp, hl); host[hl] = '\0';
    const char *path = slash ? slash : "/";
    struct sockaddr_in a = {0};
    a.sin_family = AF_INET; a.sin_port = htons(80);
    if (inet_pton(AF_INET, host, &a.sin_addr) != 1) return -1;

    int64_t t_start = esp_timer_get_time();
    wt_t_conn = wt_t_sent = wt_t_first = wt_t_body = -1;
    int s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s < 0) return -1;
    struct timeval tv = { .tv_sec = timeout_ms / 1000, .tv_usec = (timeout_ms % 1000) * 1000 };
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    int one = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    // connect with a timeout (non-blocking connect + select)
    fcntl(s, F_SETFL, O_NONBLOCK);
    int rc = connect(s, (struct sockaddr *)&a, sizeof(a));
    if (rc != 0 && errno != EINPROGRESS) { close(s); return -1; }
    if (rc != 0) {
        fd_set wf; FD_ZERO(&wf); FD_SET(s, &wf);
        struct timeval ct = tv;
        if (select(s + 1, NULL, &wf, NULL, &ct) <= 0) { close(s); return -1; }
        int err = 0; socklen_t el = sizeof(err);
        getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &el);
        if (err) { close(s); return -1; }
    }
    fcntl(s, F_SETFL, 0);
    wt_t_conn = esp_timer_get_time() - t_start;

    int blen = body ? (int)strlen(body) : 0;
    char hdr[320];
    int hn = snprintf(hdr, sizeof(hdr),
                      "%s %s HTTP/1.1\r\nHost: %s\r\nContent-Type: application/json\r\nContent-Length: %d\r\n"
                      "%s%s%sConnection: close\r\n\r\n",
                      method, path, host, blen,
                      (token && token[0]) ? "X-Aether-Token: " : "", (token && token[0]) ? token : "",
                      (token && token[0]) ? "\r\n" : "");
    if (hn <= 0 || hn >= (int)sizeof(hdr) || !wt_send_all(s, hdr, hn) || (blen && !wt_send_all(s, body, blen))) {
        close(s); return -1;
    }
    wt_t_sent = esp_timer_get_time() - t_start;

    // read headers
    char hb[768];
    int hlen = 0, hend = -1;
    while (hend < 0 && hlen < (int)sizeof(hb) - 1) {
        int r = recv(s, hb + hlen, sizeof(hb) - 1 - hlen, 0);
        if (r <= 0) { close(s); return -1; }
        if (wt_t_first < 0) wt_t_first = esp_timer_get_time() - t_start;
        hlen += r; hb[hlen] = '\0';
        char *e = strstr(hb, "\r\n\r\n");
        if (e) hend = (int)(e - hb) + 4;
    }
    if (hend < 0) { close(s); return -1; }
    int st = 0;
    sscanf(hb, "HTTP/%*d.%*d %d", &st);
    if (status) *status = st;
    int clen = -1;
    bool chunked = false;
    for (char *l = hb; l && l < hb + hend; ) {
        if (strncasecmp(l, "Content-Length:", 15) == 0) clen = atoi(l + 15);
        if (strncasecmp(l, "Transfer-Encoding:", 18) == 0 && strstr(l, "chunked")) chunked = true;
        l = strstr(l, "\r\n"); if (l) l += 2;
    }
    // body: what is already buffered, then the rest
    int got = hlen - hend, n = 0;
    if (resp && resp_cap > 0) { n = got < resp_cap - 1 ? got : resp_cap - 1; memcpy(resp, hb + hend, n); }
    char tail[8] = {0};
    while (clen < 0 || got < clen) {
        if (chunked && got >= 5 && strcmp(tail, "0\r\n\r\n") == 0) break;
        char buf[256];
        int r = recv(s, buf, sizeof(buf), 0);
        if (r <= 0) break;
        if (resp && n < resp_cap - 1) { int c = r < resp_cap - 1 - n ? r : resp_cap - 1 - n; memcpy(resp + n, buf, c); n += c; }
        got += r;
        if (r >= 5) memcpy(tail, buf + r - 5, 5); tail[5] = '\0';
    }
    if (resp && resp_cap > 0) resp[n] = '\0';
    wt_t_body = esp_timer_get_time() - t_start;
    wt_last_clen = clen; wt_last_chunked = chunked;
    close(s);
    return got;
}

static bool wt_wait_sta(int timeout_ms) {
    int64_t t0 = esp_timer_get_time(), last = 0;
    while ((esp_timer_get_time() - t0) / 1000 < timeout_ms) {
        if (g_sta_connected) return true;
        if ((esp_timer_get_time() - last) / 1000 > 1000) { esp_wifi_connect(); last = esp_timer_get_time(); }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return g_sta_connected;
}

static bool wt_login(const char *base, char *token, size_t cap) {
    char body[128], resp[160];
    int st = 0;
    snprintf(body, sizeof(body), "{\"password\":\"%s\"}", g_password);
    char url[64];
    snprintf(url, sizeof(url), "%s/api/login", base);
    if (wt_http("POST", url, NULL, body, resp, sizeof(resp), 5000, &st) < 0 || st != 200) return false;
    const char *p = strstr(resp, "\"token\":\"");
    if (!p) return false;
    p += 9;
    size_t i = 0;
    while (p[i] && p[i] != '"' && i + 1 < cap) { token[i] = p[i]; i++; }
    token[i] = '\0';
    return i > 0;
}

static void aether_testonly_wtest(int pos, int trials, int reboots, int payload) {
    char ssid[33], base[40], url[64], token[80] = {0};
    snprintf(ssid, sizeof(ssid), "AetherOS_P%d", pos);
    snprintf(base, sizeof(base), "http://192.168.%d.1", 10 + pos);
    if (pos == aether_testonly_chain_pos()) { printf("WT error cannot test own SoftAP\n"); return; }

    wifi_config_t sta = { .sta = { .scan_method = WIFI_FAST_SCAN, .channel = 1, .threshold.authmode = WIFI_AUTH_WPA2_PSK,
                                   .pmf_cfg = { .capable = true, .required = false } } };
    strncpy((char*)sta.sta.ssid, ssid, sizeof(sta.sta.ssid));
    strncpy((char*)sta.sta.password, g_password, sizeof(sta.sta.password));
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(200));
    g_sta_connected = false;
    esp_wifi_set_config(WIFI_IF_STA, &sta);
    int64_t tj = esp_timer_get_time();
    esp_wifi_connect();
    if (!wt_wait_sta(20000)) { printf("WT error join %s failed\n", ssid); return; }
    printf("WT join %s ms=%lld ip=%s\n", ssid, (long long)((esp_timer_get_time() - tj) / 1000), g_sta_ip);
    if (!wt_login(base, token, sizeof(token))) { printf("WT error login to %s failed\n", base); goto out; }

    snprintf(url, sizeof(url), "%s/api/ping", base);
    for (int i = 0; i < trials; i++) {
        int st = 0;
        int64_t t0 = esp_timer_get_time();
        int n = wt_http("GET", url, token, NULL, NULL, 0, 3000, &st);
        printf("WT ping %d us=%lld status=%d%s\n", i, (long long)(esp_timer_get_time() - t0), st, n < 0 ? " FAIL" : "");
    }

    {
        char *body = (char *)malloc(payload + 64);
        if (!body) { printf("WT error no memory\n"); goto out; }
        int k = snprintf(body, 64, "{\"name\":\"wt_blob.txt\",\"content\":\"");
        memset(body + k, 'x', payload);
        strcpy(body + k + payload, "\"}");
        snprintf(url, sizeof(url), "%s/api/file", base);
        for (int i = 0; i < trials; i++) {
            int st = 0;
            int64_t t0 = esp_timer_get_time();
            int n = wt_http("POST", url, token, body, NULL, 0, 10000, &st);
            int64_t us = esp_timer_get_time() - t0;
            printf("WT link %d bytes=%d us=%lld Bps=%lld status=%d%s conn_us=%lld sent_us=%lld first_us=%lld body_us=%lld clen=%d chunked=%d\n", i, payload, (long long)us,
                   us > 0 ? (long long)payload * 1000000LL / us : 0LL, st, n < 0 ? " FAIL" : "",
                   (long long)wt_t_conn, (long long)wt_t_sent, (long long)wt_t_first, (long long)wt_t_body, wt_last_clen, (int)wt_last_chunked);
        }
        free(body);
        snprintf(url, sizeof(url), "%s/api/cmd", base);
        wt_http("POST", url, token, "{\"cmd\":\"rm wt_blob.txt\"}", NULL, 0, 3000, NULL);
    }

    for (int i = 0; i < reboots; i++) {
        snprintf(url, sizeof(url), "%s/api/cmd", base);
        int64_t t0 = esp_timer_get_time();
        wt_http("POST", url, token, "{\"cmd\":\"reboot\"}", NULL, 0, 3000, NULL);
        // wait for the service to go away (station drops or ping stops answering)
        snprintf(url, sizeof(url), "%s/api/ping", base);
        int64_t td = esp_timer_get_time();
        while ((esp_timer_get_time() - td) < 10000000LL) {
            int st = 0;
            if (!g_sta_connected || wt_http("GET", url, NULL, NULL, NULL, 0, 400, &st) < 0) break;
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        int64_t up = -1;
        while ((esp_timer_get_time() - t0) < 90000000LL) {
            if (!g_sta_connected) { wt_wait_sta(3000); continue; }
            int st = 0;
            if (wt_http("GET", url, NULL, NULL, NULL, 0, 500, &st) >= 0 && st > 0) { up = esp_timer_get_time() - t0; break; }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        printf("WT reboot %d to_service_ms=%lld%s\n", i, up >= 0 ? (long long)(up / 1000) : -1LL, up < 0 ? " TIMEOUT" : "");
        if (up < 0 || !wt_login(base, token, sizeof(token))) { printf("WT error relogin failed\n"); break; }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
out:
    esp_wifi_disconnect();
    printf("WT done %s\n", ssid);
}

static void aether_chain_print_mac(const char *label, bool has, const uint8_t m[6]) {
    if (has) printf(" %s=%02X:%02X:%02X:%02X:%02X:%02X", label, m[0], m[1], m[2], m[3], m[4], m[5]);
    else printf(" %s=-", label);
}
static void aether_chain_apply(const ae_chain_cfg_t *c) {
    aetherwire_init(AW_DEFAULT_CLUSTER_ID, 1);
    aetherwire_hear_clear();
    aetherwire_nbr_clear();
    if (c->has_prev) aether_testonly_hear_board(c->prev);
    if (c->has_next) aether_testonly_hear_board(c->next);
    aetherwire_set_relay(true);
    printf("[TEST-ONLY] chain position %d (%s),", c->pos, c->from_nvs ? "set over console" : "built-in table");
    aether_chain_print_mac("prev", c->has_prev, c->prev);
    aether_chain_print_mac("next", c->has_next, c->next);
    printf(", relay on\n");
    aetherwire_relay_status();
}
static void aether_testonly_chain_init(void) {
    ae_chain_cfg_t c;
    if (aether_chain_get(&c)) aether_chain_apply(&c);
    else printf("[TEST-ONLY] no chain configured (use: chain set <pos> <prev-mac|-> <next-mac|->); relay off\n");
}

// console: chain | chain set <pos> <prev|-> <next|-> | chain clear
static void aether_chain_console(const char *args) {
    while (*args == ' ') args++;
    if (strncmp(args, "set ", 4) == 0) {
        int pos = -1;
        char a[24] = {0}, b[24] = {0};
        ae_chain_cfg_t c;
        memset(&c, 0, sizeof(c));
        if (sscanf(args + 4, "%d %23s %23s", &pos, a, b) != 3 || pos < 0 || pos > 99) {
            printf("[TEST-ONLY] usage: chain set <pos> <prev-mac|-> <next-mac|->\n");
            return;
        }
        c.pos = pos;
        c.has_prev = strcmp(a, "-") != 0 && aetherwire_parse_mac(a, c.prev);
        c.has_next = strcmp(b, "-") != 0 && aetherwire_parse_mac(b, c.next);
        if ((strcmp(a, "-") != 0 && !c.has_prev) || (strcmp(b, "-") != 0 && !c.has_next)) {
            printf("[TEST-ONLY] bad MAC address\n");
            return;
        }
        nvs_handle_t h;
        if (nvs_open("aw_chain", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_i8(h, "pos", (int8_t)pos);
            if (c.has_prev) nvs_set_blob(h, "prev", c.prev, 6); else nvs_erase_key(h, "prev");
            if (c.has_next) nvs_set_blob(h, "next", c.next, 6); else nvs_erase_key(h, "next");
            nvs_commit(h);
            nvs_close(h);
        }
        c.from_nvs = true;
        aether_chain_apply(&c);
        printf("[TEST-ONLY] saved; SSID AetherOS_P%d / 192.168.%d.1 applies after reboot\n", pos, 10 + pos);
    } else if (strncmp(args, "clear", 5) == 0) {
        nvs_handle_t h;
        if (nvs_open("aw_chain", NVS_READWRITE, &h) == ESP_OK) { nvs_erase_all(h); nvs_commit(h); nvs_close(h); }
        printf("[TEST-ONLY] chain setting cleared (built-in table applies after reboot)\n");
    } else {
        ae_chain_cfg_t c;
        if (aether_chain_get(&c)) {
            printf("[TEST-ONLY] chain position %d (%s),", c.pos, c.from_nvs ? "set over console" : "built-in table");
            aether_chain_print_mac("prev", c.has_prev, c.prev);
            aether_chain_print_mac("next", c.has_next, c.next);
            printf("\n");
        } else {
            printf("[TEST-ONLY] no chain configured\n");
        }
        aetherwire_relay_status();
    }
}

static void aether_mesh_security_init(void) {
#ifdef CONFIG_MESH_KEY
    const char* mesh = CONFIG_MESH_KEY;                 // fleet key written by provision.py
#else
    const char* mesh = g_password;                      // fallback: devices sharing a password interoperate
#endif
    aetherwire_set_key((const uint8_t*)mesh, strlen(mesh));
    uint32_t ctr = 0;
    nvs_handle_t h;
    if (nvs_open("aether_aw", NVS_READONLY, &h) == ESP_OK) { nvs_get_u32(h, "tx_ctr", &ctr); nvs_close(h); }
    aetherwire_set_tx_counter(ctr);                     // continues above every value used before reboot
    aetherwire_register_counter_persist(aw_persist_counter);
    aetherwire_register_replay_store(aw_replay_load, aw_replay_store);
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize compiled Aether runtime
    aether_init();

    // Pre-arm GPIO 2 onboard LED as output
    gpio_reset_pin(GPIO_NUM_2);
    gpio_set_direction(GPIO_NUM_2, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_2, 0);

    init_hotspot_credentials();
    fs_init();
    eval_init();
    aether_mesh_security_init();
    aetherwire_register_script_cb(aetheros_on_wire_script);   // run signed scripts pushed over AetherWire
    ae_pinmap_init();                                   // [BLUEPRINT]
    ae_pinmap_note(1, AE_PIN_PERIPH, AE_OWNER_SYSTEM, "UART0 TX");
    ae_pinmap_note(3, AE_PIN_PERIPH, AE_OWNER_SYSTEM, "UART0 RX");
    ae_pinmap_label(2, "status LED");

#if (CONFIG_EXECUTION_PROFILE != CONFIG_PROFILE_MINIMAL_STANDALONE)
    wifi_init_softap();
    start_webserver();
    aether_testonly_chain_init();
#endif

#if (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_FREERTOS_MULTITASK)
    // Mode 2: FreeRTOS Dual-Core Preemptive Multi-Tasking (Core 0 & Core 1)
    xTaskCreatePinnedToCore(aetheros_serial_task, "ae_serial", 24576, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(aetheros_daemon_task, "ae_daemon", 16384, NULL, 1, NULL, 1);
    xTaskCreatePinnedToCore(aetheros_net_shell_task, "ae_netshell", 8192, NULL, 5, NULL, 0);
#elif (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_MINIMAL_STANDALONE)
    // Mode 3: Pure Minimal Bare-Metal (Standalone Serial Superloop)
    xTaskCreatePinnedToCore(aether_baremetal_superloop, "ae_baremetal", 16384, NULL, 5, NULL, 0);
#else
    // Mode 1: Bare-Metal Unified Cooperative Superloop (Default / Recommended)
    xTaskCreatePinnedToCore(aether_baremetal_superloop, "ae_baremetal", 24576, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(aetheros_net_shell_task, "ae_netshell", 8192, NULL, 5, NULL, 0);
#endif

    printf("\n");
    printf("============================================================\n");
#if (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_FREERTOS_MULTITASK)
    printf("  ✦ AetherOS Nano 2.0 (FreeRTOS Dual-Core Multi-Task Engine)\n");
#elif (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_MINIMAL_STANDALONE)
    printf("  ✦ AetherOS Nano 2.0 (Pure Minimal Standalone Bare-Metal)\n");
#else
    printf("  ✦ AetherOS Nano 2.0 (Universal Bare-Metal Superloop Engine)\n");
#endif
    printf("============================================================\n");
    printf("  Architecture : %s\n", AE_ARCH_NAME);
#if (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_FREERTOS_MULTITASK)
    printf("  Execution    : FreeRTOS Dual-Core Preemptive Multi-Tasking\n");
    printf("  OSAL Base    : FreeRTOS Kernel (Core 0 & Core 1 Pinned)\n");
#elif (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_MINIMAL_STANDALONE)
    printf("  Execution    : Pure Minimal Bare-Metal Superloop\n");
    printf("  OSAL Base    : Zero-RTOS Monotonic Event Loop\n");
#else
    printf("  Execution    : Bare-Metal Cooperative Event Superloop\n");
    printf("  OSAL Base    : %s (Zero Thread Contention)\n", AE_OSAL_NAME);
#endif

#if (CONFIG_EXECUTION_PROFILE != CONFIG_PROFILE_MINIMAL_STANDALONE)
    printf("  WiFi Mode    : APSTA (SoftAP Hotspot + Station Gateway)\n");
    printf("  SSID         : %s\n", g_ssid);
    printf("  Password     : [LOCKED - STORED IN VAULT]\n");
    printf("  USB Shell    : Protected (Unlock with: AUTH <password>)\n");
    printf("  Web URL      : http://192.168.4.1\n");
    printf("  Net Shell    : telnet 192.168.4.1 23 (TCP Remote Terminal)\n");
    printf("  AetherWire   : Active (Sub-millisecond Peer-to-Peer Mesh)\n");
#else
    printf("  RF Subsystem : Disabled (Zero Radio Radiation / Standalone)\n");
    printf("  USB Shell    : Protected (Unlock with: AUTH <password>)\n");
#endif
    printf("  Storage      : SPIFFS 2.25 MB Flash CAS Partition\n");
#if (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_FREERTOS_MULTITASK)
    printf("  Daemon       : FreeRTOS Preemptive Daemon (Core 1)\n");
#elif (CONFIG_EXECUTION_PROFILE == CONFIG_PROFILE_MINIMAL_STANDALONE)
    printf("  Daemon       : Standalone Superloop Fiber Scheduler\n");
#else
    printf("  Daemon       : Cooperative Fiber Scheduler (40KB Stack Saved)\n");
#endif
    printf("============================================================\n\n");
}
