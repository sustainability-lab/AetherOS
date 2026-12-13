// ==============================================================================
// AetherWire / AetherMesh Protocol (IEEE 802.11 Vendor-Action Silicon Layer)
// Autonomous Sub-Millisecond Peer-to-Peer & Multi-Hop Edge Mesh for Xtensa ESP32
//
// Features:
//  - Zero-Copy Fragmentation & Stream Reassembly (up to 4KB payloads)
//  - Dual-Class Quality of Service (QoS): Emergency Alarm (<2ms) vs Telemetry
//  - HMAC-SHA-256 authenticated envelopes with replay protection (AW_FLAG_AUTH)
//  - Live Distributed Script Push & Hot-Reloading (Aether-OTA), signed by default
//  - Automatic Neighbor Discovery & Physical RSSI Signal Tracking
//  - Telecom Island Mode (Local Mesh Autonomy)
//
// Security hardening (this revision):
//  - Reassembly: strict fragment validation (payload length, fragment count,
//    full-size non-final fragments, consistent totals, version check). The
//    buffer is AW_MAX_WIRE_LEN + 1 so a full 4,096-byte message is delivered
//    (previously dropped by an off-by-one) and its terminator stays in bounds.
//  - Single-frame fast path no longer places a 4 KB struct on the Wi-Fi task stack.
//  - Cluster ID is enforced on receive (aetherwire_set_cluster_filter()).
//  - Script push (AW_FLAG_SCRIPT) is accepted only when signed with the mesh key
//    (aetherwire_set_key()) and fresh (monotonic counter per authenticated
//    sender, optionally persisted), and the target filename is validated.
//  - Last-message buffer is updated and read under a lock; oversize sends are
//    rejected instead of silently truncated.
// ==============================================================================
#ifndef AETHERWIRE_H
#define AETHERWIRE_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "aether_osal.h"
#include "aether_hal.h"

#ifdef ESP_PLATFORM
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

// -------------------------------------------------------------
// Protocol Constants & Frame Definition
// -------------------------------------------------------------
#define AETHERWIRE_MAGIC_0      0x41 // 'A'
#define AETHERWIRE_MAGIC_1      0x57 // 'W'
#define AETHERWIRE_VERSION      1

#define AW_FLAG_UNICAST         0x00
#define AW_FLAG_BROADCAST       0x01
#define AW_FLAG_FRAGMENT        0x02
#define AW_FLAG_SCRIPT          0x04
#define AW_FLAG_ACK             0x08
#define AW_FLAG_ENCRYPTED       0x10
#define AW_FLAG_AUTH            0x20   // message carries an authentication trailer

typedef enum {
    AW_QOS_CRITICAL  = 0,   // Highest priority, emergency alarm (<2ms)
    AW_QOS_TELEMETRY = 1    // Best-effort periodic telemetry log
} aetherwire_qos_t;

#define AW_CHUNK_PAYLOAD_MAX    200
#ifndef AW_MAX_REASSEMBLY_SLOTS
#define AW_MAX_REASSEMBLY_SLOTS 4      // boards without a radio can use 1 (saves ~12.5 KB RAM)
#endif
#define AW_MAX_MSG_LEN          4096   // largest application payload (bytes)
#define AW_MAX_PEERS            16
#define AW_DEFAULT_CLUSTER_ID   0x4091
#define AW_REASSEMBLY_TIMEOUT_MS 3000

// TEST-ONLY multi-hop relay (not in the paper firmware). Every message leaves its
// origin with ttl = AW_TTL_DEFAULT; a relay forwards a signed script push unchanged
// (same body and trailer, so the origin's signature and counter still verify) with
// ttl - 1. Duplicates are dropped by the per-origin replay counter.
#ifndef AW_TTL_DEFAULT
#define AW_TTL_DEFAULT          12
#endif
#define AW_HEAR_MAX             8      // test topology: accept frames only from these MACs

// Authentication trailer appended to the message before fragmentation:
//   sender_id[6] | dest_mac[6] | counter[4, big-endian] | HMAC-SHA-256 tag[16]
#define AW_AUTH_TAG_LEN         16
#define AW_AUTH_TRAILER_LEN     (6 + 6 + 4 + AW_AUTH_TAG_LEN)
#define AW_MAX_WIRE_LEN         (AW_MAX_MSG_LEN + AW_AUTH_TRAILER_LEN)
#define AW_MAX_CHUNKS           ((AW_MAX_WIRE_LEN + AW_CHUNK_PAYLOAD_MAX - 1) / AW_CHUNK_PAYLOAD_MAX)
#define AW_CTR_RESERVE          64     // counter values reserved per persistence write

#if AW_MAX_CHUNKS > 32
#error "AW_MAX_CHUNKS must fit the 32-bit received_mask"
#endif

// Binary Wire Header (13 bytes packed)
typedef struct __attribute__((packed)) {
    uint8_t  magic[2];       // 'A', 'W' (0x41, 0x57)
    uint8_t  version;        // AETHERWIRE_VERSION
    uint8_t  flags;          // AW_FLAG_*
    uint8_t  qos;            // AW_QOS_*
    uint8_t  ttl;            // Hop limit
    uint16_t cluster_id;     // Site/Cluster identifier
    uint16_t msg_id;         // Unique Monotonic Message ID
    uint8_t  chunk_idx;      // Current fragment index (0-based)
    uint8_t  total_chunks;   // Total fragments in message (1..AW_MAX_CHUNKS)
    uint8_t  payload_len;    // Length of fragment payload in this frame
} aetherwire_hdr_t;

// Frame Envelope Structure
typedef struct __attribute__((packed)) {
    aetherwire_hdr_t hdr;
    uint8_t          payload[AW_CHUNK_PAYLOAD_MAX];
    uint16_t         crc16;  // CCITT-16 frame check sequence
} aetherwire_frame_t;

// Discovered Peer Entry
typedef struct {
    uint8_t  mac[6];
    char     mac_str[18];
    uint16_t cluster_id;
    int64_t  last_seen_ms;
    int8_t   rssi;
    uint32_t rx_packets;
    bool     active;
} aetherwire_peer_t;

// Fragment Reassembly Slot
typedef struct {
    uint8_t  src_mac[6];
    char     src_mac_str[18];
    uint16_t msg_id;
    uint8_t  flags;
    uint8_t  total_chunks;
    uint32_t received_mask; // Bitmask of received chunks (up to 32 fragments)
    uint8_t  chunks_received;
    uint8_t  last_chunk_len;
    size_t   total_bytes;
    int64_t  start_time_ms;
    int8_t   rssi;
    uint8_t  ttl;           // TEST-ONLY relay: ttl of the first fragment
    bool     active;
    char     buffer[AW_MAX_WIRE_LEN + 1];   // +1 keeps the NUL terminator in bounds
} aetherwire_reassembly_t;

// Replay-protection state per *authenticated* sender identity
typedef struct {
    uint8_t  sender_id[6];
    uint32_t last_counter;
    bool     used;
} aetherwire_replay_t;

// Application Callbacks
typedef void (*aetherwire_rx_cb_t)(const uint8_t *src_mac, const char *src_mac_str, const uint8_t *data, size_t len, int rssi, uint8_t flags);
typedef void (*aetherwire_script_cb_t)(const char *filename, const char *code, size_t len);
// Persist the next reserved TX counter value (e.g. to NVS) so counters stay monotonic across reboots.
typedef void (*aetherwire_counter_persist_cb_t)(uint32_t reserved_upto);
// Optional persistent replay state for script senders (survives receiver reboots).
typedef bool (*aetherwire_replay_load_cb_t)(const uint8_t sender_id[6], uint32_t *last_counter);
typedef void (*aetherwire_replay_store_cb_t)(const uint8_t sender_id[6], uint32_t last_counter);

// -------------------------------------------------------------
// Internal State
// -------------------------------------------------------------
static bool                     s_aw_initialized = false;
static uint16_t                 s_aw_cluster_id = AW_DEFAULT_CLUSTER_ID;
static uint8_t                  s_aw_channel = 1;
static uint16_t                 s_aw_msg_seq = 0;
static aetherwire_rx_cb_t       s_aw_rx_cb = NULL;
static aetherwire_script_cb_t   s_aw_script_cb = NULL;
// Traffic counters (bytes are exactly what is handed to / received from ESP-NOW,
// i.e. AetherWire header + payload chunk + CRC; retransmissions are counted).
static uint32_t s_aw_tx_frames = 0, s_aw_tx_bytes = 0, s_aw_rx_frames = 0, s_aw_rx_bytes = 0;
static uint32_t s_aw_scripts_rx = 0;

// TEST-ONLY relay state (console: `wire relay on|off`, `wire hear <MAC>...|clear`)
static bool     s_aw_relay = false;
static uint8_t  s_aw_rx_ttl = AW_TTL_DEFAULT;      // ttl of the message being delivered (RX path)
static uint8_t  s_aw_hear[AW_HEAR_MAX][6];
static int      s_aw_hear_n = 0;
static uint32_t s_aw_relayed = 0, s_aw_relay_dups = 0, s_aw_heard_dropped = 0;

// TEST-ONLY fix 2: per-hop reliability. With neighbours set, signed script pushes go
// to each neighbour as ESP-NOW unicast (802.11 ACK + hardware retries); the sender
// also waits for the send-done callback and retries a fragment up to 3 more times.
#define AW_NBR_MAX 4
static uint8_t  s_aw_nbr[AW_NBR_MAX][6];   // neighbour radio (SoftAP) MACs
static int      s_aw_nbr_n = 0;
static uint32_t s_aw_tx_retries = 0, s_aw_tx_fail = 0, s_aw_jobs_dropped = 0, s_aw_coalesced = 0;
static bool     s_aw_defer_store = false;   // replay counter NVS write done by the worker

#ifdef ESP_PLATFORM
// TEST-ONLY fix 1: the radio receive path only verifies, de-duplicates and queues a
// signed script; forwarding, the NVS replay write, the flash write and the script
// hand-off run in this worker task, so the radio task is never blocked by flash.
typedef struct {
    uint16_t len;
    uint8_t  flags, ttl;
    int8_t   rssi;
    bool     forward, for_us;
    uint8_t  src_mac[6];
    char     src_str[18];
    uint8_t  origin[6];
    uint32_t ctr;
    char     data[];            // wire bytes: body + auth trailer (+1 NUL)
} aw_job_t;
static QueueHandle_t     s_aw_jobq = NULL;
static SemaphoreHandle_t s_aw_txsem = NULL;
static volatile int      s_aw_tx_status = -1;
static uint8_t           s_aw_tx_pending[6];
static TaskHandle_t      s_aw_rx_task = NULL;   // the Wi-Fi task (never waits for ACKs)
#endif

// ---- ESP-NOW ping/pong (radio latency and loss, answered from the radio task) ----
#define AW_PING_MAGIC     "\x01" "AWPING"
#define AW_PONG_MAGIC     "\x01" "AWPONG"
#define AW_PING_MAGIC_LEN 7
#define AW_PING_MAX       512
// Ping buffers exist only during a `wire ping` (heap, freed afterwards): static
// buffers here would permanently take RAM the interpreter needs.
static int64_t *s_aw_ping_sent_us = NULL;
static int64_t *s_aw_ping_rtt_us = NULL;
static volatile uint32_t s_aw_ping_n = 0;
#ifdef ESP_PLATFORM
static portMUX_TYPE s_aw_ping_mux = portMUX_INITIALIZER_UNLOCKED;
#define AW_PING_LOCK()   taskENTER_CRITICAL(&s_aw_ping_mux)
#define AW_PING_UNLOCK() taskEXIT_CRITICAL(&s_aw_ping_mux)
#else
#define AW_PING_LOCK()   do { } while (0)
#define AW_PING_UNLOCK() do { } while (0)
#endif
static inline int64_t aw_now_us(void) {
#ifdef ESP_PLATFORM
    return esp_timer_get_time();
#else
    return (int64_t)ae_time_us();
#endif
}
// defined below; used by the pong reply in aetherwire_deliver()
static inline bool aetherwire_send_raw(const uint8_t *dst_mac, const uint8_t *data, size_t len, uint8_t flags, aetherwire_qos_t qos);
static bool aetherwire_forward(const uint8_t *wire, size_t wire_len, uint8_t flags, uint8_t ttl, const uint8_t *from);
static aetherwire_peer_t       s_aw_peers[AW_MAX_PEERS] = {0};
static aetherwire_reassembly_t  s_aw_slots[AW_MAX_REASSEMBLY_SLOTS] = {0};

static char                     s_aw_last_msg[AW_MAX_MSG_LEN + 1] = {0};
static char                     s_aw_last_mac[24] = {0};
static int8_t                   s_aw_last_rssi = 0;
static volatile bool            s_aw_has_new = false;

// Security state
static uint8_t                  s_aw_key[32];
static bool                     s_aw_key_set = false;
static bool                     s_aw_require_auth = false;      // drop unsigned non-script traffic
static bool                     s_aw_cluster_filter = true;     // drop frames from other clusters
static uint32_t                 s_aw_tx_counter = 0;
static uint32_t                 s_aw_tx_reserved = 0;
static uint8_t                  s_aw_self_id[6] = {0};
static aetherwire_replay_t      s_aw_replay[AW_MAX_PEERS] = {0};
static aetherwire_counter_persist_cb_t s_aw_ctr_persist_cb = NULL;
static aetherwire_replay_load_cb_t     s_aw_replay_load_cb = NULL;
static aetherwire_replay_store_cb_t    s_aw_replay_store_cb = NULL;

// Scratch buffers (static to keep them off small task stacks)
static char                     s_aw_fast_buf[AW_CHUNK_PAYLOAD_MAX + 1];
static uint8_t                  s_aw_tx_buf[AW_MAX_WIRE_LEN];

#ifdef ESP_PLATFORM
static portMUX_TYPE             s_aw_mux = portMUX_INITIALIZER_UNLOCKED;
#define AW_LOCK()               taskENTER_CRITICAL(&s_aw_mux)
#define AW_UNLOCK()             taskEXIT_CRITICAL(&s_aw_mux)
#else
#define AW_LOCK()               do {} while (0)
#define AW_UNLOCK()             do {} while (0)
#endif
static ae_mutex_handle_t        s_aw_tx_mutex = NULL;   // serialises s_aw_tx_buf users

// Forward declaration for filesystem write if present
bool fs_write(const char* name, const char* content, size_t len);

// -------------------------------------------------------------
// Silicon Hardware-Assisted CRC-16 (CCITT Polynomial 0x1021)
// -------------------------------------------------------------
static inline uint16_t aetherwire_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

// Format MAC address to string
static inline void aetherwire_format_mac(const uint8_t *mac, char *out, size_t out_cap) {
    snprintf(out, out_cap, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// Parse MAC address from string
static inline bool aetherwire_parse_mac(const char *str, uint8_t *mac) {
    if (!str || strlen(str) < 17) return false;
    unsigned int m[6];
    if (sscanf(str, "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6) {
        for (int i = 0; i < 6; i++) {
            if (m[i] > 0xFF) return false;
            mac[i] = (uint8_t)m[i];
        }
        return true;
    }
    return false;
}

// Identity / address helpers
static inline void aetherwire_self_macs(uint8_t ap[6], uint8_t sta[6]) {
#ifdef ESP_PLATFORM
    memset(ap, 0, 6); memset(sta, 0, 6);
    esp_wifi_get_mac(WIFI_IF_AP, ap);
    esp_wifi_get_mac(WIFI_IF_STA, sta);
#else
    ae_hal_radio_get_mac(ap);
    memcpy(sta, ap, 6);
#endif
}

static inline bool aetherwire_is_bcast(const uint8_t mac[6]) {
    static const uint8_t ff[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    return memcmp(mac, ff, 6) == 0;
}

// -------------------------------------------------------------
// Security configuration API
// -------------------------------------------------------------
// Install the shared mesh key (any length; it is hashed down if > 64 bytes).
// With a key installed, every outgoing message is signed, and signed incoming
// messages are verified. Pass NULL/0 to remove the key.
static inline void aetherwire_set_key(const uint8_t *key, size_t key_len) {
    if (!key || key_len == 0) { memset(s_aw_key, 0, sizeof(s_aw_key)); s_aw_key_set = false; return; }
    // K = HMAC-SHA-256(key, "AetherWire mesh key v1"): fixed-size, domain-separated
    ae_hal_hmac_ctx_t h;
    static const char label[] = "AetherWire mesh key v1";
    ae_hal_hmac_sha256_init(&h, key, key_len);
    ae_hal_hmac_sha256_update(&h, (const uint8_t*)label, sizeof(label) - 1);
    ae_hal_hmac_sha256_final(&h, s_aw_key);
    s_aw_key_set = true;
}
static inline bool aetherwire_has_key(void) { return s_aw_key_set; }
static inline void aetherwire_set_require_auth(bool on) { s_aw_require_auth = on; }
static inline void aetherwire_set_cluster_filter(bool on) { s_aw_cluster_filter = on; }
// Start the TX counter at a value loaded from persistent storage.
static inline void aetherwire_set_tx_counter(uint32_t start) { s_aw_tx_counter = start; s_aw_tx_reserved = start; }
static inline uint32_t aetherwire_get_tx_counter(void) { return s_aw_tx_counter; }
static inline void aetherwire_register_counter_persist(aetherwire_counter_persist_cb_t cb) { s_aw_ctr_persist_cb = cb; }
static inline void aetherwire_register_replay_store(aetherwire_replay_load_cb_t load, aetherwire_replay_store_cb_t store) {
    s_aw_replay_load_cb = load; s_aw_replay_store_cb = store;
}

// Compute the 16-byte tag over cluster, flags, payload and the trailer header.
static inline void aetherwire_compute_tag(uint16_t cluster_id, uint8_t flags,
                                          const uint8_t *msg, size_t msg_len,
                                          const uint8_t trailer_hdr[16], uint8_t tag_out[AW_AUTH_TAG_LEN]) {
    uint8_t full[32];
    uint8_t pre[6] = { 'A', 'W', '1', (uint8_t)(cluster_id >> 8), (uint8_t)(cluster_id & 0xFF),
                       (uint8_t)(flags & (AW_FLAG_BROADCAST | AW_FLAG_SCRIPT | AW_FLAG_ACK | AW_FLAG_ENCRYPTED | AW_FLAG_AUTH)) };
    ae_hal_hmac_ctx_t h;
    ae_hal_hmac_sha256_init(&h, s_aw_key, sizeof(s_aw_key));
    ae_hal_hmac_sha256_update(&h, pre, sizeof(pre));
    ae_hal_hmac_sha256_update(&h, msg, msg_len);
    ae_hal_hmac_sha256_update(&h, trailer_hdr, 16);
    ae_hal_hmac_sha256_final(&h, full);
    memcpy(tag_out, full, AW_AUTH_TAG_LEN);
    memset(full, 0, sizeof(full));
}

// Replay window: accept only strictly increasing counters per authenticated sender.
static bool aetherwire_replay_check_and_update(const uint8_t sender_id[6], uint32_t counter, bool persistent) {
    aetherwire_replay_t *e = NULL, *free_e = NULL;
    for (int i = 0; i < AW_MAX_PEERS; i++) {
        if (s_aw_replay[i].used && memcmp(s_aw_replay[i].sender_id, sender_id, 6) == 0) { e = &s_aw_replay[i]; break; }
        if (!s_aw_replay[i].used && !free_e) free_e = &s_aw_replay[i];
    }
    uint32_t last = 0;
    bool known = false;
    if (e) { last = e->last_counter; known = true; }
    if (persistent && s_aw_replay_load_cb) {
        uint32_t stored = 0;
        if (s_aw_replay_load_cb(sender_id, &stored)) {
            if (!known || stored > last) last = stored;
            known = true;
        }
    }
    if (known && counter <= last) return false;     // replayed or stale
    if (!e) e = free_e ? free_e : &s_aw_replay[counter % AW_MAX_PEERS];
    memcpy(e->sender_id, sender_id, 6);
    e->last_counter = counter;
    e->used = true;
    if (persistent && s_aw_replay_store_cb && !s_aw_defer_store) s_aw_replay_store_cb(sender_id, counter);
    return true;
}

// Script filenames are restricted to [A-Za-z0-9._-]{1,31}, no leading '.', no "..".
static inline bool aetherwire_script_name_ok(const char *name) {
    return ae_hal_safe_filename(name, 31);
}

// -------------------------------------------------------------
// Peer Discovery & Link Quality Tracker
// -------------------------------------------------------------
static void aetherwire_update_peer(const uint8_t *mac, uint16_t cluster_id, int8_t rssi) {
    int64_t now_ms = (int64_t)ae_time_ms();
    int empty_idx = -1;
    int oldest_idx = 0;
    int64_t oldest_time = INT64_MAX;

    for (int i = 0; i < AW_MAX_PEERS; i++) {
        if (s_aw_peers[i].active && memcmp(s_aw_peers[i].mac, mac, 6) == 0) {
            s_aw_peers[i].cluster_id = cluster_id;
            s_aw_peers[i].last_seen_ms = now_ms;
            s_aw_peers[i].rssi = rssi;
            s_aw_peers[i].rx_packets++;
            return;
        }
        if (!s_aw_peers[i].active && empty_idx < 0) {
            empty_idx = i;
        }
        if (s_aw_peers[i].last_seen_ms < oldest_time) {
            oldest_time = s_aw_peers[i].last_seen_ms;
            oldest_idx = i;
        }
    }

    int target = (empty_idx >= 0) ? empty_idx : oldest_idx;
    memcpy(s_aw_peers[target].mac, mac, 6);
    aetherwire_format_mac(mac, s_aw_peers[target].mac_str, sizeof(s_aw_peers[target].mac_str));
    s_aw_peers[target].cluster_id = cluster_id;
    s_aw_peers[target].last_seen_ms = now_ms;
    s_aw_peers[target].rssi = rssi;
    s_aw_peers[target].rx_packets = 1;
    s_aw_peers[target].active = true;
}

// -------------------------------------------------------------
// Message Delivery (authentication, script handling, callbacks)
// -------------------------------------------------------------
// `buf` must have room for len + 1 bytes. Returns true if the message was delivered.
static bool aetherwire_deliver(const uint8_t *src_mac, const char *src_mac_str, char *buf, size_t len,
                               uint16_t cluster_id, uint8_t flags, int8_t rssi) {
    bool authed = false;

    if (flags & AW_FLAG_AUTH) {
        if (len < AW_AUTH_TRAILER_LEN) return false;
        size_t body_len = len - AW_AUTH_TRAILER_LEN;
        const uint8_t *tr = (const uint8_t*)buf + body_len;
        if (s_aw_key_set) {
            uint8_t tag[AW_AUTH_TAG_LEN];
            aetherwire_compute_tag(cluster_id, flags, (const uint8_t*)buf, body_len, tr, tag);
            if (!ae_hal_ct_equal(tag, tr + 16, AW_AUTH_TAG_LEN)) {
                printf("[AetherWire] Dropped message from %s: bad authentication tag\n", src_mac_str);
                return false;
            }
            // Destination binding: broadcast, or one of our own interface addresses
            const uint8_t *dst = tr + 6;
            bool for_us = true;
            if (!aetherwire_is_bcast(dst)) {
                uint8_t ap[6], sta[6];
                aetherwire_self_macs(ap, sta);
                for_us = (memcmp(dst, ap, 6) == 0 || memcmp(dst, sta, 6) == 0);
            }
            // TEST-ONLY relay: only signed script pushes with hops left are forwarded
            bool relay = s_aw_relay && (flags & AW_FLAG_SCRIPT) && s_aw_rx_ttl > 1;
            if (!for_us && !relay) return false;
            if (relay && memcmp(tr, s_aw_self_id, 6) == 0) return false;   // our own push echoed back
            uint32_t ctr = ((uint32_t)tr[12] << 24) | ((uint32_t)tr[13] << 16) | ((uint32_t)tr[14] << 8) | tr[15];
            if (!aetherwire_replay_check_and_update(tr, ctr, (flags & AW_FLAG_SCRIPT) != 0)) {
                if (s_aw_relay && s_aw_rx_ttl < AW_TTL_DEFAULT) { s_aw_relay_dups++; return false; }  // copy via another relay
                printf("[AetherWire] Dropped replayed/stale message from %s (counter %u)\n", src_mac_str, (unsigned)ctr);
                return false;
            }
#ifdef ESP_PLATFORM
            if (s_aw_jobq && (flags & AW_FLAG_SCRIPT)) {
                // Fix 1: hand everything slow to the worker; the radio task returns at once.
                aw_job_t *j = (aw_job_t *)malloc(sizeof(aw_job_t) + len + 1);
                if (!j) { s_aw_jobs_dropped++; return false; }
                j->len = (uint16_t)len; j->flags = flags; j->ttl = s_aw_rx_ttl; j->rssi = rssi;
                j->forward = relay; j->for_us = for_us;
                memcpy(j->src_mac, src_mac, 6);
                strncpy(j->src_str, src_mac_str, sizeof(j->src_str) - 1); j->src_str[sizeof(j->src_str) - 1] = '\0';
                memcpy(j->origin, tr, 6); j->ctr = ctr;
                memcpy(j->data, buf, len); j->data[len] = '\0';
                if (xQueueSend(s_aw_jobq, &j, 0) != pdTRUE) { free(j); s_aw_jobs_dropped++; return false; }
                return true;
            }
#endif
            if (relay) {
                // Forward the original bytes (body + trailer) before they are modified below.
                aetherwire_forward((const uint8_t *)buf, len, flags, (uint8_t)(s_aw_rx_ttl - 1), src_mac);
                if (!for_us) return false;
            }
            if (s_aw_relay && (flags & AW_FLAG_SCRIPT)) {
                printf("[AetherWire relay] script from origin %02X:%02X:%02X:%02X:%02X:%02X counter %u arrived after %d hop(s) via %s\n",
                       tr[0], tr[1], tr[2], tr[3], tr[4], tr[5], (unsigned)ctr,
                       (int)AW_TTL_DEFAULT - (int)s_aw_rx_ttl + 1, src_mac_str);
            }
            authed = true;
        }
        // Strip the trailer. Without a key the content is delivered as unverified.
        len = body_len;
        buf[len] = '\0';
        if (!authed) flags &= (uint8_t)~AW_FLAG_AUTH;
    }

    if (!authed && s_aw_require_auth) return false;

    if ((flags & AW_FLAG_SCRIPT) && !authed) {
#if defined(AETHERWIRE_ALLOW_UNSIGNED_SCRIPTS) && AETHERWIRE_ALLOW_UNSIGNED_SCRIPTS
        printf("[AetherWire OTA] WARNING: accepting UNSIGNED script from %s (insecure build option)\n", src_mac_str);
#else
        printf("[AetherWire OTA] Rejected unsigned script from %s (install a mesh key with aetherwire_set_key())\n", src_mac_str);
        return false;
#endif
    }

    buf[len] = '\0';

    // Publish as "last message" for the interpreter / shell (locked: RX runs in the Wi-Fi task)
    AW_LOCK();
    size_t cpy = len < AW_MAX_MSG_LEN ? len : AW_MAX_MSG_LEN;
    memcpy(s_aw_last_msg, buf, cpy);
    s_aw_last_msg[cpy] = '\0';
    strncpy(s_aw_last_mac, src_mac_str, sizeof(s_aw_last_mac) - 1);
    s_aw_last_mac[sizeof(s_aw_last_mac) - 1] = '\0';
    s_aw_last_rssi = rssi;
    s_aw_has_new = true;
    AW_UNLOCK();

    // Live distributed script update (Aether-OTA)
    // Ping/pong is handled here, in the radio path, so replies do not depend on the
    // console task (which may be busy running a script).
    if (!(flags & AW_FLAG_SCRIPT) && len >= AW_PING_MAGIC_LEN + 4) {
        if (memcmp(buf, AW_PING_MAGIC, AW_PING_MAGIC_LEN) == 0) {
            memcpy(buf, AW_PONG_MAGIC, AW_PING_MAGIC_LEN);
            aetherwire_send_raw(src_mac, (const uint8_t *)buf, len, AW_FLAG_UNICAST, AW_QOS_CRITICAL);
            return true;
        }
        if (memcmp(buf, AW_PONG_MAGIC, AW_PING_MAGIC_LEN) == 0) {
            uint32_t seq;
            memcpy(&seq, buf + AW_PING_MAGIC_LEN, 4);
            int64_t now = aw_now_us();
            AW_PING_LOCK();                       // the console task may free the buffers
            if (s_aw_ping_rtt_us && seq < s_aw_ping_n && s_aw_ping_sent_us[seq] > 0 && s_aw_ping_rtt_us[seq] < 0)
                s_aw_ping_rtt_us[seq] = now - s_aw_ping_sent_us[seq];
            AW_PING_UNLOCK();
            return true;
        }
    }

    if (flags & AW_FLAG_SCRIPT) {
        char *nl = memchr(buf, '\n', len);
        if (nl) {
            *nl = '\0';
            const char *filename = buf;
            const char *script_code = nl + 1;
            size_t script_len = len - (size_t)(script_code - buf);
            if (!aetherwire_script_name_ok(filename)) {
                printf("[AetherWire OTA] Rejected script with unsafe filename from %s\n", src_mac_str);
                return false;
            }
            printf("\n[AetherWire OTA] Received %s script update: '%s' (%u bytes) from %s\n",
                   authed ? "signed" : "UNSIGNED", filename, (unsigned int)script_len, src_mac_str);
            s_aw_scripts_rx++;
#ifdef ESP_PLATFORM
            if (fs_write(filename, script_code, script_len)) {
                printf("[AetherWire OTA] Script written to Flash CAS (/aetherfs/%s). Hot-reloading...\n", filename);
            } else {
                printf("[AetherWire OTA] Failed to store script '%s'\n", filename);
            }
#endif
            if (s_aw_script_cb) {
                s_aw_script_cb(filename, script_code, script_len);
            }
            *nl = '\n';   // restore so the application callback sees the original message
        }
    }

    if (s_aw_rx_cb) {
        s_aw_rx_cb(src_mac, src_mac_str, (const uint8_t*)buf, len, rssi, flags);
    }
    return true;
}

// Backwards-compatible wrapper (kept for callers of the old internal API)
__attribute__((unused)) static void aetherwire_handle_completed_msg(aetherwire_reassembly_t *slot) {
    aetherwire_deliver(slot->src_mac, slot->src_mac_str, slot->buffer, slot->total_bytes,
                       s_aw_cluster_id, slot->flags, slot->rssi);
    slot->active = false;
}

// -------------------------------------------------------------
// Physical Frame Dispatcher & Parser (Silicon & Radio Agnostic)
// -------------------------------------------------------------
static void aetherwire_process_rx_packet(const uint8_t *src_mac, const uint8_t *data, int data_len, int8_t rssi) {
    if (data_len > 0) { s_aw_rx_frames++; s_aw_rx_bytes += (uint32_t)data_len; }
    if (!data || data_len < (int)(sizeof(aetherwire_hdr_t) + sizeof(uint16_t))) {
        return;
    }

    aetherwire_hdr_t hdr;                               // copy: `data` may be unaligned
    memcpy(&hdr, data, sizeof(hdr));
    const uint8_t *payload = data + sizeof(aetherwire_hdr_t);

    // Check magic signature ('A', 'W') and protocol version
    if (hdr.magic[0] != AETHERWIRE_MAGIC_0 || hdr.magic[1] != AETHERWIRE_MAGIC_1) return;
    if (hdr.version != AETHERWIRE_VERSION) return;

    // Structural validation before anything else touches the frame
    if (hdr.payload_len == 0 || hdr.payload_len > AW_CHUNK_PAYLOAD_MAX) return;
    if (hdr.total_chunks == 0 || hdr.total_chunks > AW_MAX_CHUNKS) return;
    if (hdr.chunk_idx >= hdr.total_chunks) return;
    if (hdr.chunk_idx + 1 < hdr.total_chunks && hdr.payload_len != AW_CHUNK_PAYLOAD_MAX) return;

    // Verify CRC-16
    size_t payload_and_hdr_len = sizeof(aetherwire_hdr_t) + hdr.payload_len;
    if (data_len < (int)(payload_and_hdr_len + sizeof(uint16_t))) return;
    uint16_t rx_crc = (uint16_t)((data[payload_and_hdr_len] << 8) | data[payload_and_hdr_len + 1]);
    if (rx_crc != aetherwire_crc16(data, payload_and_hdr_len)) {
        return; // CRC mismatch, discard corrupted RF frame
    }

    // Cluster isolation
    if (s_aw_cluster_filter && hdr.cluster_id != s_aw_cluster_id) return;

    if (!src_mac) src_mac = (const uint8_t*)"\xAE\x00\x10\x24\x55\xAA";

    // TEST-ONLY topology filter: with a hear-list set, frames from other radios are ignored
    if (s_aw_hear_n > 0) {
        bool heard = false;
        for (int i = 0; i < s_aw_hear_n; i++) if (memcmp(s_aw_hear[i], src_mac, 6) == 0) { heard = true; break; }
        if (!heard) { s_aw_heard_dropped++; return; }
    }
    int64_t now_ms = (int64_t)ae_time_ms();

    // Update peer tracking table
    aetherwire_update_peer(src_mac, hdr.cluster_id, rssi);

    char mac_str[18];
    aetherwire_format_mac(src_mac, mac_str, sizeof(mac_str));

    // Single unfragmented packet fast path (static buffer: no 4 KB struct on the Wi-Fi task stack)
    if (hdr.total_chunks == 1) {
        memcpy(s_aw_fast_buf, payload, hdr.payload_len);
        s_aw_fast_buf[hdr.payload_len] = '\0';
        s_aw_rx_ttl = hdr.ttl;
        aetherwire_deliver(src_mac, mac_str, s_aw_fast_buf, hdr.payload_len, hdr.cluster_id, hdr.flags, rssi);
        return;
    }

    // Expire stale slots first so abandoned partial messages cannot pin every slot
    for (int i = 0; i < AW_MAX_REASSEMBLY_SLOTS; i++) {
        if (s_aw_slots[i].active && (now_ms - s_aw_slots[i].start_time_ms > AW_REASSEMBLY_TIMEOUT_MS)) {
            s_aw_slots[i].active = false;
        }
    }

    aetherwire_reassembly_t *target_slot = NULL;
    for (int i = 0; i < AW_MAX_REASSEMBLY_SLOTS; i++) {
        if (s_aw_slots[i].active &&
            s_aw_slots[i].msg_id == hdr.msg_id &&
            memcmp(s_aw_slots[i].src_mac, src_mac, 6) == 0) {
            target_slot = &s_aw_slots[i];
            break;
        }
    }

    if (target_slot && (target_slot->total_chunks != hdr.total_chunks ||
                        ((target_slot->flags ^ hdr.flags) & (uint8_t)~AW_FLAG_FRAGMENT) != 0)) {
        return; // inconsistent with the message already being assembled
    }

    if (!target_slot) {
        int victim = -1;
        int64_t oldest = INT64_MAX;
        for (int i = 0; i < AW_MAX_REASSEMBLY_SLOTS; i++) {
            if (!s_aw_slots[i].active) { victim = i; break; }
            if (s_aw_slots[i].start_time_ms < oldest) { oldest = s_aw_slots[i].start_time_ms; victim = i; }
        }
        target_slot = &s_aw_slots[victim];
        target_slot->active = false;
        target_slot->received_mask = 0;
        target_slot->chunks_received = 0;
        target_slot->total_bytes = 0;
        target_slot->last_chunk_len = 0;
        memcpy(target_slot->src_mac, src_mac, 6);
        memcpy(target_slot->src_mac_str, mac_str, sizeof(target_slot->src_mac_str));
        target_slot->msg_id = hdr.msg_id;
        target_slot->flags = hdr.flags;
        target_slot->total_chunks = hdr.total_chunks;
        target_slot->ttl = hdr.ttl;
        target_slot->start_time_ms = now_ms;
        target_slot->active = true;
    }

    uint8_t chunk_idx = hdr.chunk_idx;
    if (!(target_slot->received_mask & (1UL << chunk_idx))) {
        size_t offset = (size_t)chunk_idx * AW_CHUNK_PAYLOAD_MAX;
        if (offset + hdr.payload_len <= AW_MAX_WIRE_LEN) {
            memcpy(target_slot->buffer + offset, payload, hdr.payload_len);
            target_slot->received_mask |= (1UL << chunk_idx);
            target_slot->chunks_received++;
            target_slot->rssi = rssi;
            if (chunk_idx + 1 == hdr.total_chunks) target_slot->last_chunk_len = hdr.payload_len;
        }
    }

    // Check if all chunks have been reassembled
    if (target_slot->chunks_received >= target_slot->total_chunks) {
        target_slot->total_bytes = (size_t)(target_slot->total_chunks - 1) * AW_CHUNK_PAYLOAD_MAX
                                   + target_slot->last_chunk_len;
        s_aw_rx_ttl = target_slot->ttl;
        aetherwire_deliver(target_slot->src_mac, target_slot->src_mac_str, target_slot->buffer,
                           target_slot->total_bytes, hdr.cluster_id, target_slot->flags, target_slot->rssi);
        target_slot->active = false;
    }
}

#ifndef ESP_PLATFORM
// Adapter with the exact HAL callback signature (calling through a mismatched
// function-pointer type is undefined behaviour).
static void aetherwire_hal_rx_adapter(const uint8_t *mac, const uint8_t *payload, size_t len, int rssi) {
    if (len > (size_t)INT32_MAX) return;
    aetherwire_process_rx_packet(mac, payload, (int)len, (int8_t)rssi);
}
#endif

#ifdef ESP_PLATFORM
static void aw_worker_task(void *arg);
static void aw_send_done_cb(const esp_now_send_info_t *tx, esp_now_send_status_t st) {
    if (tx && tx->des_addr && memcmp(tx->des_addr, s_aw_tx_pending, 6) != 0) return;   // not the fragment we wait for
    s_aw_tx_status = (int)st;
    if (s_aw_txsem) xSemaphoreGive(s_aw_txsem);
}
static void aetherwire_raw_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int data_len) {
    if (!s_aw_rx_task) s_aw_rx_task = xTaskGetCurrentTaskHandle();
    const uint8_t *src_mac = info ? info->src_addr : (const uint8_t*)"\0\0\0\0\0\0";
    int8_t rssi = (info && info->rx_ctrl) ? info->rx_ctrl->rssi : 0;
    aetherwire_process_rx_packet(src_mac, data, data_len, rssi);
}
#endif

// -------------------------------------------------------------
// Public C API Implementation
// -------------------------------------------------------------

// Initialize AetherWire Radio Layer
static inline bool aetherwire_init(uint16_t cluster_id, uint8_t channel) {
    if (!s_aw_tx_mutex) s_aw_tx_mutex = ae_mutex_create();
    if (s_aw_initialized) {
        s_aw_cluster_id = cluster_id;
        s_aw_channel = channel;
        return true;
    }

#ifdef ESP_PLATFORM
    esp_err_t err = esp_now_init();
    if (err != ESP_OK) {
        printf("[AetherWire] ESP-NOW init failed: 0x%x\n", err);
        return false;
    }
    esp_now_register_recv_cb(aetherwire_raw_recv_cb);

    // Register broadcast peer (FF:FF:FF:FF:FF:FF)
    esp_now_peer_info_t bcast_peer = {0};
    memset(bcast_peer.peer_addr, 0xFF, 6);
    bcast_peer.channel = channel;
    bcast_peer.encrypt = false;
    bcast_peer.ifidx = WIFI_IF_AP;
    esp_now_add_peer(&bcast_peer);
    esp_wifi_get_mac(WIFI_IF_STA, s_aw_self_id);   // stable sender identity for signatures
    // TEST-ONLY fixes: send-done callback (per-fragment ACK), job queue and worker task
    if (!s_aw_txsem) s_aw_txsem = xSemaphoreCreateBinary();
    esp_now_register_send_cb(aw_send_done_cb);
    if (!s_aw_jobq) {
        s_aw_jobq = xQueueCreate(48, sizeof(aw_job_t *));
        if (s_aw_jobq && xTaskCreate(aw_worker_task, "aw_worker", 8192, NULL, 6, NULL) == pdPASS) s_aw_defer_store = true;
        else printf("[AetherWire] worker task not started; processing stays in the radio task\n");
    }
#else
    ae_hal_radio_register_rx(aetherwire_hal_rx_adapter);
    ae_hal_radio_get_mac(s_aw_self_id);
#endif

    s_aw_cluster_id = cluster_id;
    s_aw_channel = channel;
    s_aw_initialized = true;
    printf("[AetherWire] Initialized! Cluster ID: 0x%04X, Channel: %d (Carrier-Grade Mesh Ready)\n",
           cluster_id, channel);
    return true;
}

// Low-level chunk transmission helper
static inline bool aetherwire_send_chunk(const uint8_t *dst_mac, const aetherwire_hdr_t *hdr, const uint8_t *payload) {
    uint8_t packet_buf[sizeof(aetherwire_hdr_t) + AW_CHUNK_PAYLOAD_MAX + sizeof(uint16_t)];
    if (hdr->payload_len > AW_CHUNK_PAYLOAD_MAX) return false;
    size_t packet_size = sizeof(aetherwire_hdr_t) + hdr->payload_len;

    memcpy(packet_buf, hdr, sizeof(aetherwire_hdr_t));
    if (hdr->payload_len > 0 && payload) {
        memcpy(packet_buf + sizeof(aetherwire_hdr_t), payload, hdr->payload_len);
    }

    uint16_t crc = aetherwire_crc16(packet_buf, packet_size);
    packet_buf[packet_size] = (uint8_t)(crc >> 8);
    packet_buf[packet_size + 1] = (uint8_t)(crc & 0xFF);
    packet_size += sizeof(uint16_t);

#ifdef ESP_PLATFORM
    // Auto-add unicast peer if not already existing
    bool is_bcast = aetherwire_is_bcast(dst_mac);
    if (!is_bcast && !esp_now_is_peer_exist(dst_mac)) {
        esp_now_peer_info_t peer = {0};
        memcpy(peer.peer_addr, dst_mac, 6);
        peer.channel = s_aw_channel;
        peer.encrypt = false;
        peer.ifidx = WIFI_IF_AP;
        esp_now_add_peer(&peer);
    }

    esp_err_t err = esp_now_send(dst_mac, packet_buf, packet_size);
    bool sent = (err == ESP_OK);
#else
    bool sent = ae_hal_radio_send_raw(dst_mac, packet_buf, packet_size);
#endif
    if (sent) { s_aw_tx_frames++; s_aw_tx_bytes += (uint32_t)packet_size; }
    return sent;
}

// TEST-ONLY fix 2: unicast one fragment and wait for the MAC-layer ACK (send-done
// callback); retry up to 3 more times. Never called from the Wi-Fi task.
static bool aw_send_chunk_acked(const uint8_t *dst_mac, const aetherwire_hdr_t *hdr, const uint8_t *payload) {
#ifdef ESP_PLATFORM
    if (!s_aw_txsem || xTaskGetCurrentTaskHandle() == s_aw_rx_task) return aetherwire_send_chunk(dst_mac, hdr, payload);
    for (int attempt = 0; attempt < 4; attempt++) {
        if (attempt) s_aw_tx_retries++;
        xSemaphoreTake(s_aw_txsem, 0);                  // clear a stale signal
        memcpy(s_aw_tx_pending, dst_mac, 6);
        s_aw_tx_status = -1;
        if (!aetherwire_send_chunk(dst_mac, hdr, payload)) { vTaskDelay(pdMS_TO_TICKS(2)); continue; }
        if (xSemaphoreTake(s_aw_txsem, pdMS_TO_TICKS(50)) == pdTRUE && s_aw_tx_status == ESP_NOW_SEND_SUCCESS) return true;
    }
    s_aw_tx_fail++;
    return false;
#else
    return aetherwire_send_chunk(dst_mac, hdr, payload);
#endif
}

// Send one fragment of a script push: to every neighbour (acked unicast) when the
// test chain is set, otherwise as before. `skip` = neighbour it came from (or NULL).
static bool aw_send_script_chunk(const uint8_t *dst_mac, const aetherwire_hdr_t *hdr, const uint8_t *payload,
                                 const uint8_t *skip) {
    if (s_aw_nbr_n == 0 || !aetherwire_is_bcast(dst_mac)) return aetherwire_send_chunk(dst_mac, hdr, payload);
    bool ok = true;
    for (int k = 0; k < s_aw_nbr_n; k++) {
        if (skip && memcmp(skip, s_aw_nbr[k], 6) == 0) continue;
        if (!aw_send_chunk_acked(s_aw_nbr[k], hdr, payload)) ok = false;
    }
    return ok;
}

// Transmit arbitrary-length payload (auto-fragmented, signed when a mesh key is installed)
static inline bool aetherwire_send_raw(const uint8_t *dst_mac, const uint8_t *data, size_t len, uint8_t flags, aetherwire_qos_t qos) {
    if (!s_aw_initialized) aetherwire_init(s_aw_cluster_id, s_aw_channel);
    if (!data || len == 0) return false;
    if (len > AW_MAX_MSG_LEN) return false;   // reject instead of silently truncating

#ifdef ESP_PLATFORM
    // The Wi-Fi task (pong replies) must not block behind a worker waiting for ACKs.
    if (s_aw_tx_mutex) {
        if (s_aw_rx_task && xTaskGetCurrentTaskHandle() == s_aw_rx_task) { if (!ae_mutex_lock(s_aw_tx_mutex, 20)) return false; }
        else ae_mutex_lock(s_aw_tx_mutex, 0xFFFFFFFF);
    }
#else
    if (s_aw_tx_mutex) ae_mutex_lock(s_aw_tx_mutex, 0xFFFFFFFF);
#endif

    const uint8_t *wire = data;
    size_t wire_len = len;
    if (s_aw_key_set) {
        flags |= AW_FLAG_AUTH;
        AW_LOCK();
        uint32_t ctr = ++s_aw_tx_counter;
        bool persist = (ctr >= s_aw_tx_reserved);
        uint32_t reserve_to = ctr + AW_CTR_RESERVE;
        if (persist) s_aw_tx_reserved = reserve_to;
        AW_UNLOCK();
        if (persist && s_aw_ctr_persist_cb) s_aw_ctr_persist_cb(reserve_to);

        memcpy(s_aw_tx_buf, data, len);
        uint8_t *tr = s_aw_tx_buf + len;
        memcpy(tr, s_aw_self_id, 6);
        memcpy(tr + 6, dst_mac, 6);
        tr[12] = (uint8_t)(ctr >> 24); tr[13] = (uint8_t)(ctr >> 16);
        tr[14] = (uint8_t)(ctr >> 8);  tr[15] = (uint8_t)ctr;
        aetherwire_compute_tag(s_aw_cluster_id, flags, data, len, tr, tr + 16);
        wire = s_aw_tx_buf;
        wire_len = len + AW_AUTH_TRAILER_LEN;
    }

    uint16_t current_msg_id = ++s_aw_msg_seq;
    uint8_t total_chunks = (uint8_t)((wire_len + AW_CHUNK_PAYLOAD_MAX - 1) / AW_CHUNK_PAYLOAD_MAX);
    if (total_chunks == 0) total_chunks = 1;

    bool all_ok = true;
    for (uint8_t i = 0; i < total_chunks; i++) {
        size_t offset = (size_t)i * AW_CHUNK_PAYLOAD_MAX;
        size_t chunk_len = wire_len - offset;
        if (chunk_len > AW_CHUNK_PAYLOAD_MAX) chunk_len = AW_CHUNK_PAYLOAD_MAX;

        aetherwire_hdr_t hdr = {
            .magic = { AETHERWIRE_MAGIC_0, AETHERWIRE_MAGIC_1 },
            .version = AETHERWIRE_VERSION,
            .flags = (uint8_t)(flags | (total_chunks > 1 ? AW_FLAG_FRAGMENT : 0)),
            .qos = (uint8_t)qos,
            .ttl = AW_TTL_DEFAULT,
            .cluster_id = s_aw_cluster_id,
            .msg_id = current_msg_id,
            .chunk_idx = i,
            .total_chunks = total_chunks,
            .payload_len = (uint8_t)chunk_len
        };

        bool ok = (flags & AW_FLAG_SCRIPT) && s_aw_relay ? aw_send_script_chunk(dst_mac, &hdr, wire + offset, NULL)
                                                         : aetherwire_send_chunk(dst_mac, &hdr, wire + offset);
        if (!ok) all_ok = false;
    }
    if (s_aw_tx_mutex) ae_mutex_unlock(s_aw_tx_mutex);
    return all_ok;
}

// TEST-ONLY relay: rebroadcast an already-signed message (body + trailer, unchanged)
// with a new message id and the given ttl. Not re-signed: receivers verify the origin.
static bool aetherwire_forward(const uint8_t *wire, size_t wire_len, uint8_t flags, uint8_t ttl, const uint8_t *from) {
    static const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    if (!wire || wire_len == 0 || wire_len > AW_MAX_WIRE_LEN) return false;
    if (s_aw_tx_mutex) ae_mutex_lock(s_aw_tx_mutex, 0xFFFFFFFF);
    uint16_t msg_id = ++s_aw_msg_seq;
    uint8_t total_chunks = (uint8_t)((wire_len + AW_CHUNK_PAYLOAD_MAX - 1) / AW_CHUNK_PAYLOAD_MAX);
    flags = (uint8_t)(flags & (uint8_t)~AW_FLAG_FRAGMENT);
    bool all_ok = true;
    for (uint8_t i = 0; i < total_chunks; i++) {
        size_t offset = (size_t)i * AW_CHUNK_PAYLOAD_MAX;
        size_t chunk_len = wire_len - offset;
        if (chunk_len > AW_CHUNK_PAYLOAD_MAX) chunk_len = AW_CHUNK_PAYLOAD_MAX;
        aetherwire_hdr_t hdr = {
            .magic = { AETHERWIRE_MAGIC_0, AETHERWIRE_MAGIC_1 },
            .version = AETHERWIRE_VERSION,
            .flags = (uint8_t)(flags | (total_chunks > 1 ? AW_FLAG_FRAGMENT : 0)),
            .qos = (uint8_t)AW_QOS_CRITICAL,
            .ttl = ttl,
            .cluster_id = s_aw_cluster_id,
            .msg_id = msg_id,
            .chunk_idx = i,
            .total_chunks = total_chunks,
            .payload_len = (uint8_t)chunk_len
        };
        if (!aw_send_script_chunk(bcast, &hdr, wire + offset, from)) all_ok = false;   // acked unicast to neighbours
    }
    if (s_aw_tx_mutex) ae_mutex_unlock(s_aw_tx_mutex);
    s_aw_relayed++;
    return all_ok;
}


// TEST-ONLY: neighbours for acked unicast (radio/SoftAP MACs)
static inline void aetherwire_nbr_clear(void) { s_aw_nbr_n = 0; }
static inline bool aetherwire_nbr_add(const uint8_t mac[6]) {
    if (s_aw_nbr_n >= AW_NBR_MAX) return false;
    memcpy(s_aw_nbr[s_aw_nbr_n++], mac, 6);
    return true;
}

#ifdef ESP_PLATFORM
// Local delivery of one push: save the script to flash and hand it to the interpreter.
static void aw_local_deliver(aw_job_t *j) {
    size_t len = (size_t)j->len - AW_AUTH_TRAILER_LEN;
    char *buf = j->data;
    buf[len] = '\0';
    AW_LOCK();
    size_t cpy = len < AW_MAX_MSG_LEN ? len : AW_MAX_MSG_LEN;
    memcpy(s_aw_last_msg, buf, cpy);
    s_aw_last_msg[cpy] = '\0';
    strncpy(s_aw_last_mac, j->src_str, sizeof(s_aw_last_mac) - 1);
    s_aw_last_mac[sizeof(s_aw_last_mac) - 1] = '\0';
    s_aw_last_rssi = j->rssi;
    s_aw_has_new = true;
    AW_UNLOCK();
    char *nl = memchr(buf, '\n', len);
    if (nl) {
        *nl = '\0';
        const char *code = nl + 1;
        size_t code_len = len - (size_t)(code - buf);
        if (!aetherwire_script_name_ok(buf)) {
            printf("[AetherWire OTA] Rejected script with unsafe filename from %s\n", j->src_str);
        } else {
            printf("\n[AetherWire OTA] Received signed script update: '%s' (%u bytes) from %s\n",
                   buf, (unsigned)code_len, j->src_str);
            s_aw_scripts_rx++;
            if (fs_write(buf, code, code_len))
                printf("[AetherWire OTA] Script written to Flash CAS (/aetherfs/%s). Hot-reloading...\n", buf);
            else
                printf("[AetherWire OTA] Failed to store script '%s'\n", buf);
            if (s_aw_script_cb) s_aw_script_cb(buf, code, code_len);
        }
        *nl = '\n';
    }
    if (s_aw_rx_cb) s_aw_rx_cb(j->src_mac, j->src_str, (const uint8_t *)buf, len, j->rssi, j->flags);
}

// TEST-ONLY fix 1 + 3: everything slow runs here, not in the radio task. Every push is
// forwarded at once; the slow local work (replay-counter NVS write, flash write, script
// hand-off) is done only for the newest push once the queue has been empty for 20 ms.
// The newer script replaces the older one anyway, so a burst costs one flash write.
#define AW_PEND_ORIGINS 4
static void aw_worker_task(void *arg) {
    (void)arg;
    aw_job_t *j = NULL, *pending = NULL;
    uint8_t  ctr_origin[AW_PEND_ORIGINS][6];
    uint32_t ctr_value[AW_PEND_ORIGINS];
    int      ctr_n = 0;
    for (;;) {
        TickType_t wait = (pending || ctr_n) ? pdMS_TO_TICKS(20) : portMAX_DELAY;
        if (xQueueReceive(s_aw_jobq, &j, wait) == pdTRUE) {
            if (!j) continue;
            if (j->forward) aetherwire_forward((const uint8_t *)j->data, j->len, j->flags, (uint8_t)(j->ttl - 1), j->src_mac);
            // remember the newest counter per origin; written to NVS when the burst ends
            int k;
            for (k = 0; k < ctr_n; k++) if (memcmp(ctr_origin[k], j->origin, 6) == 0) break;
            if (k == ctr_n && ctr_n < AW_PEND_ORIGINS) { memcpy(ctr_origin[ctr_n], j->origin, 6); ctr_n++; }
            if (k < ctr_n) ctr_value[k] = j->ctr;
            else if (s_aw_replay_store_cb) s_aw_replay_store_cb(j->origin, j->ctr);   // table full: write now
            if (j->for_us && j->len >= AW_AUTH_TRAILER_LEN) {
                if (s_aw_relay)
                    printf("[AetherWire relay] script from origin %02X:%02X:%02X:%02X:%02X:%02X counter %u arrived after %d hop(s) via %s\n",
                           j->origin[0], j->origin[1], j->origin[2], j->origin[3], j->origin[4], j->origin[5], (unsigned)j->ctr,
                           (int)AW_TTL_DEFAULT - (int)j->ttl + 1, j->src_str);
                if (pending) { free(pending); s_aw_coalesced++; }
                pending = j;
            } else {
                free(j);
            }
            continue;
        }
        // queue idle: do the slow work once
        for (int k = 0; k < ctr_n; k++) if (s_aw_replay_store_cb) s_aw_replay_store_cb(ctr_origin[k], ctr_value[k]);
        ctr_n = 0;
        if (pending) { aw_local_deliver(pending); free(pending); pending = NULL; }
    }
}
#endif

static inline void aetherwire_set_relay(bool on) { s_aw_relay = on; }
static inline bool aetherwire_get_relay(void) { return s_aw_relay; }
static inline void aetherwire_hear_clear(void) { s_aw_hear_n = 0; }
static inline bool aetherwire_hear_add(const char *mac_str) {
    uint8_t mac[6];
    if (s_aw_hear_n >= AW_HEAR_MAX || !aetherwire_parse_mac(mac_str, mac)) return false;
    memcpy(s_aw_hear[s_aw_hear_n++], mac, 6);
    return true;
}
static inline void aetherwire_relay_status(void) {
    printf("[AetherWire relay] relay=%s ttl=%d relayed=%u dups=%u heard_dropped=%u tx_retries=%u tx_fail=%u jobs_dropped=%u coalesced=%u nbrs=%d hear=",
           s_aw_relay ? "on" : "off", AW_TTL_DEFAULT, (unsigned)s_aw_relayed, (unsigned)s_aw_relay_dups,
           (unsigned)s_aw_heard_dropped, (unsigned)s_aw_tx_retries, (unsigned)s_aw_tx_fail, (unsigned)s_aw_jobs_dropped, (unsigned)s_aw_coalesced, s_aw_nbr_n);
    if (s_aw_hear_n == 0) printf("all");
    for (int i = 0; i < s_aw_hear_n; i++)
        printf("%s%02X:%02X:%02X:%02X:%02X:%02X", i ? "," : "", s_aw_hear[i][0], s_aw_hear[i][1],
               s_aw_hear[i][2], s_aw_hear[i][3], s_aw_hear[i][4], s_aw_hear[i][5]);
    printf("\n");
}

// Send unicast message by MAC string
static inline bool aetherwire_send(const char *mac_str, const uint8_t *data, size_t len, aetherwire_qos_t qos) {
    uint8_t mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t flags = AW_FLAG_UNICAST;
    if (!mac_str || strcmp(mac_str, "BROADCAST") == 0 || strcmp(mac_str, "FF:FF:FF:FF:FF:FF") == 0) {
        flags = AW_FLAG_BROADCAST;
    } else if (!aetherwire_parse_mac(mac_str, mac)) {
        return false;   // malformed address: do not silently broadcast
    }
    return aetherwire_send_raw(mac, data, len, flags, qos);
}

// Send broadcast message to entire cluster
static inline bool aetherwire_broadcast(const uint8_t *data, size_t len, aetherwire_qos_t qos) {
    uint8_t bcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    return aetherwire_send_raw(bcast_mac, data, len, AW_FLAG_BROADCAST, qos);
}

// Distributed Live Script Push (Aether-OTA)
static inline bool aetherwire_push_script(const char *mac_str, const char *filename, const char *code) {
    if (!filename || !code) return false;
    if (!aetherwire_script_name_ok(filename)) return false;
    static char s_aw_push_buf[AW_MAX_MSG_LEN + 1];
    int written = snprintf(s_aw_push_buf, sizeof(s_aw_push_buf), "%s\n%s", filename, code);
    if (written <= 0 || (size_t)written > AW_MAX_MSG_LEN) return false;

    uint8_t mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    uint8_t flags = AW_FLAG_SCRIPT | (mac_str ? AW_FLAG_UNICAST : AW_FLAG_BROADCAST);
    if (mac_str && !aetherwire_parse_mac(mac_str, mac)) return false;
    if (!s_aw_key_set) {
        printf("[AetherWire OTA] Note: no mesh key installed; receivers will reject this unsigned script.\n");
    }

    return aetherwire_send_raw(mac, (const uint8_t*)s_aw_push_buf, (size_t)written, flags, AW_QOS_CRITICAL);
}

static inline void aetherwire_get_stats(uint32_t *tx_frames, uint32_t *tx_bytes, uint32_t *rx_frames,
                                       uint32_t *rx_bytes, uint32_t *scripts_rx) {
    if (tx_frames) *tx_frames = s_aw_tx_frames;
    if (tx_bytes) *tx_bytes = s_aw_tx_bytes;
    if (rx_frames) *rx_frames = s_aw_rx_frames;
    if (rx_bytes) *rx_bytes = s_aw_rx_bytes;
    if (scripts_rx) *scripts_rx = s_aw_scripts_rx;
}

// Frees the ping buffers (call after reading the results).
static inline void aetherwire_ping_free(void) {
    AW_PING_LOCK();
    int64_t *a = s_aw_ping_sent_us, *b = s_aw_ping_rtt_us;
    s_aw_ping_sent_us = NULL; s_aw_ping_rtt_us = NULL; s_aw_ping_n = 0;
    AW_PING_UNLOCK();
    free(a); free(b);
}

// RTT of ping `i` in us, or -1 if lost / not run.
static inline int64_t aetherwire_ping_rtt(uint32_t i) {
    int64_t v = -1;
    AW_PING_LOCK();
    if (s_aw_ping_rtt_us && i < s_aw_ping_n) v = s_aw_ping_rtt_us[i];
    AW_PING_UNLOCK();
    return v;
}

// Send `count` pings of `bytes` payload to `mac_str` (NULL = broadcast), one every
// `interval_ms`. Buffers are allocated here and stay until aetherwire_ping_free().
// Returns pings sent, or -1 (bad MAC) / -2 (no memory).
static inline int aetherwire_ping_run(const char *mac_str, int count, int interval_ms, int bytes) {
    uint8_t mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    if (mac_str && !aetherwire_parse_mac(mac_str, mac)) return -1;
    if (count > AW_PING_MAX) count = AW_PING_MAX;
    if (count < 1) count = 1;
    if (bytes < AW_PING_MAGIC_LEN + 4) bytes = AW_PING_MAGIC_LEN + 4;
    if (bytes > AW_CHUNK_PAYLOAD_MAX - AW_AUTH_TRAILER_LEN) bytes = AW_CHUNK_PAYLOAD_MAX - AW_AUTH_TRAILER_LEN;
    aetherwire_ping_free();
    int64_t *sent_us = (int64_t *)malloc((size_t)count * sizeof(int64_t));
    int64_t *rtt_us = (int64_t *)malloc((size_t)count * sizeof(int64_t));
    if (!sent_us || !rtt_us) { free(sent_us); free(rtt_us); return -2; }
    for (int i = 0; i < count; i++) { sent_us[i] = 0; rtt_us[i] = -1; }
    AW_PING_LOCK();
    s_aw_ping_sent_us = sent_us; s_aw_ping_rtt_us = rtt_us; s_aw_ping_n = (uint32_t)count;
    AW_PING_UNLOCK();
    uint8_t pkt[AW_CHUNK_PAYLOAD_MAX];
    memset(pkt, 0x5A, sizeof(pkt));
    memcpy(pkt, AW_PING_MAGIC, AW_PING_MAGIC_LEN);
    int sent = 0;
    for (uint32_t seq = 0; seq < (uint32_t)count; seq++) {
        memcpy(pkt + AW_PING_MAGIC_LEN, &seq, 4);
        s_aw_ping_sent_us[seq] = aw_now_us();
        if (aetherwire_send_raw(mac, pkt, (size_t)bytes, mac_str ? AW_FLAG_UNICAST : AW_FLAG_BROADCAST, AW_QOS_CRITICAL)) sent++;
        else s_aw_ping_sent_us[seq] = 0;
#ifdef ESP_PLATFORM
        vTaskDelay(pdMS_TO_TICKS(interval_ms > 0 ? interval_ms : 1));
#endif
    }
#ifdef ESP_PLATFORM
    vTaskDelay(pdMS_TO_TICKS(500));      // stragglers
#endif
    return sent;
}

// Time `reps` authentication tags over `bytes` of payload (the per-update signing cost).
// The buffer is heap-allocated for the measurement only; returns -1 if there is no memory.
static inline int64_t aetherwire_bench_tag_us(int bytes, int reps) {
    if (bytes > AW_MAX_MSG_LEN) bytes = AW_MAX_MSG_LEN;
    if (bytes < 1) bytes = 1;
    if (reps < 1) reps = 1;
    uint8_t *data = (uint8_t *)malloc((size_t)bytes);
    if (!data) return -1;
    memset(data, 0xA5, (size_t)bytes);
    uint8_t tr[16] = {0}, tag[AW_AUTH_TAG_LEN];
    int64_t t0 = aw_now_us();
    for (int i = 0; i < reps; i++) { tr[15] = (uint8_t)i; aetherwire_compute_tag(s_aw_cluster_id, AW_FLAG_SCRIPT, data, (size_t)bytes, tr, tag); }
    int64_t dt = (aw_now_us() - t0) / reps;
    free(data);
    return dt;
}

// Register application packet callback
static inline void aetherwire_register_rx(aetherwire_rx_cb_t cb) {
    s_aw_rx_cb = cb;
}

// Register dynamic script reload callback
static inline void aetherwire_register_script_cb(aetherwire_script_cb_t cb) {
    s_aw_script_cb = cb;
}

// Query discovered neighbors in JSON format
static inline int aetherwire_get_peers_json(char *buf, size_t buf_size) {
    if (!buf || buf_size < 4) return 0;
    size_t len = 0;
    int n = snprintf(buf, buf_size, "[");
    if (n > 0) len = (size_t)n;
    bool first = true;
    for (int i = 0; i < AW_MAX_PEERS && len + 3 < buf_size; i++) {
        if (s_aw_peers[i].active) {
            n = snprintf(buf + len, buf_size - len,
                         "%s{\"mac\":\"%s\",\"cluster\":%u,\"rssi\":%d,\"rx_packets\":%u}",
                         first ? "" : ",",
                         s_aw_peers[i].mac_str,
                         s_aw_peers[i].cluster_id,
                         s_aw_peers[i].rssi,
                         (unsigned int)s_aw_peers[i].rx_packets);
            if (n < 0 || (size_t)n >= buf_size - len - 2) break;   // entry would not fit: stop cleanly
            len += (size_t)n;
            first = false;
        }
    }
    if (len + 2 <= buf_size) { buf[len++] = ']'; buf[len] = '\0'; }
    return (int)len;
}

// Buffer queries for interpreter & shell
static inline bool aetherwire_available(void) {
    return s_aw_has_new;
}

// Thread-safe copy of the last received message (preferred over aetherwire_last_msg()).
static inline size_t aetherwire_copy_last_msg(char *out, size_t out_cap) {
    if (!out || out_cap == 0) return 0;
    AW_LOCK();
    size_t n = strnlen(s_aw_last_msg, sizeof(s_aw_last_msg));
    if (n >= out_cap) n = out_cap - 1;
    memcpy(out, s_aw_last_msg, n);
    out[n] = '\0';
    s_aw_has_new = false;
    AW_UNLOCK();
    return n;
}

// Legacy accessor: returns the internal buffer (may change while the radio receives).
static inline const char* aetherwire_last_msg(void) {
    s_aw_has_new = false;
    return s_aw_last_msg;
}

static inline const char* aetherwire_last_mac(void) {
    return s_aw_last_mac;
}

static inline int aetherwire_last_rssi(void) {
    return (int)s_aw_last_rssi;
}

#ifdef __cplusplus
}
#endif

#endif // AETHERWIRE_H
