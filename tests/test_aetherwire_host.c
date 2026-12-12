// ==============================================================================
// AetherWire host regression & security test suite (no hardware required)
//
//   gcc -O1 -g -fsanitize=address,undefined -I src tests/test_aetherwire_host.c -o test_aw
//   ./test_aw
//
// Drives the production reassembly/authentication code through a
// capture/replay PHY: frames produced by aetherwire_send_raw() are captured,
// then replayed in arbitrary order, duplicated, corrupted or forged.
// ==============================================================================
#define AE_OSAL_FORCE_BAREMETAL 1
#define AE_BAREMETAL_SIM 1
#include "../src/aether_osal.h"
#include "../src/aether_hal.h"
#include "../src/aetherwire.h"

// Script-push sink (stands in for AetherFS on the host)
static char   g_fs_name[64];
static size_t g_fs_len;
static int    g_fs_writes;
bool fs_write(const char* n, const char* c, size_t l) {
    (void)c; snprintf(g_fs_name, sizeof(g_fs_name), "%s", n); g_fs_len = l; g_fs_writes++; return true;
}

typedef struct { uint8_t b[300]; int n; } frame_t;
static frame_t F[64]; static int nf = 0;
static void cap(const uint8_t* m, const uint8_t* d, size_t l, int r) { (void)m; (void)r; if (nf < 64 && l <= 300) { memcpy(F[nf].b, d, l); F[nf].n = (int)l; nf++; } }

static int    rx = 0; static size_t rxlen = 0; static uint8_t rxflags = 0; static char rxbuf[AW_MAX_MSG_LEN + 64];
static void on_rx(const uint8_t* m, const char* ms, const uint8_t* d, size_t l, int r, uint8_t f) {
    (void)m; (void)ms; (void)r; rx++; rxlen = l; rxflags = f; memcpy(rxbuf, d, l < sizeof(rxbuf) ? l : sizeof(rxbuf));
}
static int    script_cb_calls = 0;
static void on_script(const char* fn, const char* code, size_t len) { (void)fn; (void)code; (void)len; script_cb_calls++; }

static const uint8_t SRC[6] = {0x02, 0, 0, 0, 0, 0x01};
static void feed(const frame_t* f) { aetherwire_process_rx_packet(SRC, f->b, f->n, -50); }
static void feed_all(void) { for (int i = 0; i < nf; i++) feed(&F[i]); }

static char msg[AW_MAX_MSG_LEN + 16];
static void mk(size_t n) { for (size_t i = 0; i < n; i++) msg[i] = (char)('A' + (i * 7) % 26); msg[n] = 0; }
static bool capture_flags(size_t n, uint8_t flags) {
    nf = 0; ae_hal_radio_register_rx(cap);
    uint8_t bc[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
    return aetherwire_send_raw(bc, (const uint8_t*)msg, n, flags, AW_QOS_TELEMETRY);
}
static bool capture(size_t n) { return capture_flags(n, AW_FLAG_BROADCAST); }
static void reset_rx(void) { rx = 0; rxlen = 0; rxflags = 0; }
static void reframe_crc(frame_t* f) {           // recompute CRC after deliberate header tampering
    aetherwire_hdr_t h; memcpy(&h, f->b, sizeof h);
    size_t L = sizeof(aetherwire_hdr_t) + h.payload_len;
    uint16_t c = aetherwire_crc16(f->b, L); f->b[L] = (uint8_t)(c >> 8); f->b[L + 1] = (uint8_t)c; f->n = (int)(L + 2);
}

static int pass = 0, fail = 0;
#define CHECK(name, cond) do { if (cond) { pass++; printf("  [PASS] %s\n", name); } else { fail++; printf("  [FAIL] %s  (line %d)\n", name, __LINE__); } } while (0)

static void hex(const uint8_t* d, size_t n, char* out) { for (size_t i = 0; i < n; i++) sprintf(out + 2 * i, "%02x", d[i]); }

int main(void) {
    printf("AetherWire host regression & security suite\n");
    aetherwire_init(0x4091, 1);
    aetherwire_register_rx(on_rx);
    aetherwire_register_script_cb(on_script);

    printf("\n[1] HMAC-SHA-256 (RFC 4231 test vectors)\n");
    {
        uint8_t key1[20]; memset(key1, 0x0b, 20); uint8_t mac[32]; char h[65];
        ae_hal_hmac_ctx_t c; ae_hal_hmac_sha256_init(&c, key1, 20);
        ae_hal_hmac_sha256_update(&c, (const uint8_t*)"Hi There", 8); ae_hal_hmac_sha256_final(&c, mac); hex(mac, 32, h);
        CHECK("RFC 4231 case 1", strcmp(h, "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7") == 0);
        ae_hal_hmac_sha256_init(&c, (const uint8_t*)"Jefe", 4);
        ae_hal_hmac_sha256_update(&c, (const uint8_t*)"what do ya want ", 16);
        ae_hal_hmac_sha256_update(&c, (const uint8_t*)"for nothing?", 12); ae_hal_hmac_sha256_final(&c, mac); hex(mac, 32, h);
        CHECK("RFC 4231 case 2 (incremental update)", strcmp(h, "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843") == 0);
        uint8_t key6[131]; memset(key6, 0xaa, 131);
        ae_hal_hmac_sha256_init(&c, key6, 131);
        const char* m6 = "Test Using Larger Than Block-Size Key - Hash Key First";
        ae_hal_hmac_sha256_update(&c, (const uint8_t*)m6, strlen(m6)); ae_hal_hmac_sha256_final(&c, mac); hex(mac, 32, h);
        CHECK("RFC 4231 case 6 (131-byte key)", strcmp(h, "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54") == 0);
        CHECK("constant-time compare equal/unequal", ae_hal_ct_streq("secret", "secret") && !ae_hal_ct_streq("secret", "secreT") && !ae_hal_ct_streq("secret", "secret2"));
    }

    printf("\n[2] Reassembly correctness (unsigned)\n");
    mk(3000); capture(3000); reset_rx(); feed_all();
    CHECK("in-order 3000 B", rx == 1 && rxlen == 3000 && memcmp(rxbuf, msg, 3000) == 0);
    capture(3000); reset_rx(); for (int i = nf - 1; i >= 0; i--) { feed(&F[i]); feed(&F[i]); }
    CHECK("reverse order + every fragment duplicated -> exactly one delivery", rx == 1 && rxlen == 3000 && memcmp(rxbuf, msg, 3000) == 0);
    {
        int ok = 0; srand(7);
        for (int t = 0; t < 1000; t++) {
            size_t n = 1 + (size_t)rand() % AW_MAX_MSG_LEN; mk(n); capture(n);
            int p[64]; for (int i = 0; i < nf; i++) p[i] = i;
            for (int i = nf - 1; i > 0; i--) { int j = rand() % (i + 1); int x = p[i]; p[i] = p[j]; p[j] = x; }
            reset_rx(); for (int i = 0; i < nf; i++) feed(&F[p[i]]);
            if (rx == 1 && rxlen == n && memcmp(rxbuf, msg, n) == 0) ok++;
        }
        CHECK("1000 random sizes (1..4096 B) x random fragment order", ok == 1000);
    }
    {
        size_t sz[] = {1, 200, 201, 4000, 4095, 4096}; int ok = 0;
        for (int k = 0; k < 6; k++) { mk(sz[k]); capture(sz[k]); reset_rx(); feed_all(); if (rx == 1 && rxlen == sz[k] && memcmp(rxbuf, msg, sz[k]) == 0) ok++; }
        CHECK("boundary sizes incl. 4096 B (was silently dropped)", ok == 6);
        mk(4096); CHECK("4096 B uses 21 fragments", capture(4096) && nf == 21);
        mk(4097); CHECK("oversize 4097 B rejected (was silently truncated)", !aetherwire_broadcast((const uint8_t*)msg, 4097, AW_QOS_TELEMETRY));
    }

    printf("\n[3] Malformed / hostile frames\n");
    mk(1000); capture(1000); F[2].b[20] ^= 0x10; reset_rx(); feed_all();
    CHECK("corrupted fragment withholds message", rx == 0);
    {
        mk(150); capture(150); int rej = 0, tot = 0;
        for (int byte = 0; byte < F[0].n; byte++) for (int bit = 0; bit < 8; bit++) {
            frame_t g = F[0]; g.b[byte] ^= (uint8_t)(1 << bit); reset_rx(); feed(&g); tot++; if (rx == 0) rej++;
        }
        CHECK("all single-bit errors rejected", rej == tot);
    }
    {   // forged headers with valid CRC
        mk(150); capture(150); frame_t g; int delivered = 0;
        g = F[0]; g.b[12] = 255; memset(g.b + 13, 'Z', 210); reframe_crc(&g); reset_rx(); feed(&g); delivered += rx;   // payload_len 255
        g = F[0]; g.b[11] = 0;   reframe_crc(&g); reset_rx(); feed(&g); delivered += rx;                               // total_chunks 0
        g = F[0]; g.b[11] = 40;  reframe_crc(&g); reset_rx(); feed(&g); delivered += rx;                               // too many chunks
        g = F[0]; g.b[10] = 3; g.b[11] = 2; reframe_crc(&g); reset_rx(); feed(&g); delivered += rx;                   // idx >= total
        g = F[0]; g.b[2] = 9;    reframe_crc(&g); reset_rx(); feed(&g); delivered += rx;                               // unknown version
        CHECK("forged length / count / index / version rejected", delivered == 0);
    }
    {   // short non-final fragment would leave a hole of uninitialised bytes
        mk(400); capture(400); frame_t a = F[0], b = F[1];
        a.b[12] = 100; reframe_crc(&a); reset_rx(); feed(&a); feed(&b);
        CHECK("short non-final fragment rejected", rx == 0);
    }
    {   // inconsistent totals for the same (src, msg_id)
        mk(600); capture(600); frame_t a = F[0], b = F[1], c = F[2];
        b.b[11] = 4; reframe_crc(&b); reset_rx(); feed(&a); feed(&b); feed(&F[1]); feed(&c);
        CHECK("fragment with inconsistent total ignored, message still completes", rx == 1 && rxlen == 600);
    }
    {   // slot exhaustion: four abandoned partial messages must not block a fifth
        frame_t keep[4];
        for (int k = 0; k < 4; k++) { mk(800); capture(800); keep[k] = F[0]; }
        reset_rx(); for (int k = 0; k < 4; k++) feed(&keep[k]);
        mk(800); capture(800); feed_all();
        CHECK("abandoned partial messages evicted (no slot DoS)", rx == 1 && rxlen == 800);
    }
    {   // cluster isolation
        aetherwire_init(0x1111, 1); mk(50); capture(50); aetherwire_init(0x4091, 1);
        reset_rx(); feed_all();
        CHECK("frames from another cluster dropped", rx == 0);
        aetherwire_set_cluster_filter(false); reset_rx(); feed_all(); aetherwire_set_cluster_filter(true);
        CHECK("cluster filter can be disabled explicitly", rx == 1);
    }

    printf("\n[4] Script push policy\n");
    {
        g_fs_writes = 0; script_cb_calls = 0;
        nf = 0; ae_hal_radio_register_rx(cap); aetherwire_push_script(NULL, "evil.ae", "print(1)");
        reset_rx(); feed_all();
        CHECK("unsigned script rejected when no key is installed", rx == 0 && script_cb_calls == 0);
        CHECK("push_script refuses unsafe filenames", !aetherwire_push_script(NULL, "../etc/x", "a") &&
              !aetherwire_push_script(NULL, ".hidden", "a") && !aetherwire_push_script(NULL, "a/b.ae", "a") &&
              !aetherwire_push_script(NULL, "x\"<script>", "a"));
        // a forged *unsigned* script frame with traversal name is rejected by the receiver too
        mk(0); strcpy(msg, "../../boot.ae\nprint(1)"); capture_flags(strlen(msg), AW_FLAG_BROADCAST | AW_FLAG_SCRIPT);
        reset_rx(); feed_all();
        CHECK("receiver rejects unsigned script with traversal name", rx == 0 && script_cb_calls == 0);
    }

    printf("\n[5] Authenticated mode\n");
    const char* fleet = "correct horse battery staple";
    aetherwire_set_key((const uint8_t*)fleet, strlen(fleet));
    {
        mk(1500); capture(1500); reset_rx(); feed_all();
        CHECK("signed message verified and delivered (trailer stripped)", rx == 1 && rxlen == 1500 && (rxflags & AW_FLAG_AUTH) && memcmp(rxbuf, msg, 1500) == 0);
        reset_rx(); feed_all();
        CHECK("exact replay rejected", rx == 0);
        mk(4096); CHECK("signed 4096 B fits in 21 fragments", capture(4096) && nf == 21);
        reset_rx(); feed_all(); CHECK("signed 4096 B delivered", rx == 1 && rxlen == 4096);
        mk(300); capture(300); F[0].b[40] ^= 1; reframe_crc(&F[0]); reset_rx(); feed_all();
        CHECK("payload tampering (CRC fixed up) rejected", rx == 0);
        mk(300); capture(300); { aetherwire_hdr_t h; memcpy(&h, F[0].b, sizeof h); }
        for (int i = 0; i < nf; i++) { F[i].b[3] &= (uint8_t)~AW_FLAG_BROADCAST; reframe_crc(&F[i]); }
        reset_rx(); feed_all(); CHECK("flag tampering rejected", rx == 0);
    }
    {
        g_fs_writes = 0; script_cb_calls = 0;
        nf = 0; ae_hal_radio_register_rx(cap); CHECK("signed script push accepted by sender", aetherwire_push_script(NULL, "sensor_filter.py", "def filter(v): return v * 1.05"));
        frame_t saved[64]; int ns = nf; memcpy(saved, F, sizeof(F));
        reset_rx(); feed_all();
        CHECK("signed script delivered to script callback", script_cb_calls == 1 && rx == 1);
        memcpy(F, saved, sizeof(F)); nf = ns; script_cb_calls = 0; reset_rx(); feed_all();
        CHECK("replayed signed script rejected (rollback protection)", script_cb_calls == 0 && rx == 0);
    }
    {
        mk(500); capture(500);
        const char* other = "attacker key"; aetherwire_set_key((const uint8_t*)other, strlen(other));
        reset_rx(); feed_all(); CHECK("message signed with a different key rejected", rx == 0);
        aetherwire_set_key((const uint8_t*)fleet, strlen(fleet));
    }
    {   // unicast to someone else must not be accepted (destination binding)
        uint8_t other_node[6] = {0x24, 0x6F, 0x28, 0x11, 0x22, 0x33};
        mk(120); nf = 0; ae_hal_radio_register_rx(cap); aetherwire_send_raw(other_node, (const uint8_t*)msg, 120, AW_FLAG_UNICAST, AW_QOS_TELEMETRY);
        reset_rx(); feed_all(); CHECK("signed unicast for another node rejected", rx == 0);
        uint8_t me[6]; ae_hal_radio_get_mac(me);
        nf = 0; aetherwire_send_raw(me, (const uint8_t*)msg, 120, AW_FLAG_UNICAST, AW_QOS_TELEMETRY);
        reset_rx(); feed_all(); CHECK("signed unicast for this node accepted", rx == 1 && rxlen == 120);
    }
    {   // require-auth mode drops unsigned traffic; keyless receiver still reads signed telemetry
        aetherwire_set_key(NULL, 0); mk(80); capture(80);                 // unsigned frames
        aetherwire_set_key((const uint8_t*)fleet, strlen(fleet)); aetherwire_set_require_auth(true);
        reset_rx(); feed_all(); CHECK("require_auth drops unsigned telemetry", rx == 0);
        aetherwire_set_require_auth(false); reset_rx(); feed_all(); CHECK("unsigned telemetry accepted when auth not required", rx == 1 && !(rxflags & AW_FLAG_AUTH));
        mk(80); capture(80); aetherwire_set_key(NULL, 0); reset_rx(); feed_all();
        CHECK("keyless node receives signed telemetry as unverified (trailer stripped)", rx == 1 && rxlen == 80 && !(rxflags & AW_FLAG_AUTH));
    }
    {   // TX counter persistence callback
        aetherwire_set_key((const uint8_t*)fleet, strlen(fleet));
        aetherwire_set_tx_counter(1000);
        extern void aw_test_persist(uint32_t);
        aetherwire_register_counter_persist(aw_test_persist);
        mk(10); for (int i = 0; i < 70; i++) capture(10);
        extern uint32_t aw_test_persisted; extern int aw_test_calls;
        CHECK("TX counter reserved ahead in blocks of 64 (2 persistence writes for 70 msgs)", aw_test_calls == 2 && aw_test_persisted >= aetherwire_get_tx_counter());
    }

    printf("\nRESULT: %d passed, %d failed\n", pass, fail);
    return fail ? 1 : 0;
}

uint32_t aw_test_persisted = 0; int aw_test_calls = 0;
void aw_test_persist(uint32_t v) { aw_test_persisted = v; aw_test_calls++; }
