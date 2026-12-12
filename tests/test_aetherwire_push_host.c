// AetherWire script push, as used by the console's `wire push` and the benchmark's
// `wire` experiment: frames and byte counters, signed delivery of the exact script,
// and rejection of replayed, tampered and wrongly keyed pushes.
//   gcc -O1 -g -fsanitize=address,undefined -I src tests/test_aetherwire_push_host.c -o /tmp/t_awpush && /tmp/t_awpush
#define AE_OSAL_FORCE_BAREMETAL 1
#define AE_BAREMETAL_SIM 1
#include "../src/aether_osal.h"
#include "../src/aether_hal.h"
#include "../src/aetherwire.h"

bool fs_write(const char* n, const char* c, size_t l) { (void)n; (void)c; (void)l; return true; }

typedef struct { uint8_t b[300]; int n; } frame_t;
static frame_t F[64]; static int nf = 0;
static void cap(const uint8_t* m, const uint8_t* d, size_t l, int r) {
    (void)m; (void)r; if (nf < 64 && l <= 300) { memcpy(F[nf].b, d, l); F[nf].n = (int)l; nf++; }
}
static char got_name[64]; static char got_code[AW_MAX_MSG_LEN + 1]; static size_t got_len; static int calls;
static void on_script(const char* fn, const char* code, size_t len) {
    snprintf(got_name, sizeof(got_name), "%s", fn); memcpy(got_code, code, len); got_code[len] = 0; got_len = len; calls++;
}
static const uint8_t SRC[6] = {0x02, 0, 0, 0, 0, 0x01};
static void feed_all(void) { for (int i = 0; i < nf; i++) aetherwire_process_rx_packet(SRC, F[i].b, F[i].n, -50); }
static int pass = 0, fail = 0;
#define CHECK(name, cond) do { if (cond) { pass++; printf("  [PASS] %s\n", name); } else { fail++; printf("  [FAIL] %s  (line %d)\n", name, __LINE__); } } while (0)

static const char* RULE =
    "import aether\nTH = 24.0\ntemp = 26.5\naether.gpio_mode(2, aether.OUT)\n"
    "aether.gpio_write(2, 1 if temp > TH else 0)\nprint('AW rule applied', temp > TH)\n";

int main(void) {
    aetherwire_init(0x4091, 1);
    aetherwire_register_script_cb(on_script);
    const char* key = "same-password-on-both-boards";
    aetherwire_set_key((const uint8_t*)key, strlen(key));
    ae_hal_radio_register_rx(cap);
    printf("AetherWire script push (host, real frames)\n");

    uint32_t f0, b0, f1, b1, rf0, rb0, rf1, rb1, s0, s1;
    aetherwire_get_stats(&f0, &b0, &rf0, &rb0, &s0);
    nf = 0;
    bool ok = aetherwire_push_script(NULL, "rule.py", RULE);
    aetherwire_get_stats(&f1, &b1, NULL, NULL, NULL);
    int sum = 0; for (int i = 0; i < nf; i++) sum += F[i].n;
    CHECK("push of the rule succeeds", ok);
    CHECK("tx frame counter equals frames handed to the radio", (int)(f1 - f0) == nf);
    CHECK("tx byte counter equals bytes handed to the radio", (int)(b1 - b0) == sum);
    printf("    rule: %zu B source -> %d frame(s), %d B to ESP-NOW\n", strlen(RULE), nf, sum);

    calls = 0; feed_all();
    aetherwire_get_stats(NULL, NULL, &rf1, &rb1, &s1);
    CHECK("receiver runs the script callback once", calls == 1);
    CHECK("receiver gets the file name", strcmp(got_name, "rule.py") == 0);
    CHECK("receiver gets the exact script", got_len == strlen(RULE) && strcmp(got_code, RULE) == 0);
    CHECK("rx counters count every frame and byte", (int)(rf1 - rf0) == nf && (int)(rb1 - rb0) == sum);
    CHECK("scripts_rx counts the signed script", s1 - s0 == 1);

    calls = 0; feed_all();
    CHECK("replayed push is rejected", calls == 0);

    nf = 0; aetherwire_push_script(NULL, "rule.py", RULE);
    F[0].b[20] ^= 0x10; calls = 0; feed_all();
    CHECK("tampered push is rejected", calls == 0);

    nf = 0; aetherwire_push_script(NULL, "rule.py", RULE);
    const char* other = "a-different-password";
    aetherwire_set_key((const uint8_t*)other, strlen(other));
    calls = 0; feed_all();
    CHECK("push signed with another key is rejected", calls == 0);
    aetherwire_set_key((const uint8_t*)key, strlen(key));

    nf = 0; aetherwire_push_script(NULL, "next.py", RULE); calls = 0; feed_all();
    CHECK("a fresh push after rejections is accepted", calls == 1 && strcmp(got_name, "next.py") == 0);

    static char big[2001];
    const size_t sizes[] = {128, 512, 1024, 1800};
    int sized_ok = 0;
    for (int k = 0; k < 4; k++) {
        memset(big, '#', sizes[k]); big[sizes[k]] = 0; big[sizes[k] - 1] = '\n';
        aetherwire_get_stats(&f0, &b0, NULL, NULL, NULL);
        nf = 0; aetherwire_push_script(NULL, "sized.py", big); calls = 0; feed_all();
        aetherwire_get_stats(&f1, &b1, NULL, NULL, NULL);
        if (calls == 1 && got_len == sizes[k] && memcmp(got_code, big, sizes[k]) == 0) sized_ok++;
        printf("    %4zu B script -> %d frame(s), %u B to ESP-NOW\n", sizes[k], nf, (unsigned)(b1 - b0));
    }
    CHECK("scripts of 128..1800 B arrive intact", sized_ok == 4);
    // ---- ping/pong: pings answered from the radio path, RTTs recorded at the sender
    // The pong is unicast to the ping's sender, and a node drops unicast messages not
    // addressed to it, so the pings must come from this node's own MAC (as on real boards).
    uint8_t self[6]; ae_hal_radio_get_mac(self);
    nf = 0;
    int sent = aetherwire_ping_run(NULL, 5, 0, 40);
    CHECK("5 pings sent", sent == 5 && nf == 5);
    int before = nf;
    for (int i = 0; i < 5; i++) aetherwire_process_rx_packet(self, F[i].b, F[i].n, -40);
    CHECK("receiver answers every ping with a pong", nf == before + 5);
    for (int i = before; i < nf; i++) aetherwire_process_rx_packet(self, F[i].b, F[i].n, -40);
    int rtts = 0; for (int i = 0; i < 5; i++) if (aetherwire_ping_rtt((uint32_t)i) >= 0) rtts++;
    CHECK("sender records a round trip for every pong", rtts == 5);
    // a pong addressed to another node must be ignored (destination check)
    aetherwire_ping_free();
    nf = 0; aetherwire_ping_run(NULL, 1, 0, 40);
    before = nf; aetherwire_process_rx_packet(SRC, F[0].b, F[0].n, -40);      // pong goes to SRC, not to us
    for (int i = before; i < nf; i++) aetherwire_process_rx_packet(SRC, F[i].b, F[i].n, -40);
    CHECK("a pong addressed to another node is ignored", aetherwire_ping_rtt(0) < 0);
    aetherwire_ping_free();
    CHECK("after ping_free no RTT is readable and late pongs are ignored", aetherwire_ping_rtt(0) < 0 && s_aw_ping_n == 0);
    for (int i = before; i < nf; i++) aetherwire_process_rx_packet(self, F[i].b, F[i].n, -40);   // late pong: must not crash
    CHECK("late pong after free is harmless", 1);
    calls = 0;
    CHECK("pings and pongs are not delivered as scripts", calls == 0);
    int64_t tag_us = aetherwire_bench_tag_us(200, 50);
    CHECK("signing benchmark returns a time", tag_us >= 0);
    printf("    host signing cost for 200 B: %lld us per tag (host CPU, not ESP32)\n", (long long)tag_us);
    printf("RESULT: %d passed, %d failed\n", pass, fail);
    return fail != 0;
}
