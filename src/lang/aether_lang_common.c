// Shared output sink for the embedded language runtimes (one run at a time;
// the AetherOS eval lock serialises runs).
//
// Overflow handling: program output may use the buffer up to AE_OUT_RESERVE bytes
// before its end. Past that point the run is marked truncated and the most recent
// AE_OUT_TAIL bytes are kept in a ring, so the program's last lines and any final
// error ("script stopped (exceeded execution budget)", a traceback) survive.
// ae_lang_out_end() appends "[... output truncated ...]" plus that tail and still
// leaves room for the caller's footer.
#include <string.h>
#include <stdbool.h>
#include "aether_lang.h"

#define AE_OUT_TAIL     128u
#define AE_OUT_MARK     "\n[... output truncated ...]\n"
#define AE_OUT_FOOTER   128u                                   // kept free for the run footer
#define AE_OUT_RESERVE  (AE_OUT_TAIL + sizeof(AE_OUT_MARK) + AE_OUT_FOOTER)

static char*  s_out;
static size_t s_cap, s_len, s_lim;
static bool   s_trunc;
static char   s_tail[AE_OUT_TAIL];
static size_t s_tail_len;

void ae_lang_out_begin(char* out, size_t cap) {
    s_out = out; s_cap = cap; s_len = 0; s_trunc = false; s_tail_len = 0;
    s_lim = (cap > 2 * AE_OUT_RESERVE) ? cap - AE_OUT_RESERVE : (cap ? cap - 1 : 0);
    if (out && cap) out[0] = '\0';
}

static void tail_add(const char* s, size_t n) {
    if (n >= AE_OUT_TAIL) { memcpy(s_tail, s + n - AE_OUT_TAIL, AE_OUT_TAIL); s_tail_len = AE_OUT_TAIL; return; }
    if (s_tail_len + n > AE_OUT_TAIL) {
        size_t drop = s_tail_len + n - AE_OUT_TAIL;
        memmove(s_tail, s_tail + drop, s_tail_len - drop);
        s_tail_len -= drop;
    }
    memcpy(s_tail + s_tail_len, s, n);
    s_tail_len += n;
}

void ae_lang_out_write(const char* s, size_t n) {
    if (!s_out || s_cap == 0 || n == 0) return;
    if (!s_trunc) {
        size_t room = s_lim > s_len ? s_lim - s_len : 0;
        if (n <= room) {
            memcpy(s_out + s_len, s, n);
            s_len += n;
            s_out[s_len] = '\0';
            return;
        }
        memcpy(s_out + s_len, s, room);
        s_len += room;
        s_out[s_len] = '\0';
        s_trunc = true;
        s += room; n -= room;
    }
    tail_add(s, n);
}

void ae_lang_out_end(void) {
    if (!s_out || !s_trunc) return;
    size_t mark = sizeof(AE_OUT_MARK) - 1;
    if (s_len + mark + s_tail_len < s_cap) {
        memcpy(s_out + s_len, AE_OUT_MARK, mark);
        s_len += mark;
        // start the tail at a line boundary when one is available
        size_t start = 0;
        for (size_t i = 0; i + 1 < s_tail_len; i++) if (s_tail[i] == '\n') { start = i + 1; break; }
        memcpy(s_out + s_len, s_tail + start, s_tail_len - start);
        s_len += s_tail_len - start;
        s_out[s_len] = '\0';
    }
    s_trunc = false;
}
