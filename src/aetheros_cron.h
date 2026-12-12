#ifndef AETHEROS_CRON_H
#define AETHEROS_CRON_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdarg.h>
#ifdef ESP_PLATFORM
#include "esp_timer.h"
#include "esp_system.h"
#endif

// [SEC] Bounded append. `off = ae_appendf(buf, cap, off, ...)` is unsafe:
// snprintf returns the length it *wanted* to write, so `off` can pass `cap`,
// after which `cap - off` wraps to a huge size_t and the next write overflows.
// ae_appendf() never returns more than cap - 1 and never writes past cap.
static inline size_t ae_appendf(char* buf, size_t cap, size_t off, const char* fmt, ...) {
    if (!buf || cap == 0) return 0;
    if (off >= cap) return cap - 1;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + off, cap - off, fmt, ap);
    va_end(ap);
    if (n < 0) { buf[off] = '\0'; return off; }
    return (off + (size_t)n >= cap) ? cap - 1 : off + (size_t)n;
}


#define AE_MAX_CRON_JOBS 8

typedef struct {
    char name[24];
    uint32_t interval_ms;
    int64_t last_run_ms;
    char code[256];
    bool enabled;
    uint32_t run_count;
    char last_result[96];
} aether_cron_job_t;

static aether_cron_job_t s_cron_jobs[AE_MAX_CRON_JOBS] = {0};
static int s_cron_count = 0;

static inline bool ae_cron_add(const char* name, uint32_t interval_ms, const char* code) {
    if (!name || !code || interval_ms < 50) return false;
    // Check if job exists
    for (int i = 0; i < s_cron_count; i++) {
        if (strcmp(s_cron_jobs[i].name, name) == 0) {
            s_cron_jobs[i].interval_ms = interval_ms;
            strncpy(s_cron_jobs[i].code, code, sizeof(s_cron_jobs[i].code) - 1);
            s_cron_jobs[i].code[sizeof(s_cron_jobs[i].code) - 1] = '\0';
            s_cron_jobs[i].enabled = true;
            return true;
        }
    }
    if (s_cron_count < AE_MAX_CRON_JOBS) {
        aether_cron_job_t* j = &s_cron_jobs[s_cron_count++];
        strncpy(j->name, name, sizeof(j->name) - 1);
        j->name[sizeof(j->name) - 1] = '\0';
        j->interval_ms = interval_ms;
        j->last_run_ms = 0;
        strncpy(j->code, code, sizeof(j->code) - 1);
        j->code[sizeof(j->code) - 1] = '\0';
        j->enabled = true;
        j->run_count = 0;
        j->last_result[0] = '\0';
        return true;
    }
    return false;
}

static inline bool ae_cron_remove(const char* name) {
    for (int i = 0; i < s_cron_count; i++) {
        if (strcmp(s_cron_jobs[i].name, name) == 0) {
            for (int k = i; k < s_cron_count - 1; k++) {
                s_cron_jobs[k] = s_cron_jobs[k + 1];
            }
            s_cron_count--;
            return true;
        }
    }
    return false;
}

static inline void ae_cron_clear(void) {
    s_cron_count = 0;
}

static inline int ae_cron_list(char* out, size_t out_cap) {
    if (s_cron_count == 0) {
        return snprintf(out, out_cap, "No active background cron jobs registered.\n");
    }
    size_t off = 0;
    off = ae_appendf(out, out_cap, off, "Active Background Cron Jobs (%d / %d):\n", s_cron_count, AE_MAX_CRON_JOBS);
    for (int i = 0; i < s_cron_count; i++) {
        aether_cron_job_t* j = &s_cron_jobs[i];
        off = ae_appendf(out, out_cap, off,
                        "  [%d] '%s' every %u ms | Runs: %u | Last: %s\n",
                        i + 1, j->name, (unsigned int)j->interval_ms, (unsigned int)j->run_count,
                        j->last_result[0] ? j->last_result : "(pending)");
    }
    return off;
}

static inline void ae_json_escape(const char* in, char* out, size_t out_cap) {
    if (!in || !out || out_cap < 2) { if (out && out_cap > 0) out[0] = '\0'; return; }
    size_t o = 0;
    for (size_t i = 0; in[i] && o < out_cap - 2; i++) {
        unsigned char c = (unsigned char)in[i];
        if (c == '"') {
            if (o < out_cap - 3) { out[o++] = '\\'; out[o++] = '"'; }
        } else if (c == '\\') {
            if (o < out_cap - 3) { out[o++] = '\\'; out[o++] = '\\'; }
        } else if (c == '\n') {
            if (o < out_cap - 3) { out[o++] = '\\'; out[o++] = 'n'; }
        } else if (c == '\r') {
            // omit carriage return
        } else if (c == '\t') {
            if (o < out_cap - 3) { out[o++] = '\\'; out[o++] = 't'; }
        } else if (c < 32) {
            out[o++] = ' ';
        } else {
            out[o++] = c;
        }
    }
    out[o] = '\0';
}

static inline int ae_cron_list_json(char* out, size_t out_cap) {
    size_t off = 0;
    off = ae_appendf(out, out_cap, off, "[");
    for (int i = 0; i < s_cron_count; i++) {
        aether_cron_job_t* j = &s_cron_jobs[i];
        char esc_name[48] = {0};
        char esc_code[256] = {0};
        char esc_res[128] = {0};
        ae_json_escape(j->name, esc_name, sizeof(esc_name));
        ae_json_escape(j->code, esc_code, sizeof(esc_code));
        ae_json_escape(j->last_result, esc_res, sizeof(esc_res));

        int64_t last_ago = 0;
#ifdef ESP_PLATFORM
        if (j->last_run_ms > 0) {
            last_ago = (esp_timer_get_time() / 1000) - j->last_run_ms;
            if (last_ago < 0) last_ago = 0;
        }
#endif
        off = ae_appendf(out, out_cap, off,
            "%s{\"name\":\"%s\",\"interval_ms\":%u,\"run_count\":%u,\"last_run\":%lld,\"code\":\"%s\",\"result\":\"%s\",\"enabled\":%s}",
            (i > 0) ? "," : "",
            esc_name,
            (unsigned int)j->interval_ms,
            (unsigned int)j->run_count,
            (long long)last_ago,
            esc_code,
            esc_res,
            j->enabled ? "true" : "false");
    }
    off = ae_appendf(out, out_cap, off, "]");
    return off;
}

#endif // AETHEROS_CRON_H
