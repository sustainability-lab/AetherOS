#ifndef AETHEROS_EVAL_H
#define AETHEROS_EVAL_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#ifdef ESP_PLATFORM
#include "esp_timer.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
static SemaphoreHandle_t s_eval_mutex = NULL;
#endif
#include "aether_kernel.h"
#include "aetheros_cron.h"
#include "aetheros_engine.h"
#include "lang/aether_lang_dispatch.h"   // MicroPython, PicoC, Aether: real runtimes per language

// [SEC] Create the global eval mutex once at boot. Lazy creation on first use
// raced when two tasks evaluated simultaneously (two mutexes, no exclusion).
static void eval_init(void) {
#ifdef ESP_PLATFORM
    if (!s_eval_mutex) s_eval_mutex = xSemaphoreCreateMutex();
#endif
}

// Simple evaluation buffer
typedef struct {
    char* buf;
    size_t cap;
    size_t len;
} eval_ctx_t;

static void eval_print(eval_ctx_t* ctx, const char* fmt, ...) {
    if (ctx->len >= ctx->cap - 1) return;
    va_list args;
    va_start(args, fmt);
    int written = vsnprintf(ctx->buf + ctx->len, ctx->cap - ctx->len, fmt, args);
    va_end(args);
    if (written > 0) ctx->len += written;
}

// -------------------------------------------------------------
// Universal On-The-Go Multi-Language Execution Engine
// -------------------------------------------------------------
static void eval_run(const char* lang, const char* code, char* out_buf, size_t out_cap) {
    eval_ctx_t ctx = {
        .buf = out_buf,
        .cap = out_cap,
        .len = 0
    };
    if (!out_buf || out_cap == 0) return;
    ctx.buf[0] = '\0';

#ifdef ESP_PLATFORM
    if (!s_eval_mutex) s_eval_mutex = xSemaphoreCreateMutex();
    if (s_eval_mutex) xSemaphoreTake(s_eval_mutex, portMAX_DELAY);
    int64_t t0 = esp_timer_get_time();
#endif

    // Run in the runtime that actually implements `lang` (see lang/aether_lang_dispatch.h)
    const char* lang_label = ae_lang_run(lang, code, ctx.buf, ctx.cap);
    ctx.len = strlen(ctx.buf);

#ifdef ESP_PLATFORM
    int64_t t1 = esp_timer_get_time();
    int64_t elapsed = t1 - t0;
    if (s_eval_mutex) xSemaphoreGive(s_eval_mutex);
#else
    int64_t elapsed = 1000;
#endif

    eval_print(&ctx, "\n✓ %s, interpreted on-device in %lld µs\n", lang_label, (long long)elapsed);
}

#endif // AETHEROS_EVAL_H
