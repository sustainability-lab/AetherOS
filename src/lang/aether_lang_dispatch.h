// ==============================================================================
// AetherOS language dispatch + hardware bindings
//
// Include exactly once per firmware image, after aetheros_engine.h. Routes a
// run to the runtime that actually implements the language:
//
//   "python", "py"          -> MicroPython (aether_python.c)
//   "c"                     -> PicoC C interpreter (aether_c.c)
//   "cpp", "c++"            -> refused: C++ cannot be interpreted on a microcontroller
//   anything else / "aether"-> the Aether interpreter (aetheros_engine.h)
//
// and implements the ae_bind_* functions all runtimes use for hardware access,
// so GPIO, the pin blueprint and the MMIO policy are identical in every language.
// ==============================================================================
#ifndef AETHER_LANG_DISPATCH_H
#define AETHER_LANG_DISPATCH_H

#include <string.h>
#include <stdio.h>
#include "lang/aether_lang.h"

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#endif

// Per-run memory for the embedded runtimes (internal RAM is scarce on the ESP32)
#ifndef AE_LANG_PY_HEAP_BYTES
#if defined(ESP_PLATFORM)
#define AE_LANG_PY_HEAP_BYTES (32u * 1024u)
#else
#define AE_LANG_PY_HEAP_BYTES (64u * 1024u)
#endif
#endif
#ifndef AE_LANG_C_ARENA_BYTES
#if defined(ESP_PLATFORM)
#define AE_LANG_C_ARENA_BYTES (40u * 1024u)
#else
#define AE_LANG_C_ARENA_BYTES (64u * 1024u)
#endif
#endif

typedef enum { AE_LANG_AETHER = 0, AE_LANG_PYTHON, AE_LANG_C, AE_LANG_CPP } ae_lang_kind_t;

static inline ae_lang_kind_t ae_lang_kind(const char* lang) {
    if (!lang) return AE_LANG_AETHER;
    if (!strcmp(lang, "python") || !strcmp(lang, "py")) return AE_LANG_PYTHON;
    if (!strcmp(lang, "c")) return AE_LANG_C;
    if (!strcmp(lang, "cpp") || !strcmp(lang, "c++")) return AE_LANG_CPP;
    return AE_LANG_AETHER;
}

// ---------------------------------------------------------------- limits for one run
static void ae_lang_limits(ae_lang_limits_t* lim, size_t heap_bytes) {
    memset(lim, 0, sizeof(*lim));
    lim->heap_bytes = heap_bytes;
    lim->deadline_us = (AE_EXEC_BUDGET_MS > 0) ? esp_timer_get_time() + (int64_t)AE_EXEC_BUDGET_MS * 1000 : 0;
    lim->sp_base = (uintptr_t)__builtin_frame_address(0);
    lim->sp_limit = AE_STACK_LIMIT_BYTES;
#ifdef ESP_PLATFORM
    uint8_t* lo = pxTaskGetStackStart(NULL);                  // FreeRTOS stacks grow down
    if (lo && lim->sp_base > (uintptr_t)lo) {
        size_t avail = (size_t)(lim->sp_base - (uintptr_t)lo);
        lim->sp_limit = (avail > AE_STACK_RESERVE_BYTES) ? avail - AE_STACK_RESERVE_BYTES : 1;
    }
#endif
    if (!lim->sp_limit) lim->sp_limit = 64u * 1024u;          // hosts without a configured limit
}

// ---------------------------------------------------------------- hardware bindings
static bool ae_bind_pin_valid(int pin, bool output) {
#if defined(ESP_PLATFORM) && defined(CONFIG_IDF_TARGET_ESP32)
    if (pin < 0 || pin > 39) return false;
    if (pin >= 6 && pin <= 11) return false;                  // SPI flash
    if (pin == 20 || pin == 24 || (pin >= 28 && pin <= 31)) return false;
    if (output && pin >= 34) return false;                    // input-only pads
    return true;
#elif defined(AE_PORT_ENABLED)
    (void)output;
    extern int ae_port_gpio_count(void);
    return pin >= 0 && pin < ae_port_gpio_count();
#else
    (void)output;
    return pin >= 0 && pin < AE_PINMAP_MAX_PINS;
#endif
}
bool ae_bind_gpio_mode(int pin, int mode) {
    if (mode < 0 || mode > 4 || !ae_bind_pin_valid(pin, mode == 1 || mode == 4)) return false;
    ae_gpio_mode(pin, mode);
    return true;
}
bool ae_bind_gpio_write(int pin, int level) {
    if (!ae_bind_pin_valid(pin, true)) return false;
    ae_gpio_set(pin, level ? 1 : 0);
    return true;
}
int ae_bind_gpio_read(int pin) { return ae_bind_pin_valid(pin, false) ? ae_gpio_get(pin) : -1; }
void ae_bind_pin_label(int pin, const char* label) { ae_pinmap_label(pin, label); }
void ae_bind_pin_text(int pin, char* out, size_t cap) { ae_pinmap_pin_text(pin, out, cap); }
void ae_bind_chip_text(char* out, size_t cap) {
    ae_chip_info_t c;
    ae_pinmap_chip_info(&c);
    snprintf(out, cap, "%s | %s | %s", c.model, c.arch, c.rtos);
}
static void ae_bind_emit(const char* line, void* ctx) { (void)ctx; ae_lang_out_write(line, strlen(line)); ae_lang_out_write("\n", 1); }
void ae_bind_pins_print(void) { ae_pinmap_print(ae_bind_emit, NULL); }
bool ae_bind_mmio_addr_ok(uintptr_t addr, bool write) {
#if defined(ESP_PLATFORM) && defined(CONFIG_IDF_TARGET_ESP32)
    return write ? ae_mmio_script_write_allowed(addr) : ae_mmio_script_read_allowed(addr);
#else
    (void)addr; (void)write;
    return false;                       // no script MMIO policy defined for this silicon: deny
#endif
}
bool ae_bind_mmio_write(uint32_t addr, uint32_t val) {
    if (!ae_bind_mmio_addr_ok(addr, true)) return false;
    *(volatile uint32_t*)(uintptr_t)addr = val;
    return true;
}
bool ae_bind_mmio_read(uint32_t addr, uint32_t* val) {
    if (!ae_bind_mmio_addr_ok(addr, false)) return false;
    *val = *(volatile uint32_t*)(uintptr_t)addr;
    return true;
}
uint64_t ae_bind_time_us(void) { return (uint64_t)esp_timer_get_time(); }
void ae_bind_sleep_ms(int ms) {
    if (ms <= 0) return;
    if (ms > 10000) ms = 10000;
    ae_delay_ms((uint32_t)ms);
}

// ---------------------------------------------------------------- output footer room
// Whatever the runtime wrote, leave at least `reserve` bytes free so the caller's
// footer (and, over serial, the end-of-run marker clients wait for) always fits.
// Python and C already keep this room; this also covers the Aether interpreter.
static void ae_lang_keep_footer_room(char* out, size_t cap, size_t reserve) {
    static const char mark[] = "\n[... output truncated ...]\n";
    if (!out || cap <= reserve + sizeof(mark)) return;
    size_t len = strlen(out);
    if (len + reserve < cap) return;
    size_t cut = cap - reserve - sizeof(mark);
    memcpy(out + cut, mark, sizeof(mark));          // includes the terminating NUL
}

// ---------------------------------------------------------------- dispatch
// Runs `code` in the runtime for `lang`; returns a short label for the footer.
static const char* ae_lang_run(const char* lang, const char* code, char* out, size_t cap) {
    ae_lang_limits_t lim;
    switch (ae_lang_kind(lang)) {
        case AE_LANG_PYTHON:
#ifdef AE_NO_PYTHON
            (void)lim; snprintf(out, cap, "Python is not included in this build.\n");
            return "Python (not in this build)";
#else
            ae_lang_limits(&lim, AE_LANG_PY_HEAP_BYTES);
            aether_python_run(code, out, cap, &lim);
            return aether_python_version();
#endif
        case AE_LANG_C:
#ifdef AE_NO_C
            (void)lim; snprintf(out, cap, "C is not included in this build.\n");
            return "C (not in this build)";
#else
            ae_lang_limits(&lim, AE_LANG_C_ARENA_BYTES);
            aether_c_run(code, out, cap, &lim);
            return aether_c_version();
#endif
        case AE_LANG_CPP:
            snprintf(out, cap,
                "C++ cannot be interpreted on AetherOS: no C++ interpreter fits on a microcontroller.\n"
                "Run this as C (lang \"c\", PicoC), or compile C++ as a native firmware module.\n");
            return "C++ (not available)";
        default:
            aether_run_code(code, out, cap);
            ae_lang_keep_footer_room(out, cap, 128);
            return "Aether interpreter";
    }
}

#endif // AETHER_LANG_DISPATCH_H
