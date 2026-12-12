// ==============================================================================
// AetherOS Hardware Abstraction Layer (HAL)
// Silicon-Agnostic Peripheral & Physical Transport Interface
//
// Supported Architectures:
//  - Xtensa LX6 / LX7 (ESP32, ESP32-S3)
//  - ARM Cortex-M0+/M3/M4/M7/M33 (STM32, Nordic nRF52/53, RP2040/RP2350)
//  - RISC-V 32-bit (ESP32-C3/C6, RP2350-RV, SiFive)
//  - Generic Bare-Metal & POSIX Simulation
// ==============================================================================
#ifndef AETHER_HAL_H
#define AETHER_HAL_H

#include "aether_osal.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

// -------------------------------------------------------------
// Silicon Architecture Detection
// -------------------------------------------------------------
#if defined(__xtensa__) || defined(CONFIG_IDF_TARGET_ESP32)
    #define AE_ARCH_XTENSA 1
    #define AE_ARCH_NAME "Xtensa Dual-Core LX6 @ 240MHz"
#elif defined(__arm__) || defined(__thumb__) || defined(__TARGET_ARCH_ARM)
    #define AE_ARCH_ARM_CORTEX 1
    #define AE_ARCH_NAME "ARM Cortex-M (NVIC & MPU Active)"
#elif defined(__riscv) || defined(__riscv_xlen)
    #define AE_ARCH_RISCV 1
    #if defined(__riscv_xlen) && __riscv_xlen == 64
    #define AE_ARCH_NAME "RISC-V 64-bit (PMP Active)"
    #else
    #define AE_ARCH_NAME "RISC-V 32-bit (PMP Active)"
    #endif
#else
    #define AE_ARCH_GENERIC 1
    #define AE_ARCH_NAME "Generic Silicon Architecture (Simulation/Host)"
#endif

// -------------------------------------------------------------
// 1. GPIO HARDWARE SUBSYSTEM
// -------------------------------------------------------------
#define AE_GPIO_INPUT             0
#define AE_GPIO_OUTPUT            1
#define AE_GPIO_INPUT_PULLUP      2
#define AE_GPIO_INPUT_PULLDOWN    3
#define AE_GPIO_OUTPUT_OPEN_DRAIN 4

// [BLUEPRINT] Optional observer: the pin blueprint (aether_pinmap.h) registers
// here so every HAL pin change is visible on every backend, including silicon
// whose registers cannot be read back.
typedef void (*ae_hal_gpio_observer_t)(int pin, int mode, int level);   // -1 = unchanged
static ae_hal_gpio_observer_t s_ae_hal_gpio_observer = NULL;
static inline void ae_hal_gpio_set_observer(ae_hal_gpio_observer_t cb) { s_ae_hal_gpio_observer = cb; }
#define AE_HAL_GPIO_NOTIFY(p, m, l) do { if (s_ae_hal_gpio_observer) s_ae_hal_gpio_observer((p), (m), (l)); } while (0)

#if defined(AE_ARCH_XTENSA) && defined(ESP_PLATFORM)
#include "driver/gpio.h"

static inline void ae_hal_gpio_mode(int pin, int mode) {
    gpio_reset_pin((gpio_num_t)pin);
    switch (mode) {
        case AE_GPIO_INPUT:
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
            gpio_set_pull_mode((gpio_num_t)pin, GPIO_FLOATING);
            break;
        case AE_GPIO_OUTPUT:
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
            break;
        case AE_GPIO_INPUT_PULLUP:
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
            gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLUP_ONLY);
            break;
        case AE_GPIO_INPUT_PULLDOWN:
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
            gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLDOWN_ONLY);
            break;
        case AE_GPIO_OUTPUT_OPEN_DRAIN:
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT_OD);
            gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLUP_ONLY);
            break;
        default:
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
            break;
    }
    AE_HAL_GPIO_NOTIFY(pin, mode, -1);
}

static inline void ae_hal_gpio_write(int pin, int level) {
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)pin, level ? 1 : 0);
    AE_HAL_GPIO_NOTIFY(pin, -1, level ? 1 : 0);
}

static inline int ae_hal_gpio_read(int pin) {
    return gpio_get_level((gpio_num_t)pin);
}

#elif defined(AE_ARCH_ARM_CORTEX) && defined(__ZEPHYR__)
#include <zephyr/drivers/gpio.h>
static inline void ae_hal_gpio_mode(int pin, int mode) { AE_HAL_GPIO_NOTIFY(pin, mode, -1); }
static inline void ae_hal_gpio_write(int pin, int level) { AE_HAL_GPIO_NOTIFY(pin, -1, level ? 1 : 0); }
static inline int ae_hal_gpio_read(int pin) { (void)pin; return 0; }

#elif defined(AE_PORT_ENABLED)
// [PORT] Bare metal on real silicon: GPIO goes to the board port's driver
#include <stdbool.h>
bool ae_port_gpio_mode(int pin, int mode);
bool ae_port_gpio_write(int pin, int level);
int  ae_port_gpio_read(int pin);
static inline void ae_hal_gpio_mode(int pin, int mode) {
    if (ae_port_gpio_mode(pin, mode)) AE_HAL_GPIO_NOTIFY(pin, mode, -1);
}
static inline void ae_hal_gpio_write(int pin, int level) {
    if (ae_port_gpio_write(pin, level ? 1 : 0)) AE_HAL_GPIO_NOTIFY(pin, -1, level ? 1 : 0);
}
static inline int ae_hal_gpio_read(int pin) {
    int v = ae_port_gpio_read(pin);
    return v < 0 ? 0 : v;
}

#else
// Generic / Bare-Metal / Simulation GPIO Mock
static uint32_t s_generic_gpio_levels = 0;
static inline void ae_hal_gpio_mode(int pin, int mode) { AE_HAL_GPIO_NOTIFY(pin, mode, -1); }
static inline void ae_hal_gpio_write(int pin, int level) {
    if (pin >= 0 && pin < 32) {
        if (level) s_generic_gpio_levels |= (1UL << pin);
        else s_generic_gpio_levels &= ~(1UL << pin);
    }
    AE_HAL_GPIO_NOTIFY(pin, -1, level ? 1 : 0);
}
static inline int ae_hal_gpio_read(int pin) {
    if (pin >= 0 && pin < 32) return (s_generic_gpio_levels >> pin) & 1;
    return 0;
}
#endif

static inline void ae_hal_gpio_toggle(int pin) {
    int cur = ae_hal_gpio_read(pin);
    ae_hal_gpio_write(pin, !cur);
}

// -------------------------------------------------------------
// 2. HARDWARE MEMORY PROTECTION (MMIO & MPU GUARD)
// -------------------------------------------------------------
typedef enum {
    AE_MEM_SAFE       = 0,
    AE_MEM_TRAP_MMIO  = 1,
    AE_MEM_VIOLATION  = 2
} ae_mem_status_t;

// -------------------------------------------------------------
// [SEC] Single ESP32 MMIO write policy shared by the interpreter (every
// interpreted pointer store) and by ae_hal_safe_write32() (native code).
// Previously the two disagreed: the HAL blocked all of 0x3FF00000-0x3FF6FFFF
// (including GPIO, which scripts are meant to drive) while the interpreter
// allowed the whole APB window, including registers that can brick or hijack
// the chip: eFuse programming (irreversible), the flash SPI0/SPI1 controllers,
// RTC_CNTL (watchdog, power, reset), the timer-group watchdogs and the UART0
// console. Interpreted scripts may now touch only the user peripherals below.
// Build with -DAE_MMIO_ALLOW_ALL_APB=1 to restore the old permissive window.
// -------------------------------------------------------------
typedef struct { uint32_t lo, hi; } ae_mmio_range_t;   // inclusive-exclusive

static inline bool ae_mmio_in(const ae_mmio_range_t* t, size_t n, uintptr_t a) {
    for (size_t i = 0; i < n; i++) if (a >= t[i].lo && a < t[i].hi) return true;
    return false;
}

// ESP32 peripheral blocks that are safe for user scripts (TRM, "Peripheral Address Mapping").
static const ae_mmio_range_t AE_ESP32_USER_MMIO[] = {
    { 0x3FF44000u, 0x3FF45000u },  // GPIO matrix / GPIO_OUT_W1TS etc.
    { 0x3FF49000u, 0x3FF4A000u },  // IO_MUX
    { 0x3FF4F000u, 0x3FF50000u },  // I2S0
    { 0x3FF50000u, 0x3FF51000u },  // UART1
    { 0x3FF53000u, 0x3FF54000u },  // I2C0
    { 0x3FF56000u, 0x3FF57000u },  // RMT
    { 0x3FF57000u, 0x3FF58000u },  // PCNT
    { 0x3FF59000u, 0x3FF5A000u },  // LEDC (PWM)
    { 0x3FF5E000u, 0x3FF5F000u },  // MCPWM0
    { 0x3FF64000u, 0x3FF65000u },  // SPI2 (HSPI, user bus)
    { 0x3FF65000u, 0x3FF66000u },  // SPI3 (VSPI, user bus)
    { 0x3FF67000u, 0x3FF68000u },  // I2C1
    { 0x3FF6C000u, 0x3FF6D000u },  // MCPWM1
    { 0x3FF6D000u, 0x3FF6E000u },  // I2S1
    { 0x3FF6E000u, 0x3FF6F000u },  // UART2
};
// Regions native code must never write through ae_hal_safe_write32().
static const ae_mmio_range_t AE_ESP32_PROTECTED_MMIO[] = {
    { 0x3FF00000u, 0x3FF40000u },  // DPORT, cache/MMU control, AES/SHA/RSA, flash-encryption
    { 0x3FF40000u, 0x3FF41000u },  // UART0 (console)
    { 0x3FF42000u, 0x3FF44000u },  // SPI1 / SPI0 (flash controllers)
    { 0x3FF48000u, 0x3FF48400u },  // RTC_CNTL (power, reset, RTC watchdog)
    { 0x3FF5A000u, 0x3FF5B000u },  // eFuse controller (irreversible programming)
    { 0x3FF5B000u, 0x3FF5C000u },  // flash encryption engine
    { 0x3FF5F000u, 0x3FF61000u },  // TIMG0 / TIMG1 (task & interrupt watchdogs)
};

// true if an *interpreted* script may store to addr
static inline bool ae_mmio_script_write_allowed(uintptr_t addr) {
#if defined(AE_MMIO_ALLOW_ALL_APB) && AE_MMIO_ALLOW_ALL_APB
    return (addr >= 0x3FF40000u && addr < 0x3FF80000u) &&
           !ae_mmio_in(AE_ESP32_PROTECTED_MMIO, sizeof(AE_ESP32_PROTECTED_MMIO)/sizeof(AE_ESP32_PROTECTED_MMIO[0]), addr);
#else
    return ae_mmio_in(AE_ESP32_USER_MMIO, sizeof(AE_ESP32_USER_MMIO)/sizeof(AE_ESP32_USER_MMIO[0]), addr);
#endif
}

// true if an *interpreted* script may load from addr. Loads outside mapped
// space raise LoadProhibited (panic), and some loads have side effects, so
// reads are limited to the peripheral window and internal data RAM.
static inline bool ae_mmio_script_read_allowed(uintptr_t addr) {
    if (addr & 3u) return false;                                   // unaligned l32i faults
    if (addr >= 0x3FF40000u && addr < 0x3FF80000u)                 // APB peripherals
        return !ae_mmio_in(AE_ESP32_PROTECTED_MMIO, sizeof(AE_ESP32_PROTECTED_MMIO)/sizeof(AE_ESP32_PROTECTED_MMIO[0]), addr) ||
               (addr >= 0x3FF48000u && addr < 0x3FF48400u);        // RTC_CNTL is safe to read
    if (addr >= 0x3FFAE000u && addr < 0x40000000u) return true;    // internal DRAM
    return false;
}

// Checks whether a target pointer write is valid or targets a forbidden MMIO address
static inline ae_mem_status_t ae_hal_mmio_validate_write(uintptr_t addr, size_t len, uint32_t val) {
    (void)len; (void)val;
#if defined(AE_ARCH_XTENSA)
    if (ae_mmio_in(AE_ESP32_PROTECTED_MMIO, sizeof(AE_ESP32_PROTECTED_MMIO)/sizeof(AE_ESP32_PROTECTED_MMIO[0]), addr)) {
        return AE_MEM_TRAP_MMIO;
    }
#elif defined(AE_ARCH_ARM_CORTEX)
    // ARM Cortex-M System Control Space (SCS): 0xE000E000 to 0xE000EFFF (NVIC, SCB, SysTick, MPU)
    if (addr >= 0xE000E000 && addr <= 0xE000EFFF) {
        return AE_MEM_TRAP_MMIO;
    }
#elif defined(AE_ARCH_RISCV)
    // RISC-V Core-Local Interruptor (CLINT) / PLIC protection
    if (addr >= 0x02000000 && addr <= 0x0C200000) {
        return AE_MEM_TRAP_MMIO;
    }
#else
    // Generic Simulation: trap NULL and 0x3FF00000 marker
    if (addr == 0 || (addr >= 0x3FF00000 && addr <= 0x3FF02000)) {
        return AE_MEM_TRAP_MMIO;
    }
#endif
    return AE_MEM_SAFE;
}

// Safe pointer write wrapper with MMIO interception
static inline bool ae_hal_safe_write32(volatile uint32_t* ptr, uint32_t val) {
    uintptr_t addr = (uintptr_t)ptr;
    ae_mem_status_t stat = ae_hal_mmio_validate_write(addr, 4, val);
    if (stat == AE_MEM_TRAP_MMIO) {
        // Intercepted safely! Suppress illegal write to hardware register
        printf("[MMIO] *0x%08X <= 0x%08X (PROTECTED - Write Suppressed Safely)\n", (unsigned int)addr, (unsigned int)val);
        return false;
    }
    // Safe memory region
    *ptr = val;
    return true;
}

// -------------------------------------------------------------
// 3. CRYPTOGRAPHIC ACCELERATION (NIST FIPS 180-4 SHA-256)
// -------------------------------------------------------------
// Universal, self-contained, portable 32-bit SHA-256 engine
typedef struct {
    uint32_t state[8];
    uint64_t count;
    uint8_t  buffer[64];
} ae_hal_sha256_ctx_t;

static inline uint32_t ae_hal_rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); }

static void ae_hal_sha256_transform(uint32_t state[8], const uint8_t data[64]) {
    static const uint32_t K[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
    };
    uint32_t W[64];
    for (int i = 0; i < 16; i++) {
        W[i] = ((uint32_t)data[i * 4] << 24) | ((uint32_t)data[i * 4 + 1] << 16) |
               ((uint32_t)data[i * 4 + 2] << 8) | ((uint32_t)data[i * 4 + 3]);
    }
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = ae_hal_rotr(W[i - 15], 7) ^ ae_hal_rotr(W[i - 15], 18) ^ (W[i - 15] >> 3);
        uint32_t s1 = ae_hal_rotr(W[i - 2], 17) ^ ae_hal_rotr(W[i - 2], 19) ^ (W[i - 2] >> 10);
        W[i] = W[i - 16] + s0 + W[i - 7] + s1;
    }
    uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
    uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = ae_hal_rotr(e, 6) ^ ae_hal_rotr(e, 11) ^ ae_hal_rotr(e, 25);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t temp1 = h + S1 + ch + K[i] + W[i];
        uint32_t S0 = ae_hal_rotr(a, 2) ^ ae_hal_rotr(a, 13) ^ ae_hal_rotr(a, 22);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t temp2 = S0 + maj;
        h = g; g = f; f = e; e = d + temp1;
        d = c; c = b; b = a; a = temp1 + temp2;
    }
    state[0] += a; state[1] += b; state[2] += c; state[3] += d;
    state[4] += e; state[5] += f; state[6] += g; state[7] += h;
}

static inline void ae_hal_sha256_init(ae_hal_sha256_ctx_t* ctx) {
    ctx->count = 0;
    ctx->state[0] = 0x6a09e667; ctx->state[1] = 0xbb67ae85;
    ctx->state[2] = 0x3c6ef372; ctx->state[3] = 0xa54ff53a;
    ctx->state[4] = 0x510e527f; ctx->state[5] = 0x9b05688c;
    ctx->state[6] = 0x1f83d9ab; ctx->state[7] = 0x5be0cd19;
}

static inline void ae_hal_sha256_update(ae_hal_sha256_ctx_t* ctx, const uint8_t* data, size_t len) {
    size_t buffer_idx = (size_t)(ctx->count & 63);
    ctx->count += len;
    while (len > 0) {
        size_t copy_len = (len < (64 - buffer_idx)) ? len : (64 - buffer_idx);
        memcpy(&ctx->buffer[buffer_idx], data, copy_len);
        buffer_idx += copy_len;
        data += copy_len;
        len -= copy_len;
        if (buffer_idx == 64) {
            ae_hal_sha256_transform(ctx->state, ctx->buffer);
            buffer_idx = 0;
        }
    }
}

static inline void ae_hal_sha256_final(ae_hal_sha256_ctx_t* ctx, uint8_t digest[32]) {
    uint8_t pad[64] = { 0x80 };
    uint64_t total_bits = ctx->count * 8;
    uint8_t len_bytes[8];
    for (int i = 0; i < 8; i++) len_bytes[i] = (uint8_t)(total_bits >> ((7 - i) * 8));

    size_t rem = (size_t)(ctx->count & 63);
    size_t pad_len = (rem < 56) ? (56 - rem) : (120 - rem);
    ae_hal_sha256_update(ctx, pad, pad_len);
    ae_hal_sha256_update(ctx, len_bytes, 8);
    for (int i = 0; i < 8; i++) {
        digest[i * 4]     = (uint8_t)(ctx->state[i] >> 24);
        digest[i * 4 + 1] = (uint8_t)(ctx->state[i] >> 16);
        digest[i * 4 + 2] = (uint8_t)(ctx->state[i] >> 8);
        digest[i * 4 + 3] = (uint8_t)(ctx->state[i]);
    }
}

static inline void ae_hal_crypto_sha256_hex(const char* input, char* out_hex65) {
    ae_hal_sha256_ctx_t ctx;
    uint8_t dig[32];
    ae_hal_sha256_init(&ctx);
    ae_hal_sha256_update(&ctx, (const uint8_t*)input, strlen(input));
    ae_hal_sha256_final(&ctx, dig);
    for (int i = 0; i < 32; i++) {
        snprintf(out_hex65 + (i * 2), 3, "%02x", dig[i]);
    }
    out_hex65[64] = '\0';
}


// -------------------------------------------------------------
// [SEC] HMAC-SHA-256 (RFC 2104) and constant-time compare, built on the
// portable SHA-256 above. Used to authenticate AetherWire messages.
// -------------------------------------------------------------
typedef struct {
    ae_hal_sha256_ctx_t inner;
    uint8_t opad_key[64];
} ae_hal_hmac_ctx_t;

static inline void ae_hal_hmac_sha256_init(ae_hal_hmac_ctx_t* h, const uint8_t* key, size_t key_len) {
    uint8_t k[64] = {0};
    if (key_len > 64) {
        ae_hal_sha256_ctx_t c;
        ae_hal_sha256_init(&c);
        ae_hal_sha256_update(&c, key, key_len);
        ae_hal_sha256_final(&c, k);            // 32 bytes, rest stays zero
    } else if (key_len) {
        memcpy(k, key, key_len);
    }
    uint8_t ipad[64];
    for (int i = 0; i < 64; i++) { ipad[i] = k[i] ^ 0x36; h->opad_key[i] = k[i] ^ 0x5c; }
    ae_hal_sha256_init(&h->inner);
    ae_hal_sha256_update(&h->inner, ipad, 64);
    memset(k, 0, sizeof(k));
    memset(ipad, 0, sizeof(ipad));
}

static inline void ae_hal_hmac_sha256_update(ae_hal_hmac_ctx_t* h, const uint8_t* data, size_t len) {
    ae_hal_sha256_update(&h->inner, data, len);
}

static inline void ae_hal_hmac_sha256_final(ae_hal_hmac_ctx_t* h, uint8_t mac[32]) {
    uint8_t inner_digest[32];
    ae_hal_sha256_final(&h->inner, inner_digest);
    ae_hal_sha256_ctx_t outer;
    ae_hal_sha256_init(&outer);
    ae_hal_sha256_update(&outer, h->opad_key, 64);
    ae_hal_sha256_update(&outer, inner_digest, 32);
    ae_hal_sha256_final(&outer, mac);
    memset(h->opad_key, 0, sizeof(h->opad_key));
    memset(inner_digest, 0, sizeof(inner_digest));
}

// [SEC] Flash filename policy shared by AetherFS, the HTTP API, telnet and
// AetherWire script push: 1..max_len chars of [A-Za-z0-9._-], no leading '.',
// no "..". Blocks path traversal and JSON/HTML injection via file names.
static inline bool ae_hal_safe_filename(const char* name, size_t max_len) {
    if (!name || !name[0] || name[0] == '.') return false;
    size_t n = 0;
    for (const char* p = name; *p; p++, n++) {
        char c = *p;
        if (n >= max_len) return false;
        bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                  c == '.' || c == '_' || c == '-';
        if (!ok) return false;
        if (c == '.' && p[1] == '.') return false;
    }
    return true;
}

// Returns true when the first n bytes match; timing does not depend on where they differ.
static inline bool ae_hal_ct_equal(const void* a, const void* b, size_t n) {
    const volatile uint8_t* x = (const volatile uint8_t*)a;
    const volatile uint8_t* y = (const volatile uint8_t*)b;
    uint8_t diff = 0;
    for (size_t i = 0; i < n; i++) diff |= (uint8_t)(x[i] ^ y[i]);
    return diff == 0;
}

// Constant-time comparison of two NUL-terminated secrets (length is not hidden).
static inline bool ae_hal_ct_streq(const char* a, const char* b) {
    if (!a || !b) return false;
    size_t la = strlen(a), lb = strlen(b);
    size_t n = la > lb ? la : lb;
    uint8_t diff = (uint8_t)(la != lb);
    for (size_t i = 0; i < n; i++) {
        uint8_t ca = (i < la) ? (uint8_t)a[i] : 0, cb = (i < lb) ? (uint8_t)b[i] : 0;
        diff |= (uint8_t)(ca ^ cb);
    }
    return diff == 0;
}

// -------------------------------------------------------------
// 4. RADIO & TRANSPORT PHYSICAL ABSTRACTION (AetherWire Transports)
// -------------------------------------------------------------
typedef void (*ae_radio_rx_cb_t)(const uint8_t* mac, const uint8_t* payload, size_t len, int rssi);

static ae_radio_rx_cb_t s_radio_rx_cb = NULL;

static inline void ae_hal_radio_register_rx(ae_radio_rx_cb_t cb) {
    s_radio_rx_cb = cb;
}

#if defined(AE_ARCH_XTENSA) && defined(ESP_PLATFORM)
#include "esp_now.h"
#include "esp_wifi.h"

static inline bool ae_hal_radio_init(uint16_t cluster_id, uint8_t channel) {
    (void)cluster_id; (void)channel;
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_wifi_set_mode(WIFI_MODE_APSTA);
    esp_wifi_start();
    esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    return (esp_now_init() == ESP_OK);
}

static inline bool ae_hal_radio_send_raw(const uint8_t* dest_mac, const uint8_t* data, size_t len) {
    if (!esp_now_is_peer_exist(dest_mac)) {
        esp_now_peer_info_t peer = {0};
        memcpy(peer.peer_addr, dest_mac, 6);
        peer.channel = 0;
        peer.encrypt = false;
        esp_now_add_peer(&peer);
    }
    return (esp_now_send(dest_mac, data, len) == ESP_OK);
}

static inline void ae_hal_radio_get_mac(uint8_t mac_out[6]) {
    esp_wifi_get_mac(WIFI_IF_STA, mac_out);
}

#else
// Generic / Bare-Metal / Loopback Radio Driver for STM32, Nordic, or Host Simulation
static uint8_t s_mock_mac[6] = { 0xAE, 0x00, 0x10, 0x24, 0x55, 0xAA };

static inline bool ae_hal_radio_init(uint16_t cluster_id, uint8_t channel) {
    (void)cluster_id; (void)channel;
    return true; // Virtual radio initialized
}

static inline bool ae_hal_radio_send_raw(const uint8_t* dest_mac, const uint8_t* data, size_t len) {
    (void)dest_mac;
    // In bare-metal or loopback simulation, if a loopback listener is attached:
    if (s_radio_rx_cb && data && len > 0) {
        s_radio_rx_cb(dest_mac, data, len, -45);
    }
    return true;
}

static inline void ae_hal_radio_get_mac(uint8_t mac_out[6]) {
    memcpy(mac_out, s_mock_mac, 6);
}
#endif

#ifdef __cplusplus
}
#endif

#endif // AETHER_HAL_H
