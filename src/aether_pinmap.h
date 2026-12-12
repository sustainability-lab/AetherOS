// ==============================================================================
// AetherOS Pin Blueprint: silicon- and RTOS-agnostic live hardware map
//
// Builds a datasheet-style description of the chip and every pin, merged from
// two sources:
//   1. Hardware readback (per-silicon decoder). Reports what the silicon is
//      actually doing, including pins configured by ESP-IDF drivers or raw
//      register writes. Implemented for ESP32 (IO_MUX + GPIO matrix).
//   2. The AetherOS pin registry. Every AetherOS API that configures a pin
//      records mode, owner and label here. On silicon without a decoder this
//      is the only source, and it still works on any target.
//
// Change tracking: ae_pinmap_refresh() rebuilds the snapshot and bumps a
// generation counter when anything changed, so clients poll cheaply with
// "since=<gen>". No background task is needed (RTOS-agnostic).
//
// Chip identification: ESP32 (esp_chip_info, eFuse package), ARM Cortex-M
// (SCB->CPUID), RISC-V (misa / mvendorid / marchid, M-mode), host.
//
// RAM (static, no heap): ESP32 build ~3.0 KB internal DRAM (48-slot registry
// 1,680 B + live snapshot 576 B + register scratch 736 B); the generated
// signal/IO_MUX/pin tables (3.9 KB) are const and live in flash.
// ==============================================================================
#ifndef AETHER_PINMAP_H
#define AETHER_PINMAP_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#include "aether_osal.h"
#include "aether_hal.h"
#include "aetheros_cron.h"     // ae_appendf(), ae_json_escape()

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#include "esp_idf_version.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_mac.h"
#include "esp_heap_caps.h"
#include "esp_efuse.h"
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifndef AE_PINMAP_MAX_PINS
#if defined(ESP_PLATFORM) && defined(CONFIG_IDF_TARGET_ESP32)
#define AE_PINMAP_MAX_PINS 48      // ESP32 has GPIO0..39
#else
#define AE_PINMAP_MAX_PINS 64
#endif
#endif

// ---------------------------------------------------------------- model
typedef enum {
    AE_PIN_ABSENT = 0,  // no such pin on this silicon
    AE_PIN_UNUSED,      // not configured (input and output disabled)
    AE_PIN_IN,          // digital input
    AE_PIN_OUT,         // push-pull output
    AE_PIN_OUT_OD,      // open-drain output
    AE_PIN_INOUT,       // input + output enabled (bidirectional GPIO)
    AE_PIN_PERIPH,      // routed to a peripheral (SPI, UART, I2C, PWM...)
    AE_PIN_ANALOG,      // ADC / DAC / touch
    AE_PIN_SYSTEM       // reserved by the system (flash, PSRAM)
} ae_pin_mode_t;

static const char* const AE_PIN_MODE_NAME[] = {
    "absent", "unused", "in", "out", "out_od", "inout", "periph", "analog", "system"
};

typedef enum { AE_OWNER_NONE = 0, AE_OWNER_SYSTEM, AE_OWNER_SCRIPT, AE_OWNER_DRIVER, AE_OWNER_NATIVE, AE_OWNER_WEB } ae_pin_owner_t;
static const char* const AE_PIN_OWNER_NAME[] = { "", "system", "script", "driver", "native", "web" };
#define AE_OWNER_COUNT 6

// Capability bits (static facts from the datasheet / generated tables)
#define AE_CAP_IN          0x0001
#define AE_CAP_OUT         0x0002
#define AE_CAP_PULL        0x0004
#define AE_CAP_ADC         0x0008
#define AE_CAP_DAC         0x0010
#define AE_CAP_TOUCH       0x0020
#define AE_CAP_RTC         0x0040
#define AE_CAP_STRAP       0x0080
#define AE_CAP_FLASH       0x0100
#define AE_CAP_PWM         0x0200
#define AE_CAP_INPUT_ONLY  0x0400
#define AE_CAP_JTAG        0x0800
#define AE_CAP_CONSOLE     0x1000

// Static, per-silicon description of one pin (const tables, flash only)
typedef struct {
    uint8_t     num;
    const char* name;        // NULL = pin does not exist
    uint16_t    caps;
    int8_t      adc_unit, adc_ch, touch, dac, rtc;
    const char* note;
} ae_pin_static_t;

// Live state of one pin (12 bytes on 32-bit targets)
typedef struct {
    uint8_t     num;
    uint8_t     mode;        // ae_pin_mode_t
    uint8_t     level;       // 0, 1, or 2 = unknown
    uint8_t     flags;       // bit0 pull-up, bit1 pull-down, bit2 open-drain, bits4-5 drive, bit6 drive known
    const char* fn;          // primary function (e.g. "SPI3 MISO", "GPIO"), NULL = none
    const char* fn_in;       // additional input routing (e.g. "UART0 RX"), NULL = none
} ae_pin_live_t;

#define AE_PF_PU    0x01
#define AE_PF_PD    0x02
#define AE_PF_OD    0x04
#define AE_PF_DRV_KNOWN 0x40

typedef struct {
    char     model[40];
    char     arch[48];
    char     rtos[48];
    char     features[64];
    char     id[40];       // MAC / CPUID / vendor-arch id
    uint32_t cpu_mhz;
    uint8_t  cores;
    uint32_t flash_bytes;
    uint32_t ram_free;
    uint32_t ram_total;
    const char* source;    // "hardware" or "registry"
} ae_chip_info_t;

// ---------------------------------------------------------------- registry
typedef struct {
    uint8_t mode;      // ae_pin_mode_t, AE_PIN_ABSENT = not noted
    uint8_t owner;     // ae_pin_owner_t
    uint8_t level;     // last level written by AetherOS (2 = unknown)
    char    fn[16];    // function noted by AetherOS (e.g. "PWM ch0")
    char    label[16]; // user label (e.g. "relay")
} ae_pinreg_t;

static ae_pinreg_t s_ae_pinreg[AE_PINMAP_MAX_PINS];
static volatile uint32_t s_ae_pinreg_seq = 0;   // bumps on every registry change

// Record that AetherOS configured a pin. fn may be NULL.
static inline void ae_pinmap_note(int pin, ae_pin_mode_t mode, ae_pin_owner_t owner, const char* fn) {
    if (pin < 0 || pin >= AE_PINMAP_MAX_PINS) return;
    ae_pinreg_t* r = &s_ae_pinreg[pin];
    r->mode = (uint8_t)mode;
    r->owner = (uint8_t)owner;
    if (mode != AE_PIN_OUT && mode != AE_PIN_OUT_OD && mode != AE_PIN_INOUT) r->level = 2;
    if (fn) { strncpy(r->fn, fn, sizeof(r->fn) - 1); r->fn[sizeof(r->fn) - 1] = '\0'; }
    else r->fn[0] = '\0';
    s_ae_pinreg_seq++;
}

// Record an output level written by AetherOS (used where the silicon cannot be read back)
static inline void ae_pinmap_note_level(int pin, int level) {
    if (pin < 0 || pin >= AE_PINMAP_MAX_PINS) return;
    uint8_t lv = level ? 1 : 0;
    if (s_ae_pinreg[pin].level != lv) { s_ae_pinreg[pin].level = lv; s_ae_pinreg_seq++; }
}

// Attach a human label to a pin ("relay", "DHT22"...). Empty string clears it.
static inline bool ae_pinmap_label(int pin, const char* label) {
    if (pin < 0 || pin >= AE_PINMAP_MAX_PINS || !label) return false;
    char* dst = s_ae_pinreg[pin].label;
    size_t n = 0;
    for (const char* p = label; *p && n < sizeof(s_ae_pinreg[pin].label) - 1; p++) {
        unsigned char c = (unsigned char)*p;
        if (c >= 32 && c < 127) dst[n++] = (char)c;   // printable ASCII only
    }
    dst[n] = '\0';
    s_ae_pinreg_seq++;
    return true;
}

static inline void ae_pinmap_release(int pin) {
    if (pin < 0 || pin >= AE_PINMAP_MAX_PINS) return;
    char keep[16];
    memcpy(keep, s_ae_pinreg[pin].label, sizeof(keep));
    memset(&s_ae_pinreg[pin], 0, sizeof(s_ae_pinreg[pin]));
    memcpy(s_ae_pinreg[pin].label, keep, sizeof(keep));
    s_ae_pinreg[pin].level = 2;
    s_ae_pinreg_seq++;
}

// ---------------------------------------------------------------- board descriptor (generic targets)
// On silicon without a decoder, a board/port can describe its pins once at boot.
static const ae_pin_static_t* s_ae_board_pins = NULL;
static int s_ae_board_npins = 0;
static const char* s_ae_board_name = NULL;

// Optional live readback for silicon with a port-level decoder (STM32, SiFive...).
// Fills mode/level/flags/fn of `out` for `pin`; returns false if unknown.
typedef bool (*ae_pinmap_readback_t)(int pin, ae_pin_live_t* out);
static ae_pinmap_readback_t s_ae_pm_readback = NULL;
static inline void ae_pinmap_set_readback(ae_pinmap_readback_t fn) { s_ae_pm_readback = fn; s_ae_pinreg_seq++; }

static inline void ae_pinmap_set_board(const char* board_name, const ae_pin_static_t* pins, int npins) {
    s_ae_board_name = board_name;
    s_ae_board_pins = pins;
    s_ae_board_npins = (npins > AE_PINMAP_MAX_PINS) ? AE_PINMAP_MAX_PINS : npins;
    s_ae_pinreg_seq++;
}

// ---------------------------------------------------------------- ESP32 decoder
// Raw per-pin register view. Filled from silicon on the device, or synthetically
// by host tests, so the decoding logic is testable without hardware.
typedef struct {
    uint8_t  present;
    uint8_t  fun_sel;    // IO_MUX MCU_SEL
    uint16_t sig_out;    // GPIO matrix output signal (256 = simple GPIO)
    uint8_t  oe, ie, od, pu, pd, drv;
    uint8_t  out_level, in_level;
} ae_esp32_pin_raw_t;

#if defined(AE_PINMAP_WITH_ESP32) || (defined(ESP_PLATFORM) && defined(CONFIG_IDF_TARGET_ESP32))
#define AE_PINMAP_HAS_ESP32 1
#include "aether_pinmap_esp32.h"

#define AE_ESP32_PIN_FUNC_GPIO   2
#define AE_ESP32_SIG_GPIO_OUT    256
#define AE_ESP32_SIG_IN_SEL_BIT  (1u << 7)

#define AE_ESP32_NO_ROUTE 0xFF
// Compact form of GPIO_FUNCm_IN_SEL_CFG_REG: the pad feeding input signal m
// through the GPIO matrix, or AE_ESP32_NO_ROUTE (constant levels 0x30/0x38
// and IO_MUX-direct routing are not matrix routes).
static inline uint8_t ae_esp32_route_of(uint32_t in_sel_reg) {
    return (in_sel_reg & AE_ESP32_SIG_IN_SEL_BIT) ? (uint8_t)(in_sel_reg & 0x3F) : AE_ESP32_NO_ROUTE;
}

// Decode one ESP32 register snapshot into live pin states.
//   raw[40]      : per-pin IO_MUX / matrix / enable / level state
//   in_route[256]: pad routed to each input signal m (ae_esp32_route_of())
static int ae_esp32_decode(const ae_esp32_pin_raw_t* raw, const uint8_t* in_route, ae_pin_live_t* out) {
    for (int p = 0; p < AE_ESP32_NPINS; p++) {
        ae_pin_live_t* o = &out[p];
        memset(o, 0, sizeof(*o));
        o->num = (uint8_t)p;
        o->level = 2;
        if (!AE_ESP32_PINS[p].name || !raw[p].present) { o->mode = AE_PIN_ABSENT; continue; }
        const ae_esp32_pin_raw_t* r = &raw[p];
        o->flags = (uint8_t)((r->pu ? AE_PF_PU : 0) | (r->pd ? AE_PF_PD : 0) | (r->od ? AE_PF_OD : 0) |
                             ((r->drv & 3) << 4) | AE_PF_DRV_KNOWN);
        bool via_gpio = (r->fun_sel == AE_ESP32_PIN_FUNC_GPIO);
        if (!via_gpio) {
            // IO_MUX routes the pad straight to a peripheral (UART0 on 1/3, flash on 6-11, ...)
            const char* f = (r->fun_sel < 6) ? AE_ESP32_IOMUX_FN[p][r->fun_sel] : NULL;
            o->fn = f ? f : "IO_MUX";
            o->mode = (AE_ESP32_PINS[p].caps & AE_CAP_FLASH) ? AE_PIN_SYSTEM : AE_PIN_PERIPH;
            if (r->ie) o->level = r->in_level;
        } else if (r->oe && r->sig_out < AE_ESP32_SIG_GPIO_OUT) {
            const char* f = AE_ESP32_OUT_SIG[r->sig_out];
            o->fn = f ? f : "matrix out";
            o->mode = AE_PIN_PERIPH;
            o->level = r->out_level;
        } else if (r->oe) {
            o->fn = "GPIO";
            o->mode = r->od ? AE_PIN_OUT_OD : (r->ie ? AE_PIN_INOUT : AE_PIN_OUT);
            o->level = r->out_level;
        } else if (r->ie) {
            o->fn = "GPIO";
            o->mode = AE_PIN_IN;
            o->level = r->in_level;
        } else {
            o->mode = AE_PIN_UNUSED;
        }
    }
    // Inputs routed through the GPIO matrix (e.g. SPI MISO, UART RX, I2C SDA)
    for (int m = 0; m < 256; m++) {
        int p = in_route[m];
        if (p >= AE_ESP32_NPINS || !AE_ESP32_IN_SIG[m] || out[p].mode == AE_PIN_ABSENT) continue;
        ae_pin_live_t* o = &out[p];
        if (o->mode == AE_PIN_IN || o->mode == AE_PIN_UNUSED) {
            o->mode = AE_PIN_PERIPH;
            o->fn = AE_ESP32_IN_SIG[m];
        } else if (!o->fn_in && (!o->fn || strcmp(o->fn, AE_ESP32_IN_SIG[m]) != 0)) {
            o->fn_in = AE_ESP32_IN_SIG[m];       // e.g. I2C SDA: output + input on one pad
        }
    }
    return AE_ESP32_NPINS;
}
#endif

#if defined(ESP_PLATFORM) && defined(CONFIG_IDF_TARGET_ESP32)
// Read the live register snapshot from the silicon.
static int ae_esp32_read_hw(ae_esp32_pin_raw_t* raw, uint8_t* in_route) {
    uint32_t out_lo = REG_READ(GPIO_OUT_REG), out_hi = REG_READ(GPIO_OUT1_REG);
    uint32_t in_lo = REG_READ(GPIO_IN_REG),   in_hi = REG_READ(GPIO_IN1_REG);
    for (int p = 0; p < AE_ESP32_NPINS; p++) {
        memset(&raw[p], 0, sizeof(raw[p]));
        if (!AE_ESP32_PINS[p].name || !GPIO_IS_VALID_GPIO(p)) continue;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
        gpio_io_config_t c;
        if (gpio_get_io_config((gpio_num_t)p, &c) != ESP_OK) continue;
        raw[p].present = 1;
        raw[p].fun_sel = (uint8_t)c.fun_sel;
        raw[p].sig_out = (uint16_t)c.sig_out;
        raw[p].oe = c.oe; raw[p].ie = c.ie; raw[p].od = c.od;
        raw[p].pu = c.pu; raw[p].pd = c.pd; raw[p].drv = (uint8_t)c.drv;
#else
        continue;   // older ESP-IDF: fall back to the registry only
#endif
        raw[p].out_level = (uint8_t)((p < 32 ? (out_lo >> p) : (out_hi >> (p - 32))) & 1u);
        raw[p].in_level  = (uint8_t)((p < 32 ? (in_lo >> p)  : (in_hi >> (p - 32)))  & 1u);
    }
    for (int m = 0; m < 256; m++) in_route[m] = ae_esp32_route_of(REG_READ(GPIO_FUNC0_IN_SEL_CFG_REG + 4 * m));
    return AE_ESP32_NPINS;
}
#endif

// ---------------------------------------------------------------- chip identification
#if defined(AE_ARCH_ARM_CORTEX) && !defined(ESP_PLATFORM) && !defined(AE_BAREMETAL_SIM)
static inline const char* ae_cortex_part_name(uint32_t partno) {
    switch (partno) {
        case 0xC20: return "Cortex-M0";   case 0xC60: return "Cortex-M0+";
        case 0xC21: return "Cortex-M1";   case 0xC23: return "Cortex-M3";
        case 0xC24: return "Cortex-M4";   case 0xC27: return "Cortex-M7";
        case 0xD20: return "Cortex-M23";  case 0xD21: return "Cortex-M33";
        case 0xD22: return "Cortex-M55";  case 0xD23: return "Cortex-M85";
        case 0xD24: return "Cortex-M52";
        default:    return NULL;
    }
}
#endif

static void ae_pinmap_chip_info(ae_chip_info_t* c) {
    memset(c, 0, sizeof(*c));
    snprintf(c->rtos, sizeof(c->rtos), "%s", AE_OSAL_NAME);
    snprintf(c->arch, sizeof(c->arch), "%s", AE_ARCH_NAME);
    c->cores = 1;
    c->source = "registry";
#if defined(ESP_PLATFORM)
    esp_chip_info_t ci;
    esp_chip_info(&ci);
    c->cores = ci.cores;
#if defined(CONFIG_IDF_TARGET_ESP32)
    static const char* const pkg[] = { "D0WDQ6", "D0WDQ5", "D2WDQ5", "?", "PICO-D4", "PICO-V3-02", "D0WDR2-V3" };
    uint32_t pv = esp_efuse_get_pkg_ver();
    snprintf(c->model, sizeof(c->model), "ESP32-%s rev v%d.%d", (pv < 7) ? pkg[pv] : "?",
             ci.revision / 100, ci.revision % 100);
    snprintf(c->arch, sizeof(c->arch), "Xtensa LX6 x%d", ci.cores);
    c->source = "hardware";
#else
    snprintf(c->model, sizeof(c->model), "%s rev v%d.%d", CONFIG_IDF_TARGET, ci.revision / 100, ci.revision % 100);
#endif
    snprintf(c->features, sizeof(c->features), "%s%s%s%s",
             (ci.features & CHIP_FEATURE_WIFI_BGN) ? "Wi-Fi 802.11bgn, " : "",
             (ci.features & CHIP_FEATURE_BT) ? "Bluetooth Classic, " : "",
             (ci.features & CHIP_FEATURE_BLE) ? "BLE, " : "",
             (ci.features & CHIP_FEATURE_EMB_PSRAM) ? "embedded PSRAM, " : "");
    size_t fl = strlen(c->features);
    if (fl >= 2) c->features[fl - 2] = '\0';
#ifdef CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ
    c->cpu_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
#endif
    uint32_t fsz = 0;
    if (esp_flash_get_size(NULL, &fsz) == ESP_OK) c->flash_bytes = fsz;
    c->ram_free = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    c->ram_total = (uint32_t)heap_caps_get_total_size(MALLOC_CAP_INTERNAL);
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(c->id, sizeof(c->id), "MAC %02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
#elif defined(AE_ARCH_ARM_CORTEX) && !defined(AE_BAREMETAL_SIM)
    uint32_t cpuid = *(volatile uint32_t*)0xE000ED00u;           // SCB->CPUID
    const char* nm = ae_cortex_part_name((cpuid >> 4) & 0xFFF);
    snprintf(c->arch, sizeof(c->arch), "Arm %s r%up%u", nm ? nm : "Cortex-M (unknown part)",
             (unsigned)((cpuid >> 20) & 0xF), (unsigned)(cpuid & 0xF));
    snprintf(c->id, sizeof(c->id), "CPUID 0x%08X", (unsigned)cpuid);
    snprintf(c->model, sizeof(c->model), "%s", s_ae_board_name ? s_ae_board_name : "Arm Cortex-M MCU");
    if (s_ae_pm_readback) c->source = "hardware";
#elif defined(AE_ARCH_RISCV) && !defined(AE_BAREMETAL_SIM) && !defined(AE_PINMAP_NO_CSR)
    unsigned long misa = 0, mvendor = 0, march = 0;
    __asm__ volatile ("csrr %0, misa" : "=r"(misa));              // machine mode only
    __asm__ volatile ("csrr %0, mvendorid" : "=r"(mvendor));
    __asm__ volatile ("csrr %0, marchid" : "=r"(march));
    int xlen = (sizeof(long) == 8) ? 64 : 32;
    char ext[27]; int n = 0;
    static const char order[] = "IEMAFDQCBKJTPVNHSU";             // canonical-ish order, base first
    for (const char* o = order; *o && n < 26; o++) if (misa & (1ul << (*o - 'A'))) ext[n++] = *o;
    ext[n] = '\0';
    snprintf(c->arch, sizeof(c->arch), "RISC-V RV%d%s", xlen, ext);
    snprintf(c->id, sizeof(c->id), "mvendorid 0x%lX marchid 0x%lX", mvendor, march);
    snprintf(c->model, sizeof(c->model), "%s", s_ae_board_name ? s_ae_board_name : "RISC-V MCU");
    if (s_ae_pm_readback) c->source = "hardware";
#else
    snprintf(c->model, sizeof(c->model), "%s", s_ae_board_name ? s_ae_board_name : "Host simulation");
#endif
}

// ---------------------------------------------------------------- snapshot & change tracking
static ae_pin_live_t s_ae_pm_live[AE_PINMAP_MAX_PINS];
static int           s_ae_pm_count = 0;
static uint32_t      s_ae_pm_gen = 0;
static uint32_t      s_ae_pm_hash = 0;
static const char*   s_ae_pm_source = "registry";
static const ae_pin_static_t* s_ae_pm_static = NULL;   // static table backing s_ae_pm_live
static ae_mutex_handle_t s_ae_pm_mutex = NULL;

// HAL observer: native code using ae_hal_gpio_* shows up as owner "native"
static void ae_pinmap_hal_observer(int pin, int mode, int level) {
    if (mode >= 0) {
        ae_pin_mode_t m = AE_PIN_OUT;
        if (mode == AE_GPIO_INPUT || mode == AE_GPIO_INPUT_PULLUP || mode == AE_GPIO_INPUT_PULLDOWN) m = AE_PIN_IN;
        else if (mode == AE_GPIO_OUTPUT_OPEN_DRAIN) m = AE_PIN_OUT_OD;
        ae_pinmap_note(pin, m, AE_OWNER_NATIVE, NULL);
    }
    if (level >= 0) {
        if (pin >= 0 && pin < AE_PINMAP_MAX_PINS && !s_ae_pinreg[pin].mode) ae_pinmap_note(pin, AE_PIN_OUT, AE_OWNER_NATIVE, NULL);
        ae_pinmap_note_level(pin, level);
    }
}

static inline void ae_pinmap_init(void) {
    if (!s_ae_pm_mutex) s_ae_pm_mutex = ae_mutex_create();
    for (int i = 0; i < AE_PINMAP_MAX_PINS; i++) if (!s_ae_pinreg[i].mode) s_ae_pinreg[i].level = 2;
    ae_hal_gpio_set_observer(ae_pinmap_hal_observer);
}

static inline uint32_t ae_pm_fnv(uint32_t h, const void* d, size_t n) {
    const uint8_t* p = (const uint8_t*)d;
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 16777619u; }
    return h;
}

// Overlay registry facts on a live pin (owner/label always; mode/fn when hardware is silent)
static inline void ae_pm_overlay(ae_pin_live_t* o, bool hw_known) {
    if (o->num >= AE_PINMAP_MAX_PINS) return;
    const ae_pinreg_t* r = &s_ae_pinreg[o->num];
    if (!r->mode) return;
    if (!hw_known || o->mode == AE_PIN_UNUSED) {
        o->mode = r->mode;
        if (r->fn[0]) o->fn = r->fn; else if (!o->fn) o->fn = "GPIO";
        if (o->level == 2) o->level = r->level;
    } else if (r->mode == AE_PIN_ANALOG && o->mode != AE_PIN_SYSTEM) {
        o->mode = AE_PIN_ANALOG;            // ADC/DAC look "unused" to the digital matrix
        if (r->fn[0]) o->fn = r->fn;
    }
}

// Rebuild the snapshot. Returns the current generation (bumped only on change).
static uint32_t ae_pinmap_refresh(void) {
    if (!s_ae_pm_mutex) ae_pinmap_init();
    if (s_ae_pm_mutex) ae_mutex_lock(s_ae_pm_mutex, 0xFFFFFFFF);
    int count = 0;
#if defined(ESP_PLATFORM) && defined(CONFIG_IDF_TARGET_ESP32)
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
#define AE_PM_HW_READBACK 1
#endif
#endif
#if defined(AE_PM_HW_READBACK)
    static ae_esp32_pin_raw_t raw[AE_ESP32_NPINS];
    static uint8_t in_route[256];
    ae_esp32_read_hw(raw, in_route);
    count = ae_esp32_decode(raw, in_route, s_ae_pm_live);
    s_ae_pm_static = AE_ESP32_PINS;
    s_ae_pm_source = "hardware";
    for (int i = 0; i < count; i++) if (s_ae_pm_live[i].mode != AE_PIN_ABSENT) ae_pm_overlay(&s_ae_pm_live[i], true);
#else
    // Generic silicon: board descriptor if registered, else every pin AetherOS has touched.
    // A port readback hook (if any) supplies live hardware state per pin.
    s_ae_pm_static = s_ae_board_pins;
    s_ae_pm_source = (s_ae_pm_readback && s_ae_board_pins) ? "hardware" : "registry";
    int n = s_ae_board_pins ? s_ae_board_npins : AE_PINMAP_MAX_PINS;
    for (int i = 0; i < n; i++) {
        int pin = s_ae_board_pins ? s_ae_board_pins[i].num : i;
        bool exists = s_ae_board_pins ? (s_ae_board_pins[i].name != NULL) : (s_ae_pinreg[i].mode != 0);
        if (!s_ae_board_pins && !exists) continue;
        ae_pin_live_t* o = &s_ae_pm_live[count++];
        memset(o, 0, sizeof(*o));
        o->num = (uint8_t)pin;
        o->level = 2;
        o->mode = exists ? AE_PIN_UNUSED : AE_PIN_ABSENT;
        bool hw = false;
        if (exists && s_ae_pm_readback) {
            hw = s_ae_pm_readback(pin, o);
            o->num = (uint8_t)pin;
        }
        if (exists) ae_pm_overlay(o, hw);
    }
#endif
    s_ae_pm_count = count;
    uint32_t h = ae_pm_fnv(2166136261u, s_ae_pm_live, sizeof(ae_pin_live_t) * (size_t)count);
    for (int i = 0; i < AE_PINMAP_MAX_PINS; i++) h = ae_pm_fnv(h, s_ae_pinreg[i].label, strlen(s_ae_pinreg[i].label));
    if (h != s_ae_pm_hash || s_ae_pm_gen == 0) { s_ae_pm_hash = h; s_ae_pm_gen++; }
    uint32_t g = s_ae_pm_gen;
    if (s_ae_pm_mutex) ae_mutex_unlock(s_ae_pm_mutex);
    return g;
}

static inline const ae_pin_static_t* ae_pm_static_for(int num) {
    if (!s_ae_pm_static) return NULL;
#if defined(AE_PINMAP_HAS_ESP32)
    if (s_ae_pm_static == AE_ESP32_PINS) return (num >= 0 && num < AE_ESP32_NPINS) ? &AE_ESP32_PINS[num] : NULL;
#endif
    for (int i = 0; i < s_ae_board_npins; i++) if (s_ae_board_pins[i].num == num) return &s_ae_board_pins[i];
    return NULL;
}

// "ADC1_CH6 TOUCH0 DAC1 RTC4 PWM STRAP ..." (static capability summary)
static size_t ae_pm_caps_text(const ae_pin_static_t* s, char* out, size_t cap) {
    size_t o = 0;
    if (!cap) return 0;
    out[0] = '\0';
    if (!s) return 0;
    if (s->caps & AE_CAP_IN)  o = ae_appendf(out, cap, o, "IN ");
    if (s->caps & AE_CAP_OUT) o = ae_appendf(out, cap, o, "OUT ");
    if (s->caps & AE_CAP_PWM) o = ae_appendf(out, cap, o, "PWM ");
    if (s->adc_unit >= 0) o = ae_appendf(out, cap, o, "ADC%d_CH%d ", s->adc_unit, s->adc_ch);
    if (s->dac >= 0)      o = ae_appendf(out, cap, o, "DAC%d ", s->dac);
    if (s->touch >= 0)    o = ae_appendf(out, cap, o, "TOUCH%d ", s->touch);
    if (s->rtc >= 0)      o = ae_appendf(out, cap, o, "RTC_GPIO%d ", s->rtc);
    if (s->caps & AE_CAP_INPUT_ONLY) o = ae_appendf(out, cap, o, "INPUT_ONLY ");
    if (s->caps & AE_CAP_STRAP)  o = ae_appendf(out, cap, o, "STRAP ");
    if (s->caps & AE_CAP_FLASH)  o = ae_appendf(out, cap, o, "FLASH ");
    if (s->caps & AE_CAP_JTAG)   o = ae_appendf(out, cap, o, "JTAG ");
    if (s->caps & AE_CAP_CONSOLE) o = ae_appendf(out, cap, o, "CONSOLE ");
    if (o && out[o - 1] == ' ') out[--o] = '\0';
    return o;
}

// ---------------------------------------------------------------- JSON (web UI / any transport)
// Chip JSON: {"model":..,"arch":..,"rtos":..,"features":..,"id":..,"cpu_mhz":..,...}
static int ae_pinmap_chip_json(char* buf, size_t cap) {
    ae_chip_info_t c;
    ae_pinmap_chip_info(&c);
    char e_model[96], e_arch[112], e_rtos[112], e_feat[144], e_id[96];
    ae_json_escape(c.model, e_model, sizeof(e_model));
    ae_json_escape(c.arch, e_arch, sizeof(e_arch));
    ae_json_escape(c.rtos, e_rtos, sizeof(e_rtos));
    ae_json_escape(c.features, e_feat, sizeof(e_feat));
    ae_json_escape(c.id, e_id, sizeof(e_id));
    size_t o = ae_appendf(buf, cap, 0,
        "{\"model\":\"%s\",\"arch\":\"%s\",\"rtos\":\"%s\",\"features\":\"%s\",\"id\":\"%s\","
        "\"cpu_mhz\":%u,\"cores\":%u,\"flash\":%u,\"ram_free\":%u,\"ram_total\":%u,\"source\":\"%s\"}",
        e_model, e_arch, e_rtos, e_feat, e_id, (unsigned)c.cpu_mhz, (unsigned)c.cores,
        (unsigned)c.flash_bytes, (unsigned)c.ram_free, (unsigned)c.ram_total, c.source);
    return (int)o;
}

// Pins JSON. If `since` equals the current generation, returns {"gen":N,"changed":false}.
static int ae_pinmap_json(char* buf, size_t cap, uint32_t since) {
    uint32_t gen = ae_pinmap_refresh();
    if (since && since == gen) return (int)ae_appendf(buf, cap, 0, "{\"gen\":%u,\"changed\":false}", (unsigned)gen);
    if (s_ae_pm_mutex) ae_mutex_lock(s_ae_pm_mutex, 0xFFFFFFFF);
    size_t o = ae_appendf(buf, cap, 0, "{\"gen\":%u,\"changed\":true,\"source\":\"%s\",\"pins\":[",
                          (unsigned)gen, s_ae_pm_source);
    bool first = true;
    for (int i = 0; i < s_ae_pm_count; i++) {
        const ae_pin_live_t* p = &s_ae_pm_live[i];
        const ae_pin_static_t* s = ae_pm_static_for(p->num);
        const ae_pinreg_t* r = (p->num < AE_PINMAP_MAX_PINS) ? &s_ae_pinreg[p->num] : NULL;
        char caps[96], e_fn[48], e_fn2[48], e_label[40], e_note[160], e_name[24];
        ae_pm_caps_text(s, caps, sizeof(caps));
        ae_json_escape(p->fn ? p->fn : "", e_fn, sizeof(e_fn));
        ae_json_escape(p->fn_in ? p->fn_in : "", e_fn2, sizeof(e_fn2));
        ae_json_escape(r ? r->label : "", e_label, sizeof(e_label));
        ae_json_escape((s && s->note) ? s->note : "", e_note, sizeof(e_note));
        if (s && s->name) ae_json_escape(s->name, e_name, sizeof(e_name));
        else snprintf(e_name, sizeof(e_name), "P%u", (unsigned)p->num);
        int pull = ((p->flags & AE_PF_PU) ? 1 : 0) | ((p->flags & AE_PF_PD) ? 2 : 0);
        int drv = (p->flags & AE_PF_DRV_KNOWN) ? ((p->flags >> 4) & 3) : -1;
        size_t before = o;
        o = ae_appendf(buf, cap, o,
            "%s{\"n\":%u,\"name\":\"%s\",\"mode\":\"%s\",\"fn\":\"%s\",\"fn_in\":\"%s\",\"lvl\":%d,"
            "\"pull\":%d,\"od\":%d,\"drv\":%d,\"caps\":\"%s\",\"note\":\"%s\",\"owner\":\"%s\",\"label\":\"%s\"}",
            first ? "" : ",", (unsigned)p->num, e_name, AE_PIN_MODE_NAME[p->mode < 9 ? p->mode : 0], e_fn, e_fn2,
            p->level > 1 ? -1 : (int)p->level, pull, (p->flags & AE_PF_OD) ? 1 : 0, drv, caps, e_note,
            r ? AE_PIN_OWNER_NAME[r->owner < AE_OWNER_COUNT ? r->owner : 0] : "", e_label);
        if (o >= cap - 4) { o = before; buf[o] = '\0'; break; }   // keep the JSON well-formed
        first = false;
    }
    o = ae_appendf(buf, cap, o, "]}");
    if (s_ae_pm_mutex) ae_mutex_unlock(s_ae_pm_mutex);
    return (int)o;
}

// ---------------------------------------------------------------- text (consoles on any target)
// One-line description of a pin: "GPIO19 periph SPI3 MISO  lvl=1 pull=up  [ADC.. ] note"
static int ae_pinmap_pin_text(int pin, char* out, size_t cap) {
    ae_pinmap_refresh();
    if (s_ae_pm_mutex) ae_mutex_lock(s_ae_pm_mutex, 0xFFFFFFFF);
    int idx = -1;
    for (int i = 0; i < s_ae_pm_count; i++) if (s_ae_pm_live[i].num == pin) { idx = i; break; }
    size_t o = 0;
    if (idx < 0 || s_ae_pm_live[idx].mode == AE_PIN_ABSENT) {
        o = ae_appendf(out, cap, 0, "pin %d: not present / not known", pin);
    } else {
        const ae_pin_live_t* p = &s_ae_pm_live[idx];
        const ae_pin_static_t* s = ae_pm_static_for(p->num);
        const ae_pinreg_t* r = &s_ae_pinreg[p->num < AE_PINMAP_MAX_PINS ? p->num : 0];
        char caps[96];
        ae_pm_caps_text(s, caps, sizeof(caps));
        char nm[12];
        if (s && s->name) snprintf(nm, sizeof(nm), "%s", s->name); else snprintf(nm, sizeof(nm), "P%u", (unsigned)p->num);
        o = ae_appendf(out, cap, 0, "%-7s %-7s %-18s", nm, AE_PIN_MODE_NAME[p->mode], p->fn ? p->fn : "-");
        if (p->fn_in) o = ae_appendf(out, cap, o, " +%s", p->fn_in);
        if (p->level <= 1) o = ae_appendf(out, cap, o, " lvl=%u", p->level);
        if (p->flags & AE_PF_PU) o = ae_appendf(out, cap, o, " pull-up");
        if (p->flags & AE_PF_PD) o = ae_appendf(out, cap, o, " pull-down");
        if (r->label[0]) o = ae_appendf(out, cap, o, " \"%s\"", r->label);
        if (r->owner && r->owner < AE_OWNER_COUNT) o = ae_appendf(out, cap, o, " (%s)", AE_PIN_OWNER_NAME[r->owner]);
        if (caps[0]) o = ae_appendf(out, cap, o, "  [%s]", caps);
    }
    if (s_ae_pm_mutex) ae_mutex_unlock(s_ae_pm_mutex);
    return (int)o;
}

// Print the whole blueprint through any line sink (printf, socket, UART...)
typedef void (*ae_pinmap_emit_t)(const char* line, void* ctx);
static void ae_pinmap_print(ae_pinmap_emit_t emit, void* ctx) {
    char line[200];
    ae_chip_info_t c;
    ae_pinmap_chip_info(&c);
    snprintf(line, sizeof(line), "=== %s | %s | %s ===", c.model, c.arch, c.rtos); emit(line, ctx);
    if (c.id[0]) { snprintf(line, sizeof(line), "    %s%s%s", c.id, c.features[0] ? " | " : "", c.features); emit(line, ctx); }
    uint32_t gen = ae_pinmap_refresh();
    snprintf(line, sizeof(line), "    pin source: %s, generation %u", s_ae_pm_source, (unsigned)gen); emit(line, ctx);
    for (int i = 0; i < s_ae_pm_count; i++) {
        if (s_ae_pm_live[i].mode == AE_PIN_ABSENT) continue;
        ae_pinmap_pin_text(s_ae_pm_live[i].num, line, sizeof(line));
        emit(line, ctx);
    }
}

#ifdef __cplusplus
}
#endif

#endif // AETHER_PINMAP_H
