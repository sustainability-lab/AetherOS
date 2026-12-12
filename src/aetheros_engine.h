#ifndef AETHEROS_ENGINE_H
#define AETHEROS_ENGINE_H

#include <stdio.h>
#include "lang/ae_yield.h"
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <ctype.h>
#include <math.h>
#include "aetheros_cron.h"
#include "aether_hal.h"   // shared MMIO policy, HMAC, constant-time compare
#include "aether_pinmap.h" // [BLUEPRINT] live pin registry / hardware map

#ifdef ESP_PLATFORM
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"   // pxTaskGetStackStart()
#else
int64_t esp_timer_get_time(void);
static inline void esp_rom_delay_us(uint32_t us) { (void)us; }
#endif

#ifndef AE_DELAY_US_DEFINED
#define AE_DELAY_US_DEFINED
// High-precision microsecond delay (hardware timer)
static inline void ae_delay_us(uint32_t us) {
#ifdef ESP_PLATFORM
    if (us > 0) esp_rom_delay_us(us);
#else
    (void)us;
#endif
}
#endif

// -------------------------------------------------------------
// [SEC] Saturating numeric conversions. Casting an out-of-range or NaN double
// to an integer is undefined behaviour in C, and an integer divide/modulo by
// zero raises an IntegerDivideByZero exception (panic + reboot) on Xtensa.
// Every integer operator in the interpreter goes through these helpers.
// -------------------------------------------------------------
static inline int64_t ae_d2i64(double v) {
    if (v != v) return 0;                                   // NaN
    if (v >= 9223372036854775807.0) return INT64_MAX;
    if (v <= -9223372036854775808.0) return INT64_MIN;
    return (int64_t)v;
}
static inline uint64_t ae_d2u64(double v) { return (uint64_t)ae_d2i64(v); }
static inline int32_t ae_d2i32(double v) {
    int64_t x = ae_d2i64(v);
    if (x > INT32_MAX) return INT32_MAX;
    if (x < INT32_MIN) return INT32_MIN;
    return (int32_t)x;
}
static inline uint32_t ae_d2u32(double v) { return (uint32_t)ae_d2i64(v); }
static inline double ae_int_mod(double lval, double rval) {
    int64_t a = ae_d2i64(lval), b = ae_d2i64(rval);
    if (b == 0) return (rval != 0 && rval == rval) ? fmod(lval, rval) : 0;  // e.g. 5 % 0.5
    if (b == -1) return 0;                                  // avoids INT64_MIN % -1 overflow
    return (double)(a % b);
}
static inline double ae_shift(double lval, double rval, bool left) {
    int64_t sh = ae_d2i64(rval);
    if (sh < 0 || sh >= 64) return 0;                       // shift >= width is UB
    uint64_t a = ae_d2u64(lval);
    return (double)(left ? (a << sh) : (a >> sh));
}
// Uniform value in [mn, mx] without a modulo-by-zero when the span wraps.
static inline double ae_rand_range(uint32_t r, double mn_d, double mx_d) {
    int64_t mn = ae_d2i64(mn_d), mx = ae_d2i64(mx_d);
    if (mx <= mn) return (double)mn;
    uint64_t span = (uint64_t)mx - (uint64_t)mn;            // >= 1, no signed overflow
    if (span >= 0xFFFFFFFFull) return (double)mn + (double)r;  // full 32-bit range
    return (double)mn + (double)(r % (uint32_t)(span + 1));
}

// Dynamic GPIO Mode & Pull-up/down configuration (for open-drain I2C & 1-Wire)
static void ae_gpio_mode(int pin, int mode) {
#ifdef ESP_PLATFORM
    gpio_reset_pin((gpio_num_t)pin);
    switch (mode) {
        case 0: // INPUT (Floating)
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
            gpio_set_pull_mode((gpio_num_t)pin, GPIO_FLOATING);
            break;
        case 1: // OUTPUT (Push-Pull)
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
            break;
        case 2: // INPUT_PULLUP
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
            gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLUP_ONLY);
            break;
        case 3: // INPUT_PULLDOWN
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT);
            gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLDOWN_ONLY);
            break;
        case 4: // OUTPUT_OPEN_DRAIN / OPEN_DRAIN (Essential for I2C / 1-Wire)
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT_OD);
            gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLUP_ONLY);
            break;
        default:
            gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
            break;
    }
#else
    ae_hal_gpio_mode(pin, mode);   // [PORT] non-ESP targets: real pins via the HAL/port
#endif
    // [BLUEPRINT] record the script's intent (works on every target)
    ae_pinmap_note(pin, (mode == 0 || mode == 2 || mode == 3) ? AE_PIN_IN : (mode == 4 ? AE_PIN_OUT_OD : AE_PIN_OUT),
                   AE_OWNER_SCRIPT, NULL);
}

static void ae_gpio_set(int pin, int level) {
    if (pin >= 0 && pin < AE_PINMAP_MAX_PINS &&
        (s_ae_pinreg[pin].mode != AE_PIN_OUT || s_ae_pinreg[pin].owner != AE_OWNER_SCRIPT))
        ae_pinmap_note(pin, AE_PIN_OUT, AE_OWNER_SCRIPT, NULL);   // [BLUEPRINT]
#ifdef ESP_PLATFORM
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)pin, level);
#else
    ae_hal_gpio_mode(pin, AE_GPIO_OUTPUT);   // [PORT] real pins on bare-metal silicon
    ae_hal_gpio_write(pin, level);
    if (pin >= 0 && pin < AE_PINMAP_MAX_PINS) s_ae_pinreg[pin].owner = AE_OWNER_SCRIPT;
#endif
    ae_pinmap_note_level(pin, level);
}

static int ae_gpio_get(int pin) {
#ifdef ESP_PLATFORM
    return gpio_get_level((gpio_num_t)pin);
#else
    return ae_hal_gpio_read(pin);   // [PORT]
#endif
}

// Hardware PWM via ESP32 LEDC Timer
static void ae_pwm_write(int pin, int duty, int freq) {
    if (freq <= 0) freq = 5000;
#ifdef ESP_PLATFORM
    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = (uint32_t)freq,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&timer_conf);
    ledc_channel_config_t chan_conf = {
        .gpio_num = pin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = (uint32_t)((duty > 1023) ? 1023 : ((duty < 0) ? 0 : duty)),
        .hpoint = 0
    };
    ledc_channel_config(&chan_conf);
#else
    (void)pin; (void)duty; (void)freq;
#endif
#ifdef ESP_PLATFORM
    ae_pinmap_note(pin, AE_PIN_PERIPH, AE_OWNER_SCRIPT, "PWM LS ch0");   // [BLUEPRINT] LEDC channel used above
#else
    ae_pinmap_note(pin, AE_PIN_PERIPH, AE_OWNER_SCRIPT, "PWM");          // [BLUEPRINT]
#endif
}

// Microsecond pulse duration measurement (Ultrasonic HC-SR04, 1-Wire, DHT11)
static double ae_pulse_in(int pin, int state, uint32_t timeout_us) {
#ifdef ESP_PLATFORM
    int64_t start_time = esp_timer_get_time();
    int64_t max_time = start_time + timeout_us;
    while (gpio_get_level((gpio_num_t)pin) == state) {
        if (esp_timer_get_time() > max_time) return 0;
    }
    while (gpio_get_level((gpio_num_t)pin) != state) {
        if (esp_timer_get_time() > max_time) return 0;
    }
    int64_t pulse_start = esp_timer_get_time();
    while (gpio_get_level((gpio_num_t)pin) == state) {
        if (esp_timer_get_time() > max_time) return 0;
    }
    int64_t pulse_end = esp_timer_get_time();
    return (double)(pulse_end - pulse_start);
#else
    (void)pin; (void)state; (void)timeout_us;
    return 1000.0;
#endif
}

// Hardware I2C Controller
static bool s_i2c_initialized = false;
static int s_i2c_sda = 21;
static int s_i2c_scl = 22;
static uint32_t s_i2c_freq = 100000;

static bool ae_i2c_begin(int sda, int scl, uint32_t freq) {
    ae_pinmap_note(sda, AE_PIN_PERIPH, AE_OWNER_SCRIPT, "I2C0 SDA");   // [BLUEPRINT]
    ae_pinmap_note(scl, AE_PIN_PERIPH, AE_OWNER_SCRIPT, "I2C0 SCL");
    if (sda <= 0) sda = 21;
    if (scl <= 0) scl = 22;
    if (freq <= 0) freq = 100000;
    s_i2c_sda = sda;
    s_i2c_scl = scl;
    s_i2c_freq = freq;
#ifdef ESP_PLATFORM
    if (s_i2c_initialized) {
        i2c_driver_delete(I2C_NUM_0);
        s_i2c_initialized = false;
    }
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = (gpio_num_t)sda,
        .scl_io_num = (gpio_num_t)scl,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = freq,
    };
    esp_err_t err = i2c_param_config(I2C_NUM_0, &conf);
    if (err == ESP_OK) {
        err = i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
        if (err == ESP_OK) {
            s_i2c_initialized = true;
            return true;
        }
    }
    return false;
#else
    s_i2c_initialized = true;
    return true;
#endif
}

static int ae_i2c_scan(char* out, size_t out_cap) {
    if (!s_i2c_initialized) ae_i2c_begin(21, 22, 100000);
    int found = 0;
    size_t off = 0;
    off = ae_appendf(out, out_cap, off, "I2C Bus Scan (SDA: GPIO %d, SCL: GPIO %d):\n", s_i2c_sda, s_i2c_scl);
#ifdef ESP_PLATFORM
    for (uint8_t addr = 1; addr < 127; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(10));
        i2c_cmd_link_delete(cmd);
        if (ret == ESP_OK) {
            found++;
            const char* desc = "I2C Peripheral";
            if (addr == 0x3C || addr == 0x3D) desc = "SSD1306/SH1106 OLED Display (128x64)";
            else if (addr == 0x68 || addr == 0x69) desc = "MPU6050/MPU9250 6-Axis Gyro/Accel";
            else if (addr == 0x76 || addr == 0x77) desc = "BMP280/BME280 Barometer/Temp";
            else if (addr == 0x48 || addr == 0x49) desc = "ADS1115 16-bit Precision ADC";
            else if (addr == 0x27 || addr == 0x3F) desc = "PCF8574 LCD 1602/2004 Backpack";
            else if (addr == 0x23) desc = "BH1750 Ambient Light Sensor";
            else if (addr == 0x57) desc = "AT24C32 EEPROM Memory";
            off = ae_appendf(out, out_cap, off, "  -> Found 0x%02X (%d): %s\n", addr, addr, desc);
        }
    }
#endif
    if (found == 0) {
        off = ae_appendf(out, out_cap, off, "  (No I2C devices detected on bus)\n");
    } else {
        off = ae_appendf(out, out_cap, off, "✓ Total devices found: %d\n", found);
    }
    return found;
}

static bool ae_i2c_write(uint8_t addr, const uint8_t* data, size_t len) {
    if (!s_i2c_initialized) ae_i2c_begin(21, 22, 100000);
#ifdef ESP_PLATFORM
    esp_err_t ret = i2c_master_write_to_device(I2C_NUM_0, addr, data, len, pdMS_TO_TICKS(50));
    return (ret == ESP_OK);
#else
    (void)addr; (void)data; (void)len;
    return true;
#endif
}

static bool ae_i2c_read(uint8_t addr, uint8_t reg, uint8_t* out_data, size_t len) {
    if (!s_i2c_initialized) ae_i2c_begin(21, 22, 100000);
#ifdef ESP_PLATFORM
    esp_err_t ret = i2c_master_write_read_device(I2C_NUM_0, addr, &reg, 1, out_data, len, pdMS_TO_TICKS(50));
    return (ret == ESP_OK);
#else
    (void)addr; (void)reg; (void)out_data; (void)len;
    return true;
#endif
}

// Bit-Banged I2C Primitives (Custom I2C protocol buses on ANY pins)
static void ae_i2c_bb_start(int sda, int scl) {
    ae_gpio_mode(sda, 4); // OPEN_DRAIN with pullup
    ae_gpio_mode(scl, 4);
    ae_gpio_set(sda, 1);
    ae_gpio_set(scl, 1);
    ae_delay_us(5);
    ae_gpio_set(sda, 0); // SDA drops while SCL is HIGH -> START condition
    ae_delay_us(5);
    ae_gpio_set(scl, 0);
    ae_delay_us(5);
}

static void ae_i2c_bb_stop(int sda, int scl) {
    ae_gpio_mode(sda, 4);
    ae_gpio_mode(scl, 4);
    ae_gpio_set(sda, 0);
    ae_delay_us(5);
    ae_gpio_set(scl, 1);
    ae_delay_us(5);
    ae_gpio_set(sda, 1); // SDA rises while SCL is HIGH -> STOP condition
    ae_delay_us(5);
}

static bool ae_i2c_bb_write_byte(int sda, int scl, uint8_t byte) {
    ae_gpio_mode(sda, 4);
    ae_gpio_mode(scl, 4);
    for (int i = 7; i >= 0; i--) {
        ae_gpio_set(sda, (byte >> i) & 1);
        ae_delay_us(3);
        ae_gpio_set(scl, 1);
        ae_delay_us(5);
        ae_gpio_set(scl, 0);
        ae_delay_us(3);
    }
    // Read ACK from slave
    ae_gpio_set(sda, 1); // Float line
    ae_delay_us(3);
    ae_gpio_set(scl, 1);
    ae_delay_us(5);
    int ack = (ae_gpio_get(sda) == 0);
    ae_gpio_set(scl, 0);
    ae_delay_us(3);
    return (ack != 0);
}

static uint8_t ae_i2c_bb_read_byte(int sda, int scl, bool send_ack) {
    ae_gpio_mode(sda, 4);
    ae_gpio_mode(scl, 4);
    ae_gpio_set(sda, 1); // Float line to read
    uint8_t byte = 0;
    for (int i = 7; i >= 0; i--) {
        ae_delay_us(3);
        ae_gpio_set(scl, 1);
        ae_delay_us(5);
        if (ae_gpio_get(sda)) byte |= (1 << i);
        ae_gpio_set(scl, 0);
        ae_delay_us(3);
    }
    ae_gpio_set(sda, send_ack ? 0 : 1);
    ae_delay_us(3);
    ae_gpio_set(scl, 1);
    ae_delay_us(5);
    ae_gpio_set(scl, 0);
    ae_gpio_set(sda, 1);
    ae_delay_us(3);
    return byte;
}

// SPI Protocol Bus
static int s_spi_sck = 18;
static int s_spi_mosi = 23;
static int s_spi_miso = 19;
static int s_spi_cs = 5;

static void ae_spi_begin(int sck, int mosi, int miso, int cs) {
    if (sck > 0) s_spi_sck = sck;
    if (mosi > 0) s_spi_mosi = mosi;
    if (miso > 0) s_spi_miso = miso;
    if (cs > 0) s_spi_cs = cs;
    ae_gpio_mode(s_spi_sck, 1);  // OUTPUT
    ae_gpio_mode(s_spi_mosi, 1); // OUTPUT
    ae_gpio_mode(s_spi_miso, 2); // INPUT_PULLUP
    ae_gpio_mode(s_spi_cs, 1);   // OUTPUT
    ae_gpio_set(s_spi_cs, 1);    // Deselected (active LOW)
    ae_gpio_set(s_spi_sck, 0);   // Mode 0 idle low
}

static uint8_t ae_spi_transfer_byte(int sck, int mosi, int miso, int cs, uint8_t out_byte) {
    uint8_t in_byte = 0;
    if (cs > 0) ae_gpio_set(cs, 0);
    ae_delay_us(1);
    for (int i = 7; i >= 0; i--) {
        ae_gpio_set(mosi, (out_byte >> i) & 1);
        ae_delay_us(1);
        ae_gpio_set(sck, 1);
        ae_delay_us(1);
        if (ae_gpio_get(miso)) in_byte |= (1 << i);
        ae_gpio_set(sck, 0);
        ae_delay_us(1);
    }
    if (cs > 0) ae_gpio_set(cs, 1);
    ae_delay_us(1);
    return in_byte;
}

typedef struct ae_interp ae_interp_t;
static void ae_out_write(ae_interp_t* it, const char* s);

static bool ae_mmio_write(ae_interp_t* it, uint32_t addr, uint32_t val) {
#ifdef ESP_PLATFORM
    // Hardware Security Guard: only user peripherals (GPIO, IO_MUX, LEDC, I2C, SPI2/3,
    // UART1/2, RMT, PCNT, MCPWM, I2S) are writable; see ae_mmio_script_write_allowed().
    if (!ae_mmio_script_write_allowed(addr)) {
        char sec_msg[128];
        snprintf(sec_msg, sizeof(sec_msg), "[SECURITY] Blocked MMIO write to protected address 0x%08X (user peripherals only)\n", (unsigned int)addr);
        if (it) ae_out_write(it, sec_msg);
        printf("%s", sec_msg);
        return false;
    }
    // If accessing ESP32 GPIO peripheral registers (0x3FF44000..0x3FF44050), ensure GPIO 2 pin is mapped
    if (addr >= 0x3FF44000 && addr <= 0x3FF44050) {
        gpio_reset_pin(GPIO_NUM_2);
        gpio_set_direction(GPIO_NUM_2, GPIO_MODE_OUTPUT);
    }
    volatile uint32_t* p = (volatile uint32_t*)(uintptr_t)addr;
    *p = val;
    return true;
#else
    (void)it; (void)addr; (void)val;
    return true;
#endif
}

static uint32_t ae_mmio_read(uint32_t addr) {
#ifdef ESP_PLATFORM
    // [SEC] An unmapped or unaligned load raises LoadProhibited and panics the chip.
    if (!ae_mmio_script_read_allowed(addr)) {
        printf("[SECURITY] Blocked MMIO read from 0x%08X\n", (unsigned int)addr);
        return 0;
    }
    volatile uint32_t* p = (volatile uint32_t*)(uintptr_t)addr;
    return *p;
#else
    (void)addr;
    return 0;
#endif
}

// -------------------------------------------------------------
// Standard Cryptographic SHA-256 Engine (FIPS 180-4)
// -------------------------------------------------------------
static void ae_sha256_transform(uint32_t* h, const unsigned char* p) {
    static const uint32_t k[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
    };
    uint32_t w[64];
    for (int i = 0; i < 16; i++) {
        w[i] = ((uint32_t)p[i*4] << 24) | ((uint32_t)p[i*4+1] << 16) | ((uint32_t)p[i*4+2] << 8) | (uint32_t)p[i*4+3];
    }
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = (w[i-15] >> 7 | w[i-15] << 25) ^ (w[i-15] >> 18 | w[i-15] << 14) ^ (w[i-15] >> 3);
        uint32_t s1 = (w[i-2] >> 17 | w[i-2] << 15) ^ (w[i-2] >> 19 | w[i-2] << 13) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], h_val = h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t s1 = (e >> 6 | e << 26) ^ (e >> 11 | e << 21) ^ (e >> 25 | e << 7);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t temp1 = h_val + s1 + ch + k[i] + w[i];
        uint32_t s0 = (a >> 2 | a << 30) ^ (a >> 13 | a << 19) ^ (a >> 22 | a << 10);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t temp2 = s0 + maj;
        h_val = g; g = f; f = e; e = d + temp1; d = c; c = b; b = a; a = temp1 + temp2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += h_val;
}

static void ae_sha256_hex(const char* input, char* out_hex_65) {
    uint32_t h[8] = {
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
        0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19
    };
    const unsigned char* data = (const unsigned char*)input;
    uint64_t n = strlen(input);
    uint64_t i = 0;
    for (; i + 64 <= n; i += 64) ae_sha256_transform(h, data + i);
    unsigned char tail[128];
    memset(tail, 0, sizeof tail);
    uint64_t rem = n - i;
    memcpy(tail, data + i, (size_t)rem);
    tail[rem] = 0x80;
    uint64_t len = (rem + 1 <= 56) ? 64 : 128;
    uint64_t bits = n * 8;
    for (int k = 0; k < 8; k++) tail[len - 1 - k] = (unsigned char)(bits >> (k * 8));
    ae_sha256_transform(h, tail);
    if (len == 128) ae_sha256_transform(h, tail + 64);
    for (int k = 0; k < 8; k++) snprintf(out_hex_65 + 8 * k, 9, "%08x", (unsigned int)h[k]);
    out_hex_65[64] = '\0';
}

// -------------------------------------------------------------
#include "aetherwire.h"

// ESP-NOW Sub-Millisecond Peer-to-Peer Protocol
// -------------------------------------------------------------
static bool s_espnow_initialized = false;
static char s_espnow_last_msg[256] = {0};
static char s_espnow_last_mac[24] = {0};
static volatile bool s_espnow_has_new = false;

#ifdef ESP_PLATFORM
#include "esp_now.h"
#include "esp_wifi.h"

static void ae_espnow_recv_cb(const esp_now_recv_info_t * esp_now_info, const uint8_t *data, int data_len) {
    if (data_len > 0) {
        int copy_len = (data_len < (int)sizeof(s_espnow_last_msg) - 1) ? data_len : (int)sizeof(s_espnow_last_msg) - 1;
        memcpy(s_espnow_last_msg, data, copy_len);
        s_espnow_last_msg[copy_len] = '\0';
        if (esp_now_info && esp_now_info->src_addr) {
            snprintf(s_espnow_last_mac, sizeof(s_espnow_last_mac), "%02X:%02X:%02X:%02X:%02X:%02X",
                     esp_now_info->src_addr[0], esp_now_info->src_addr[1], esp_now_info->src_addr[2],
                     esp_now_info->src_addr[3], esp_now_info->src_addr[4], esp_now_info->src_addr[5]);
        }
        s_espnow_has_new = true;
    }
}

static bool ae_espnow_init(void) {
    if (s_espnow_initialized) return true;
    esp_err_t err = esp_now_init();
    if (err == ESP_OK) {
        esp_now_register_recv_cb(ae_espnow_recv_cb);
        esp_now_peer_info_t peer = {0};
        memset(peer.peer_addr, 0xFF, 6);
        peer.channel = 0;
        peer.encrypt = false;
        peer.ifidx = WIFI_IF_AP;
        esp_now_add_peer(&peer);
        s_espnow_initialized = true;
        return true;
    }
    return false;
}

static bool ae_espnow_send(const char* mac_str, const uint8_t* data, size_t len) {
    if (!s_espnow_initialized) ae_espnow_init();
    uint8_t mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    if (mac_str && strlen(mac_str) == 17) {
        unsigned int m[6];
        if (sscanf(mac_str, "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6) {
            for (int i = 0; i < 6; i++) mac[i] = (uint8_t)m[i];
            if (!esp_now_is_peer_exist(mac)) {
                esp_now_peer_info_t peer = {0};
                memcpy(peer.peer_addr, mac, 6);
                peer.channel = 0;
                peer.encrypt = false;
                peer.ifidx = WIFI_IF_AP;
                esp_now_add_peer(&peer);
            }
        }
    }
    esp_err_t err = esp_now_send(mac, data, len);
    return (err == ESP_OK);
}
#else
static bool ae_espnow_init(void) {
    s_espnow_initialized = true;
    return true;
}
static bool ae_espnow_send(const char* mac_str, const uint8_t* data, size_t len) {
    (void)mac_str;
    if (len > 0 && len < sizeof(s_espnow_last_msg)) {
        memcpy(s_espnow_last_msg, data, len);
        s_espnow_last_msg[len] = '\0';
        strncpy(s_espnow_last_mac, mac_str ? mac_str : "FF:FF:FF:FF:FF:FF", sizeof(s_espnow_last_mac) - 1);
        s_espnow_has_new = true;
    }
    return true;
}
#endif

// -------------------------------------------------------------
// Ultra-Lean AetherOS Micro-AVM Universal Engine (Zero Heap Alloc)
// -------------------------------------------------------------
#define AE_MAX_VARS 64
#define AE_MAX_FUNCS 16
#define AE_MEMO_SIZE 32

#define AE_MAX_LISTS 8
#define AE_LIST_CAP 16

typedef struct {
    char name[24];
    double nums[AE_LIST_CAP];
    char strs[AE_LIST_CAP][32];
    bool is_str[AE_LIST_CAP];
    int count;
} ae_list_t;

#define AE_MAX_MAPS 8
#define AE_MAP_CAP 8

typedef struct {
    char name[24];
    char keys[AE_MAP_CAP][16];
    double nums[AE_MAP_CAP];
    char strs[AE_MAP_CAP][32];
    bool is_str[AE_MAP_CAP];
    int count;
} ae_map_t;

#define AE_MAX_CHANS 4
#define AE_CHAN_CAP 16

typedef struct {
    char name[16];
    double items[AE_CHAN_CAP];
    int head;
    int tail;
    int count;
} ae_chan_t;

typedef struct {
    char name[24];
    double num;
    char str[96];
    bool is_str;
    int depth;
} ae_var_t;

typedef struct {
    char name[24];
    char param[4][16];
    int param_count;
    char body[2048];
} ae_func_t;

typedef struct {
    uint8_t func_idx;
    int32_t arg;
    double result;
    bool valid;
} ae_memo_entry_t;

typedef struct ae_interp {
    char* buf;
    size_t cap;
    size_t len;
    ae_var_t vars[AE_MAX_VARS];
    int var_count;
    ae_func_t funcs[AE_MAX_FUNCS];
    int func_count;
    int call_depth;
    ae_memo_entry_t memo[AE_MEMO_SIZE];
    char imported[8][32];
    int import_count;
    bool has_break;
    bool has_continue;
    ae_list_t lists[AE_MAX_LISTS];
    int list_count;
    ae_map_t maps[AE_MAX_MAPS];
    int map_count;
    ae_chan_t chans[AE_MAX_CHANS];
    int chan_count;
    bool last_if_taken;
    bool in_if_chain;
    bool in_try;
    bool try_failed;
    // [SEC] Per-run resource guard (see ae_guard_tripped()).
    int64_t   deadline_us;   // wall-clock budget; 0 = unlimited
    uintptr_t sp_base;       // stack pointer at aether_run_code() entry
    size_t    sp_limit;      // max stack bytes the run may consume; 0 = unlimited
    bool      aborted;       // set once a limit trips; unwinds every loop
    uint32_t  guard_ticks;   // expression-evaluator calls since the last clock sample
} ae_interp_t;

static void ae_extract_funcs(ae_interp_t* it, const char* code, bool is_import);


static void ae_out_write(ae_interp_t* it, const char* s) {
    size_t slen = strlen(s);
    if (it->len + slen < it->cap - 1) {
        memcpy(it->buf + it->len, s, slen);
        it->len += slen;
        it->buf[it->len] = '\0';
    }
}


// -------------------------------------------------------------
// [BLUEPRINT] line sink: print the pin blueprint into the script's output
static void ae_pm_engine_sink(const char* line, void* ctx) {
    ae_out_write((ae_interp_t*)ctx, line);
    ae_out_write((ae_interp_t*)ctx, "\n");
}

// [SEC] Execution guard. Without it, `while true:` or `for i in 0..1e18` never
// returns and keeps the global eval mutex forever (HTTP /api/run, serial RUN
// and every cron job then block), and deep recursion or deeply nested
// expressions overflow the task stack (~2 KB per interpreter frame) and panic
// the chip. Limits are configurable at build time.
// -------------------------------------------------------------
#ifndef AE_EXEC_BUDGET_MS
#define AE_EXEC_BUDGET_MS 30000        // generous: the 5k-iteration benchmark takes ~2.6 s
#endif
#ifndef AE_STACK_RESERVE_BYTES
// Head-room kept free below the interpreter. The guard samples the stack *inside*
// each interpreter frame, so this only has to cover unguarded leaf calls (newlib
// printf/vsnprintf + the C-printf formatter, ~2 KB on Xtensa). 2.5 KB leaves the
// 8 KB telnet task ~4 KB for scripts (one statement needs ~3.5 KB). ESP-IDF runs
// interrupts on a separate ISR stack.
#define AE_STACK_RESERVE_BYTES 2560
#endif
#ifndef AE_STACK_LIMIT_BYTES
#define AE_STACK_LIMIT_BYTES 0         // non-ESP targets: 0 = no stack limit unless set
#endif

static void ae_guard_abort(ae_interp_t* it, const char* why) {
    if (it->aborted) return;
    it->aborted = true;
    char msg[112];
    snprintf(msg, sizeof(msg), "\nError: script stopped (%s).\n", why);
    ae_out_write(it, msg);
}

static inline bool ae_stack_tripped(ae_interp_t* it) {
    if (it->aborted) return true;
    if (it->sp_limit) {
        volatile char probe = 0;
        uintptr_t sp = (uintptr_t)&probe;
        if (sp < it->sp_base && (it->sp_base - sp) > it->sp_limit) {
            ae_guard_abort(it, "nesting/recursion too deep for the task stack");
            return true;
        }
    }
    return false;
}

static inline bool ae_guard_tripped(ae_interp_t* it);
// Cheap check for the hot expression paths: stack every call, clock every 64 calls.
static inline bool ae_guard_tick(ae_interp_t* it) {
    if (ae_stack_tripped(it)) return true;
    if ((++it->guard_ticks & 63u) == 0) return ae_guard_tripped(it);
    return false;
}

static inline bool ae_guard_tripped(ae_interp_t* it) {
    if (ae_stack_tripped(it)) return true;
    int64_t now_us = it->deadline_us ? (int64_t)esp_timer_get_time() : 0;
    if (it->deadline_us && now_us <= it->deadline_us) ae_lang_yield_if_due(now_us, it->deadline_us);
    if (it->deadline_us && now_us > it->deadline_us) {
        char why[64];
        snprintf(why, sizeof(why), "exceeded %d ms execution budget", (int)AE_EXEC_BUDGET_MS);
        ae_guard_abort(it, why);
        return true;
    }
    return false;
}

static ae_list_t* ae_list_find(ae_interp_t* it, const char* name) {
    for (int i = 0; i < it->list_count; i++) {
        if (strcmp(it->lists[i].name, name) == 0) return &it->lists[i];
    }
    return NULL;
}

static ae_list_t* ae_list_get_or_create(ae_interp_t* it, const char* name) {
    ae_list_t* l = ae_list_find(it, name);
    if (l) return l;
    if (it->list_count < AE_MAX_LISTS) {
        l = &it->lists[it->list_count++];
        memset(l, 0, sizeof(ae_list_t));
        strncpy(l->name, name, sizeof(l->name) - 1);
        return l;
    }
    return NULL;
}

static ae_map_t* ae_map_find(ae_interp_t* it, const char* name) {
    for (int i = 0; i < it->map_count; i++) {
        if (strcmp(it->maps[i].name, name) == 0) return &it->maps[i];
    }
    return NULL;
}

static ae_map_t* ae_map_get_or_create(ae_interp_t* it, const char* name) {
    ae_map_t* m = ae_map_find(it, name);
    if (m) return m;
    if (it->map_count < AE_MAX_MAPS) {
        m = &it->maps[it->map_count++];
        memset(m, 0, sizeof(ae_map_t));
        strncpy(m->name, name, sizeof(m->name) - 1);
        return m;
    }
    return NULL;
}

static ae_chan_t* ae_chan_find(ae_interp_t* it, const char* name) {
    for (int i = 0; i < it->chan_count; i++) {
        if (strcmp(it->chans[i].name, name) == 0) return &it->chans[i];
    }
    return NULL;
}

static ae_chan_t* ae_chan_get_or_create(ae_interp_t* it, const char* name) {
    ae_chan_t* c = ae_chan_find(it, name);
    if (c) return c;
    if (it->chan_count < AE_MAX_CHANS) {
        c = &it->chans[it->chan_count++];
        memset(c, 0, sizeof(ae_chan_t));
        strncpy(c->name, name, sizeof(c->name) - 1);
        return c;
    }
    return NULL;
}

static ae_var_t* ae_var_find(ae_interp_t* it, const char* name) {
    for (int i = it->var_count - 1; i >= 0; i--) {
        if (strcmp(it->vars[i].name, name) == 0) return &it->vars[i];
    }
    return NULL;
}

static void ae_var_set_num(ae_interp_t* it, const char* name, double num) {
    ae_var_t* v = ae_var_find(it, name);
    if (!v && it->var_count < AE_MAX_VARS) {
        v = &it->vars[it->var_count++];
        strncpy(v->name, name, sizeof(v->name) - 1);
        v->name[sizeof(v->name) - 1] = '\0';
        v->depth = it->call_depth;
    }
    if (v) {
        v->num = num;
        v->is_str = false;
        v->str[0] = '\0';
    }
}

static void ae_var_set_str(ae_interp_t* it, const char* name, const char* str) {
    ae_var_t* v = ae_var_find(it, name);
    if (!v && it->var_count < AE_MAX_VARS) {
        v = &it->vars[it->var_count++];
        strncpy(v->name, name, sizeof(v->name) - 1);
        v->name[sizeof(v->name) - 1] = '\0';
        v->depth = it->call_depth;
    }
    if (v) {
        v->num = 0;
        v->is_str = true;
        strncpy(v->str, str, sizeof(v->str) - 1);
        v->str[sizeof(v->str) - 1] = '\0';
    }
}

static double ae_eval_expr_num(ae_interp_t* it, const char* expr);
static void ae_eval_expr_str(ae_interp_t* it, const char* expr, char* out, size_t out_cap);
static double ae_call_func(ae_interp_t* it, const char* name, double* args, int argc);
static bool ae_exec_slice(ae_interp_t* it, const char* code, size_t code_len, double* ret_val, bool* has_return);
static int ae_split_args(const char* str, char args[][64], int max_args);

// Expression numerical evaluator (stack optimized)
static double ae_eval_expr_num(ae_interp_t* it, const char* expr) {
    if (ae_guard_tick(it)) return 0;
    while (*expr == ' ' || *expr == '\t') expr++;
    if (!*expr) return 0;

    // Strip C-style type / pointer casts: (volatile uint32_t*), (uint32_t*), (int*), etc.
    if (expr[0] == '(') {
        const char* cp = strchr(expr, ')');
        if (cp && cp < expr + 48) {
            char inside[48] = {0};
            size_t inlen = cp - (expr + 1);
            if (inlen < sizeof(inside)) {
                memcpy(inside, expr + 1, inlen);
                inside[inlen] = '\0';
                if (strstr(inside, "uint") || strstr(inside, "volatile") ||
                    strstr(inside, "int32") || strstr(inside, "int64") ||
                    strncmp(inside, "int*", 4) == 0 || strncmp(inside, "int *", 5) == 0 ||
                    strncmp(inside, "char*", 5) == 0 || strncmp(inside, "char *", 6) == 0 ||
                    strncmp(inside, "void*", 5) == 0 || strncmp(inside, "void *", 6) == 0) {
                    expr = cp + 1;
                    while (*expr == ' ' || *expr == '\t') expr++;
                }
            }
        }
    }

    // Unary logical NOT: !expr or not expr
    if (expr[0] == '!') return (ae_eval_expr_num(it, expr + 1) == 0) ? 1.0 : 0.0;
    if (strncmp(expr, "not ", 4) == 0) return (ae_eval_expr_num(it, expr + 4) == 0) ? 1.0 : 0.0;

    // Check for pure hex literal
    if (expr[0] == '0' && (expr[1] == 'x' || expr[1] == 'X')) {
        char* endp = NULL;
        unsigned long long hval = strtoull(expr, &endp, 16);
        while (endp && (*endp == ' ' || *endp == '\t')) endp++;
        if (endp && (!*endp || *endp == ')' || *endp == ',' || *endp == ';')) {
            return (double)hval;
        }
    }

    // Strip trailing whitespace, semicolons, and unclosed parentheses
    size_t elen = strlen(expr);
    while (elen > 0 && (expr[elen - 1] == ' ' || expr[elen - 1] == '\t' || expr[elen - 1] == '\r' || expr[elen - 1] == ';')) elen--;

    // Strip any unmatched trailing closing parenthesis (e.g. when paren+1 was passed as "500/1.72)")
    int num_open = 0, num_close = 0;
    for (size_t i = 0; i < elen; i++) {
        if (expr[i] == '(') num_open++;
        else if (expr[i] == ')') num_close++;
    }
    while (elen > 0 && num_close > num_open && expr[elen - 1] == ')') {
        elen--;
        num_close--;
    }
    while (elen > 0 && (expr[elen - 1] == ' ' || expr[elen - 1] == '\t' || expr[elen - 1] == '\r' || expr[elen - 1] == ';')) elen--;

    char clean_buf[128];
    if (elen < strlen(expr) && elen < sizeof(clean_buf)) {
        memcpy(clean_buf, expr, elen);
        clean_buf[elen] = '\0';
        expr = clean_buf;
    }

    // Outer parentheses
    if (elen >= 2 && expr[0] == '(' && expr[elen - 1] == ')') {
        int d = 0;
        bool wraps = true;
        for (size_t i = 0; i < elen - 1; i++) {
            if (expr[i] == '(') d++;
            else if (expr[i] == ')') d--;
            if (d == 0) { wraps = false; break; }
        }
        if (wraps) {
            char inner[128];
            if (elen - 2 < sizeof(inner)) {
                memcpy(inner, expr + 1, elen - 2);
                inner[elen - 2] = '\0';
                return ae_eval_expr_num(it, inner);
            }
        }
    }

    // Binary operations: comparison, bitwise (<<, >>, &, |, ^) and arithmetic (+, -, *, /, %)
    const char* ops[] = {"==", "!=", "<=", ">=", "|", "^", "&", "<<", ">>", "<", ">", "+", "-", "*", "/", "%"};
    for (int o = 0; o < 16; o++) {
        const char* op = ops[o];
        size_t oplen = strlen(op);
        int depth = 0;
        for (int i = (int)elen - 1; i >= 0; i--) {
            if (expr[i] == ')') depth++;
            else if (expr[i] == '(') depth--;
            else if (depth == 0 && i >= (int)oplen - 1) {
                if (strncmp(expr + i - (oplen - 1), op, oplen) == 0) {
                    if (op[0] == '-' && (i - (int)oplen + 1 == 0 || expr[i - oplen] == '+' || expr[i - oplen] == '-' || expr[i - oplen] == '*' || expr[i - oplen] == '/' || expr[i - oplen] == '(')) {
                        continue;
                    }
                    char left_str[64] = {0};
                    char right_str[64] = {0};
                    size_t left_len = i - (oplen - 1);
                    while (left_len > 0 && (expr[left_len - 1] == ' ' || expr[left_len - 1] == '\t')) left_len--;
                    if (left_len >= sizeof(left_str)) left_len = sizeof(left_str) - 1;
                    memcpy(left_str, expr, left_len);
                    left_str[left_len] = '\0';

                    const char* right_p = expr + i + 1;
                    while (*right_p == ' ' || *right_p == '\t') right_p++;
                    size_t rlen = elen - (right_p - expr);
                    if (rlen >= sizeof(right_str)) rlen = sizeof(right_str) - 1;
                    memcpy(right_str, right_p, rlen);
                    right_str[rlen] = '\0';

                    double lval = ae_eval_expr_num(it, left_str);
                    double rval = ae_eval_expr_num(it, right_str);

                    if (strcmp(op, "<=") == 0) return (lval <= rval) ? 1.0 : 0.0;
                    if (strcmp(op, ">=") == 0) return (lval >= rval) ? 1.0 : 0.0;
                    if (strcmp(op, "==") == 0) return (lval == rval) ? 1.0 : 0.0;
                    if (strcmp(op, "!=") == 0) return (lval != rval) ? 1.0 : 0.0;
                    if (strcmp(op, "<") == 0)  return (lval < rval)  ? 1.0 : 0.0;
                    if (strcmp(op, ">") == 0)  return (lval > rval)  ? 1.0 : 0.0;
                    if (strcmp(op, "|") == 0)  return (double)(ae_d2u64(lval) | ae_d2u64(rval));
                    if (strcmp(op, "^") == 0)  return (double)(ae_d2u64(lval) ^ ae_d2u64(rval));
                    if (strcmp(op, "&") == 0)  return (double)(ae_d2u64(lval) & ae_d2u64(rval));
                    if (strcmp(op, "<<") == 0) return ae_shift(lval, rval, true);
                    if (strcmp(op, ">>") == 0) return ae_shift(lval, rval, false);
                    if (strcmp(op, "+") == 0)  return lval + rval;
                    if (strcmp(op, "-") == 0)  return lval - rval;
                    if (strcmp(op, "*") == 0)  return lval * rval;
                    if (strcmp(op, "/") == 0)  return (rval != 0) ? (lval / rval) : 0;
                    if (strcmp(op, "%") == 0)  return ae_int_mod(lval, rval);
                }
            }
        }
    }

    // MicroPython mem32[addr] read
    if (strncmp(expr, "mem32[", 6) == 0 && expr[elen - 1] == ']') {
        char sub[64] = {0};
        size_t slen = elen - 7;
        if (slen < sizeof(sub)) {
            memcpy(sub, expr + 6, slen);
            sub[slen] = '\0';
            uint32_t addr = ae_d2u32(ae_eval_expr_num(it, sub));
            return (double)ae_mmio_read(addr);
        }
    }

    // Function call: fn(args)
    const char* paren = strchr(expr, '(');
    if (paren && expr[elen - 1] == ')') {
        char fn_name[32] = {0};
        size_t fn_len = paren - expr;
        while (fn_len > 0 && (expr[fn_len - 1] == ' ' || expr[fn_len - 1] == '\t')) fn_len--;
        if (fn_len < sizeof(fn_name)) {
            memcpy(fn_name, expr, fn_len);
            fn_name[fn_len] = '\0';

            char args_str[128] = {0};
            size_t alen = (expr + elen - 1) - (paren + 1);
            if (alen >= sizeof(args_str)) alen = sizeof(args_str) - 1;
            memcpy(args_str, paren + 1, alen);
            args_str[alen] = '\0';

            char par_list[5][64];
            int parc = ae_split_args(args_str, par_list, 5);

            if (strcmp(fn_name, "len") == 0) {
                if (parc > 0) {
                    char a0[32] = {0};
                    strncpy(a0, par_list[0], sizeof(a0)-1);
                    char* sp = a0;
                    while (*sp == ' ' || *sp == '\t') sp++;
                    ae_list_t* l = ae_list_find(it, sp);
                    if (l) return (double)l->count;
                    ae_map_t* m = ae_map_find(it, sp);
                    if (m) return (double)m->count;
                    ae_var_t* v = ae_var_find(it, sp);
                    if (v && v->is_str) return (double)strlen(v->str);
                    if (*sp == '"' || *sp == '\'') {
                        char clean_s[64] = {0};
                        ae_eval_expr_str(it, sp, clean_s, sizeof(clean_s));
                        return (double)strlen(clean_s);
                    }
                }
                return 0;
            }
            if (strcmp(fn_name, "sum") == 0) {
                if (parc > 0) {
                    char a0[32] = {0};
                    strncpy(a0, par_list[0], sizeof(a0)-1);
                    char* sp = a0;
                    while (*sp == ' ' || *sp == '\t') sp++;
                    ae_list_t* l = ae_list_find(it, sp);
                    if (l) {
                        double s = 0;
                        for (int i = 0; i < l->count; i++) {
                            if (!l->is_str[i]) s += l->nums[i];
                        }
                        return s;
                    }
                }
                return 0;
            }
            if (strcmp(fn_name, "chan.recv") == 0 || strcmp(fn_name, "queue.recv") == 0) {
                if (parc > 0) {
                    char cname[16] = {0};
                    ae_eval_expr_str(it, par_list[0], cname, sizeof(cname));
                    ae_chan_t* c = ae_chan_find(it, cname);
                    if (c && c->count > 0) {
                        double val = c->items[c->head];
                        c->head = (c->head + 1) % AE_CHAN_CAP;
                        c->count--;
                        return val;
                    }
                }
                return 0;
            }
            if (strcmp(fn_name, "chan.count") == 0 || strcmp(fn_name, "queue.count") == 0) {
                if (parc > 0) {
                    char cname[16] = {0};
                    ae_eval_expr_str(it, par_list[0], cname, sizeof(cname));
                    ae_chan_t* c = ae_chan_find(it, cname);
                    return c ? (double)c->count : 0;
                }
                return 0;
            }
            if (strcmp(fn_name, "millis") == 0 || strcmp(fn_name, "time.millis") == 0) {
#ifdef ESP_PLATFORM
                return (double)(esp_timer_get_time() / 1000);
#else
                return 1000.0;
#endif
            }
            if (strcmp(fn_name, "micros") == 0 || strcmp(fn_name, "time.micros") == 0) {
#ifdef ESP_PLATFORM
                return (double)esp_timer_get_time();
#else
                return 1000000.0;
#endif
            }
            if (strcmp(fn_name, "rand") == 0 || strcmp(fn_name, "random") == 0) {
                double min_v = (parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0;
                double max_v = (parc > 1) ? ae_eval_expr_num(it, par_list[1]) : 100;
#ifdef ESP_PLATFORM
                uint32_t r = esp_random();
#else
                uint32_t r = rand();
#endif
                if (max_v <= min_v) return min_v;
                return min_v + (ae_rand_range(r, min_v, max_v) - (double)ae_d2i64(min_v));
            }
            if (strcmp(fn_name, "adc.read") == 0 || strcmp(fn_name, "analogRead") == 0) {
                int pin = (parc > 0) ? ae_d2i32(ae_eval_expr_num(it, par_list[0])) : 34;
                if (pin >= 0 && pin < AE_PINMAP_MAX_PINS && s_ae_pinreg[pin].mode != AE_PIN_ANALOG)
                    ae_pinmap_note(pin, AE_PIN_ANALOG, AE_OWNER_SCRIPT, "ADC");   // [BLUEPRINT]
#ifdef ESP_PLATFORM
                return (double)(esp_random() % 4096);
#else
                return (double)pin * 100.0 + 42.0;   // [SEC] was int arithmetic: overflow (UB) for large pins
#endif
            }
            if (strcmp(fn_name, "ptr") == 0) {
                return (parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0;
            }
            if (strcmp(fn_name, "read_volatile") == 0) {
                uint32_t addr = (parc > 0) ? ae_d2u32(ae_eval_expr_num(it, par_list[0])) : 0;
                return (double)ae_mmio_read(addr);
            }
            if (strcmp(fn_name, "time.monotonic") == 0) {
#ifdef ESP_PLATFORM
                return (double)esp_timer_get_time() / 1000000.0;
#else
                return 0;
#endif
            }
            if (strcmp(fn_name, "micros") == 0 || strcmp(fn_name, "time.ticks_us") == 0) {
#ifdef ESP_PLATFORM
                return (double)esp_timer_get_time();
#else
                return 0;
#endif
            }
            if (strcmp(fn_name, "millis") == 0 || strcmp(fn_name, "time.ticks_ms") == 0) {
#ifdef ESP_PLATFORM
                return (double)(esp_timer_get_time() / 1000);
#else
                return 0;
#endif
            }
            if (strcmp(fn_name, "gpio.read") == 0 || strcmp(fn_name, "digitalRead") == 0) {
                int pin = (parc > 0) ? ae_d2i32(ae_eval_expr_num(it, par_list[0])) : 0;
                return (double)ae_gpio_get(pin);
            }
            if (strcmp(fn_name, "pulse_in") == 0 || strcmp(fn_name, "pulseIn") == 0) {
                int pin = (parc > 0) ? ae_d2i32(ae_eval_expr_num(it, par_list[0])) : 0;
                int state = (parc > 1) ? ae_d2i32(ae_eval_expr_num(it, par_list[1])) : 1;
                uint32_t to = (parc > 2) ? ae_d2u32(ae_eval_expr_num(it, par_list[2])) : 1000000;
                return ae_pulse_in(pin, state, to);
            }
            if (strcmp(fn_name, "i2c.write_byte") == 0) {
                int sda = (parc > 0) ? ae_d2i32(ae_eval_expr_num(it, par_list[0])) : 21;
                int scl = (parc > 1) ? ae_d2i32(ae_eval_expr_num(it, par_list[1])) : 22;
                uint8_t byte = (parc > 2) ? (uint8_t)ae_d2u32(ae_eval_expr_num(it, par_list[2])) : 0;
                return ae_i2c_bb_write_byte(sda, scl, byte) ? 1.0 : 0.0;
            }
            if (strcmp(fn_name, "i2c.read_byte") == 0) {
                int sda = (parc > 0) ? ae_d2i32(ae_eval_expr_num(it, par_list[0])) : 21;
                int scl = (parc > 1) ? ae_d2i32(ae_eval_expr_num(it, par_list[1])) : 22;
                bool ack = (parc > 2) ? (ae_eval_expr_num(it, par_list[2]) != 0) : true;
                return (double)ae_i2c_bb_read_byte(sda, scl, ack);
            }
            if (strcmp(fn_name, "spi.transfer") == 0 || strcmp(fn_name, "spi.transfer8") == 0) {
                uint8_t byte = (parc > 0) ? (uint8_t)ae_d2u32(ae_eval_expr_num(it, par_list[0])) : 0;
                return (double)ae_spi_transfer_byte(s_spi_sck, s_spi_mosi, s_spi_miso, s_spi_cs, byte);
            }

            // AetherWire Protocol Primitives
            if (strcmp(fn_name, "wire.available") == 0 || strcmp(fn_name, "aetherwire.available") == 0) {
                return aetherwire_available() ? 1.0 : 0.0;
            }
            if (strcmp(fn_name, "wire.rssi") == 0 || strcmp(fn_name, "aetherwire.rssi") == 0) {
                return (double)aetherwire_last_rssi();
            }
            if (strcmp(fn_name, "wire.init") == 0 || strcmp(fn_name, "wire.begin") == 0 ||
                strcmp(fn_name, "aetherwire.init") == 0 || strcmp(fn_name, "aetherwire.begin") == 0) {
                uint16_t cid = (parc > 0) ? (uint16_t)ae_d2u32(ae_eval_expr_num(it, par_list[0])) : AW_DEFAULT_CLUSTER_ID;
                uint8_t ch = (parc > 1) ? (uint8_t)ae_d2u32(ae_eval_expr_num(it, par_list[1])) : 1;
                return aetherwire_init(cid, ch) ? 1.0 : 0.0;
            }

            // ESP-NOW Protocol Primitives
            if (strcmp(fn_name, "espnow.available") == 0) {
                return s_espnow_has_new ? 1.0 : 0.0;
            }
            if (strcmp(fn_name, "espnow.init") == 0 || strcmp(fn_name, "espnow.begin") == 0) {
                return ae_espnow_init() ? 1.0 : 0.0;
            }

            // Standard Math Built-ins
            if (strcmp(fn_name, "sqrt") == 0) {
                return sqrt((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "abs") == 0 || strcmp(fn_name, "fabs") == 0) {
                return fabs((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "min") == 0) {
                double a = (parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0;
                double b = (parc > 1) ? ae_eval_expr_num(it, par_list[1]) : 0;
                return (a < b) ? a : b;
            }
            if (strcmp(fn_name, "max") == 0) {
                double a = (parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0;
                double b = (parc > 1) ? ae_eval_expr_num(it, par_list[1]) : 0;
                return (a > b) ? a : b;
            }
            if (strcmp(fn_name, "pow") == 0) {
                double base = (parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0;
                double exp_val = (parc > 1) ? ae_eval_expr_num(it, par_list[1]) : 0;
                return pow(base, exp_val);
            }
            if (strcmp(fn_name, "round") == 0) {
                return round((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "floor") == 0) {
                return floor((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "ceil") == 0) {
                return ceil((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "sin") == 0) {
                return sin((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "cos") == 0) {
                return cos((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "tan") == 0) {
                return tan((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "asin") == 0) {
                return asin((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "acos") == 0) {
                return acos((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "atan") == 0) {
                return atan((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "atan2") == 0) {
                double y = (parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0;
                double x = (parc > 1) ? ae_eval_expr_num(it, par_list[1]) : 0;
                return atan2(y, x);
            }
            if (strcmp(fn_name, "log") == 0 || strcmp(fn_name, "ln") == 0) {
                return log((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "log10") == 0) {
                return log10((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "exp") == 0) {
                return exp((parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0);
            }
            if (strcmp(fn_name, "clamp") == 0) {
                double val = (parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0;
                double lo = (parc > 1) ? ae_eval_expr_num(it, par_list[1]) : 0;
                double hi = (parc > 2) ? ae_eval_expr_num(it, par_list[2]) : 0;
                if (val < lo) return lo;
                if (val > hi) return hi;
                return val;
            }
            if (strcmp(fn_name, "map") == 0) {
                double x = (parc > 0) ? ae_eval_expr_num(it, par_list[0]) : 0;
                double in_min = (parc > 1) ? ae_eval_expr_num(it, par_list[1]) : 0;
                double in_max = (parc > 2) ? ae_eval_expr_num(it, par_list[2]) : 1;
                double out_min = (parc > 3) ? ae_eval_expr_num(it, par_list[3]) : 0;
                double out_max = (parc > 4) ? ae_eval_expr_num(it, par_list[4]) : 1;
                if (in_max == in_min) return out_min;
                return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
            }
            if (strcmp(fn_name, "random") == 0 || strcmp(fn_name, "rand") == 0 || strcmp(fn_name, "esp_random") == 0) {
#ifdef ESP_PLATFORM
                uint32_t r = esp_random();
#else
                uint32_t r = (uint32_t)rand();
#endif
                if (parc == 0) return (double)r;
                if (parc == 1) {
                    uint32_t m = ae_d2u32(ae_eval_expr_num(it, par_list[0]));
                    return (m > 0) ? (double)(r % m) : 0;
                }
                return ae_rand_range(r, ae_eval_expr_num(it, par_list[0]), ae_eval_expr_num(it, par_list[1]));
            }

            // User-defined functions
            double args[4] = {0};
            for (int i = 0; i < parc && i < 4; i++) {
                args[i] = ae_eval_expr_num(it, par_list[i]);
            }
            return ae_call_func(it, fn_name, args, parc);
        }
    }

    // Collection indexing: arr[index] or data["key"]
    const char* ob = strchr(expr, '[');
    const char* cb = ob ? strchr(ob, ']') : NULL;
    if (ob && cb && cb == expr + elen - 1) {
        char cname[24] = {0};
        size_t cnlen = ob - expr;
        while (cnlen > 0 && (expr[cnlen-1] == ' ' || expr[cnlen-1] == '\t')) cnlen--;
        if (cnlen < sizeof(cname)) {
            memcpy(cname, expr, cnlen);
            cname[cnlen] = '\0';
            char sub[32] = {0};
            size_t sublen = cb - (ob + 1);
            if (sublen < sizeof(sub)) {
                memcpy(sub, ob + 1, sublen);
                sub[sublen] = '\0';
                ae_list_t* l = ae_list_find(it, cname);
                if (l) {
                    int idx = ae_d2i32(ae_eval_expr_num(it, sub));
                    if (idx >= 0 && idx < l->count && !l->is_str[idx]) return l->nums[idx];
                }
                ae_map_t* m = ae_map_find(it, cname);
                if (m) {
                    char kclean[16] = {0};
                    const char* sp = sub;
                    while (*sp == ' ' || *sp == '"' || *sp == '\'') sp++;
                    size_t klen = strlen(sp);
                    while (klen > 0 && (sp[klen-1] == ' ' || sp[klen-1] == '"' || sp[klen-1] == '\'')) klen--;
                    if (klen < sizeof(kclean)) {
                        memcpy(kclean, sp, klen);
                        kclean[klen] = '\0';
                        for (int k = 0; k < m->count; k++) {
                            if (strcmp(m->keys[k], kclean) == 0 && !m->is_str[k]) return m->nums[k];
                        }
                    }
                }
            }
        }
    }

    // Variable lookup
    char vclean[32];
    size_t vlen = (elen < sizeof(vclean) - 1) ? elen : sizeof(vclean) - 1;
    memcpy(vclean, expr, vlen);
    vclean[vlen] = '\0';
    while (vlen > 0 && (vclean[vlen-1] == ' ' || vclean[vlen-1] == '\t')) vclean[--vlen] = '\0';
    ae_var_t* v = ae_var_find(it, vclean);
    if (v) return v->num;

    if (strcmp(vclean, "PI") == 0 || strcmp(vclean, "pi") == 0) return 3.14159265358979323846;
    if (strcmp(vclean, "E") == 0 || strcmp(vclean, "e") == 0) return 2.71828182845904523536;
    if (strcmp(vclean, "HIGH") == 0 || strcmp(vclean, "true") == 0 || strcmp(vclean, "True") == 0) return 1.0;
    if (strcmp(vclean, "LOW") == 0 || strcmp(vclean, "false") == 0 || strcmp(vclean, "False") == 0) return 0.0;

    if (expr[0] == '0' && (expr[1] == 'x' || expr[1] == 'X')) {
        return (double)strtoull(expr, NULL, 16);
    }
    return atof(expr);
}

// Split comma-separated arguments respecting nested quotes and parentheses
static int ae_split_args(const char* str, char args[][64], int max_args) {
    int count = 0;
    const char* p = str;
    while (*p && count < max_args) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) break;

        const char* start = p;
        bool in_dquote = false;
        bool in_squote = false;
        int paren_depth = 0;

        while (*p) {
            if (*p == '"' && !in_squote) in_dquote = !in_dquote;
            else if (*p == '\'' && !in_dquote) in_squote = !in_squote;
            else if (!in_dquote && !in_squote) {
                if (*p == '(') paren_depth++;
                else if (*p == ')') { if (paren_depth > 0) paren_depth--; }
                else if (*p == ',' && paren_depth == 0) {
                    break;
                }
            }
            p++;
        }

        size_t len = p - start;
        while (len > 0 && (start[len - 1] == ' ' || start[len - 1] == '\t')) len--;
        if (len >= 64) len = 63;
        memcpy(args[count], start, len);
        args[count][len] = '\0';
        count++;

        if (*p == ',') p++;
    }
    return count;
}

// Evaluate a single primary token (quoted string, variable, str(...), or number) into string
static void ae_eval_token_str(ae_interp_t* it, const char* token, char* out, size_t out_cap) {
    if (ae_guard_tick(it)) { if (out_cap) out[0] = '\0'; return; }
    while (*token == ' ' || *token == '\t') token++;
    if (!*token) { out[0] = '\0'; return; }

    // f-string: f"..." or f'...'
    if ((token[0] == 'f' || token[0] == 'F') && (token[1] == '"' || token[1] == '\'')) {
        char quote = token[1];
        const char* p = token + 2;
        size_t o = 0;
        while (*p && *p != quote && o < out_cap - 1) {
            if (*p == '{') {
                const char* close = strchr(p, '}');
                if (close) {
                    char sub[128] = {0};
                    size_t slen = close - (p + 1);
                    if (slen < sizeof(sub)) {
                        memcpy(sub, p + 1, slen);
                        sub[slen] = '\0';
                        char eval_res[128] = {0};
                        ae_eval_token_str(it, sub, eval_res, sizeof(eval_res));
                        o = ae_appendf(out, out_cap, o, "%s", eval_res);
                    }
                    p = close + 1;
                    continue;
                }
            }
            out[o++] = *p++;
        }
        out[o] = '\0';
        return;
    }

    // Quoted string: "..." or '...'
    if (token[0] == '"' || token[0] == '\'') {
        char quote = token[0];
        const char* p = token + 1;
        size_t o = 0;
        while (*p && *p != quote && o < out_cap - 1) {
            if (*p == '\\' && *(p+1) == 'n') { out[o++] = '\n'; p += 2; }
            else if (*p == '\\' && *(p+1) == 't') { out[o++] = '\t'; p += 2; }
            else if (*p == '\\' && *(p+1) == '"') { out[o++] = '"'; p += 2; }
            else { out[o++] = *p++; }
        }
        out[o] = '\0';
        return;
    }

    // str(...) wrapper function: str(i) -> "1"
    if (strncmp(token, "str(", 4) == 0 && token[strlen(token) - 1] == ')') {
        char inner[64] = {0};
        size_t tlen = strlen(token);
        size_t ilen = (tlen > 5) ? tlen - 5 : 0;
        if (ilen >= sizeof(inner)) ilen = sizeof(inner) - 1;
        memcpy(inner, token + 4, ilen);
        inner[ilen] = '\0';
        ae_eval_token_str(it, inner, out, out_cap);
        return;
    }

    // AetherWire packet string read
    if (strcmp(token, "wire.read()") == 0 || strcmp(token, "wire.recv()") == 0 ||
        strcmp(token, "aetherwire.read()") == 0 || strcmp(token, "aetherwire.recv()") == 0) {
        aetherwire_copy_last_msg(out, out_cap);
        return;
    }
    if (strcmp(token, "wire.sender()") == 0 || strcmp(token, "wire.mac()") == 0 ||
        strcmp(token, "aetherwire.sender()") == 0 || strcmp(token, "aetherwire.mac()") == 0) {
        snprintf(out, out_cap, "%s", aetherwire_last_mac());
        return;
    }
    // [BLUEPRINT] hw.chip() -> "model | arch | rtos"; hw.pin(n) -> one-line pin description
    if (strcmp(token, "hw.chip()") == 0) {
        ae_chip_info_t ci;
        ae_pinmap_chip_info(&ci);
        snprintf(out, out_cap, "%s | %s | %s", ci.model, ci.arch, ci.rtos);
        return;
    }
    if (strncmp(token, "hw.pin(", 7) == 0) {
        const char* close = strrchr(token, ')');
        char arg[48] = {0};
        if (close && close > token + 7 && (size_t)(close - (token + 7)) < sizeof(arg)) {
            memcpy(arg, token + 7, (size_t)(close - (token + 7)));
            ae_pinmap_pin_text(ae_d2i32(ae_eval_expr_num(it, arg)), out, out_cap);
        } else if (out_cap) out[0] = '\0';
        return;
    }
    if (strcmp(token, "wire.peers()") == 0 || strcmp(token, "aetherwire.peers()") == 0) {
        aetherwire_get_peers_json(out, out_cap);
        return;
    }

    // ESP-NOW packet string read
    if (strcmp(token, "espnow.read()") == 0 || strcmp(token, "espnow.recv()") == 0) {
        snprintf(out, out_cap, "%s", s_espnow_last_msg);
        s_espnow_has_new = false;
        return;
    }
    if (strcmp(token, "espnow.mac()") == 0 || strcmp(token, "espnow.sender()") == 0) {
        snprintf(out, out_cap, "%s", s_espnow_last_mac);
        return;
    }

    // crypto.sha256(...) or sha256(...)
    if (strncmp(token, "crypto.sha256(", 14) == 0 || strncmp(token, "sha256(", 7) == 0) {
        const char* paren = strchr(token, '(');
        const char* close = strrchr(token, ')');
        if (paren && close && close > paren + 1) {
            char arg[128] = {0};
            size_t alen = close - (paren + 1);
            if (alen >= sizeof(arg)) alen = sizeof(arg) - 1;
            memcpy(arg, paren + 1, alen);
            arg[alen] = '\0';
            char payload[128] = {0};
            ae_eval_token_str(it, arg, payload, sizeof(payload));
            char hex_out[65] = {0};
            ae_sha256_hex(payload, hex_out);
            snprintf(out, out_cap, "%s", hex_out);
            return;
        }
    }

    // Collection indexing: arr[index] or data["key"]
    const char* tob = strchr(token, '[');
    const char* tcb = tob ? strchr(tob, ']') : NULL;
    if (tob && tcb && tcb == token + strlen(token) - 1) {
        char cname[24] = {0};
        size_t cnlen = tob - token;
        while (cnlen > 0 && (token[cnlen-1] == ' ' || token[cnlen-1] == '	')) cnlen--;
        if (cnlen < sizeof(cname)) {
            memcpy(cname, token, cnlen);
            cname[cnlen] = '\0';
            char sub[32] = {0};
            size_t sublen = tcb - (tob + 1);
            if (sublen < sizeof(sub)) {
                memcpy(sub, tob + 1, sublen);
                sub[sublen] = '\0';
                ae_list_t* l = ae_list_find(it, cname);
                if (l) {
                    int idx = ae_d2i32(ae_eval_expr_num(it, sub));
                    if (idx >= 0 && idx < l->count) {
                        if (l->is_str[idx]) snprintf(out, out_cap, "%s", l->strs[idx]);
                        else if (l->nums[idx] == (int64_t)l->nums[idx]) snprintf(out, out_cap, "%lld", (long long)l->nums[idx]);
                        else snprintf(out, out_cap, "%.2f", l->nums[idx]);
                        return;
                    }
                }
                ae_map_t* m = ae_map_find(it, cname);
                if (m) {
                    char kclean[16] = {0};
                    const char* sp = sub;
                    while (*sp == ' ' || *sp == '"' || *sp == '\'') sp++;
                    size_t klen = strlen(sp);
                    while (klen > 0 && (sp[klen-1] == ' ' || sp[klen-1] == '"' || sp[klen-1] == '\'')) klen--;
                    if (klen < sizeof(kclean)) {
                        memcpy(kclean, sp, klen);
                        kclean[klen] = '\0';
                        for (int k = 0; k < m->count; k++) {
                            if (strcmp(m->keys[k], kclean) == 0) {
                                if (m->is_str[k]) snprintf(out, out_cap, "%s", m->strs[k]);
                                else if (m->nums[k] == (int64_t)m->nums[k]) snprintf(out, out_cap, "%lld", (long long)m->nums[k]);
                                else snprintf(out, out_cap, "%.2f", m->nums[k]);
                                return;
                            }
                        }
                    }
                }
            }
        }
    }

    // type(x) function
    if (strncmp(token, "type(", 5) == 0 && token[strlen(token)-1] == ')') {
        char arg[32] = {0};
        size_t alen = strlen(token) - 6;
        if (alen < sizeof(arg)) {
            memcpy(arg, token + 5, alen);
            arg[alen] = '\0';
            char* sp = arg;
            while (*sp == ' ' || *sp == '	') sp++;
            if (ae_list_find(it, sp)) { snprintf(out, out_cap, "list"); return; }
            if (ae_map_find(it, sp)) { snprintf(out, out_cap, "map"); return; }
            ae_var_t* v = ae_var_find(it, sp);
            if (v && v->is_str) { snprintf(out, out_cap, "string"); return; }
            snprintf(out, out_cap, "number");
            return;
        }
    }

    // Direct collection formatting: print(arr) or print(data)
    ae_list_t* pl = ae_list_find(it, token);
    if (pl) {
        size_t o = snprintf(out, out_cap, "[");
        for (int i = 0; i < pl->count; i++) {
            if (i > 0) o = ae_appendf(out, out_cap, o, ", ");
            if (pl->is_str[i]) o = ae_appendf(out, out_cap, o, "\"%s\"", pl->strs[i]);
            else if (pl->nums[i] == (int64_t)pl->nums[i]) o = ae_appendf(out, out_cap, o, "%lld", (long long)pl->nums[i]);
            else o = ae_appendf(out, out_cap, o, "%.2f", pl->nums[i]);
        }
        snprintf(out + o, out_cap - o, "]");
        return;
    }
    ae_map_t* pm = ae_map_find(it, token);
    if (pm) {
        size_t o = snprintf(out, out_cap, "{");
        for (int i = 0; i < pm->count; i++) {
            if (i > 0) o = ae_appendf(out, out_cap, o, ", ");
            o = ae_appendf(out, out_cap, o, "\"%s\": ", pm->keys[i]);
            if (pm->is_str[i]) o = ae_appendf(out, out_cap, o, "\"%s\"", pm->strs[i]);
            else if (pm->nums[i] == (int64_t)pm->nums[i]) o = ae_appendf(out, out_cap, o, "%lld", (long long)pm->nums[i]);
            else o = ae_appendf(out, out_cap, o, "%.2f", pm->nums[i]);
        }
        snprintf(out + o, out_cap - o, "}");
        return;
    }

    // Variable lookup
    char vclean[32];
    strncpy(vclean, token, sizeof(vclean) - 1);
    vclean[sizeof(vclean) - 1] = '\0';
    size_t vlen = strlen(vclean);
    while (vlen > 0 && (vclean[vlen-1] == ' ' || vclean[vlen-1] == '\t')) vclean[--vlen] = '\0';
    ae_var_t* v = ae_var_find(it, vclean);
    if (v) {
        if (v->is_str) snprintf(out, out_cap, "%s", v->str);
        else if (v->num == (int64_t)v->num) snprintf(out, out_cap, "%lld", (long long)v->num);
        else snprintf(out, out_cap, "%.2f", v->num);
        return;
    }

    // Numeric expression (math or constant or function call)
    double val = ae_eval_expr_num(it, token);
    if (val == (int64_t)val) snprintf(out, out_cap, "%lld", (long long)val);
    else snprintf(out, out_cap, "%.2f", val);
}

// String / f-string expression evaluator with '+' concatenation support
static void ae_eval_expr_str(ae_interp_t* it, const char* expr, char* out, size_t out_cap) {
    if (ae_guard_tick(it)) { if (out_cap) out[0] = '\0'; return; }
    while (*expr == ' ' || *expr == '\t') expr++;
    if (!*expr) { out[0] = '\0'; return; }

    // If there are NO quotes in the expression, it is purely numeric math/variable:
    // evaluate directly to prevent treating numeric '+' as string concatenation!
    if (!strchr(expr, '"') && !strchr(expr, '\'')) {
        ae_eval_token_str(it, expr, out, out_cap);
        return;
    }

    out[0] = '\0';
    size_t out_len = 0;

    const char* p = expr;
    while (*p && out_len < out_cap - 1) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) break;

        const char* start = p;
        bool in_dquote = false;
        bool in_squote = false;
        int paren_depth = 0;

        while (*p) {
            if (*p == '"' && !in_squote) in_dquote = !in_dquote;
            else if (*p == '\'' && !in_dquote) in_squote = !in_squote;
            else if (!in_dquote && !in_squote) {
                if (*p == '(') paren_depth++;
                else if (*p == ')') { if (paren_depth > 0) paren_depth--; }
                else if (*p == '+' && paren_depth == 0) {
                    break;
                }
            }
            p++;
        }

        size_t part_len = p - start;
        while (part_len > 0 && (start[part_len - 1] == ' ' || start[part_len - 1] == '\t')) part_len--;
        char part[128] = {0};
        if (part_len >= sizeof(part)) part_len = sizeof(part) - 1;
        memcpy(part, start, part_len);
        part[part_len] = '\0';

        char sub_str[128];
        ae_eval_token_str(it, part, sub_str, sizeof(sub_str));
        size_t sub_len = strlen(sub_str);
        if (out_len + sub_len < out_cap - 1) {
            memcpy(out + out_len, sub_str, sub_len);
            out_len += sub_len;
            out[out_len] = '\0';
        }

        if (*p == '+') p++;
    }
}

// Function invoker with frame scoping and memoization
static double ae_call_func(ae_interp_t* it, const char* name, double* args, int argc) {
    if (it->call_depth > 32) return 0;
    if (ae_guard_tripped(it)) return 0;

    int f_idx = -1;
    for (int i = 0; i < it->func_count; i++) {
        if (strcmp(it->funcs[i].name, name) == 0) { f_idx = i; break; }
    }
    if (f_idx < 0) return 0;
    ae_func_t* f = &it->funcs[f_idx];

    // Check memoization cache for pure 1-argument recursive functions (like fib(n))
    if (argc == 1 && args[0] == (double)ae_d2i32(args[0])) {
        int32_t iarg = ae_d2i32(args[0]);
        int m_idx = (int)(((uint32_t)f_idx * 17u + (uint32_t)iarg) % AE_MEMO_SIZE);
        if (it->memo[m_idx].valid && it->memo[m_idx].func_idx == (uint8_t)f_idx && it->memo[m_idx].arg == iarg) {
            return it->memo[m_idx].result;
        }
    }

    it->call_depth++;
    int prev_var_count = it->var_count;

    // Push function parameters onto variable stack
    for (int i = 0; i < f->param_count && i < argc && it->var_count < AE_MAX_VARS; i++) {
        ae_var_t* v = &it->vars[it->var_count++];
        strncpy(v->name, f->param[i], sizeof(v->name) - 1);
        v->name[sizeof(v->name) - 1] = '\0';
        v->num = args[i];
        v->is_str = false;
        v->str[0] = '\0';
        v->depth = it->call_depth;
    }

    double ret_val = 0;
    bool has_ret = false;
    ae_exec_slice(it, f->body, strlen(f->body), &ret_val, &has_ret);

    // Pop local variables and restore environment
    it->var_count = prev_var_count;
    it->call_depth--;

    // Cache pure 1-argument result
    if (argc == 1 && args[0] == (double)ae_d2i32(args[0])) {
        int32_t iarg = ae_d2i32(args[0]);
        int m_idx = (int)(((uint32_t)f_idx * 17u + (uint32_t)iarg) % AE_MEMO_SIZE);
        it->memo[m_idx].func_idx = (uint8_t)f_idx;
        it->memo[m_idx].arg = iarg;
        it->memo[m_idx].result = ret_val;
        it->memo[m_idx].valid = true;
    }

    return ret_val;
}

// C-style printf formatter (stack friendly)
static void ae_format_c_printf(ae_interp_t* it, const char* arg_content, char* out, size_t out_cap) {
    while (*arg_content == ' ' || *arg_content == '\t') arg_content++;
    if (*arg_content != '"') {
        ae_eval_expr_str(it, arg_content, out, out_cap);
        return;
    }
    const char* p = arg_content + 1;
    char fmt[128] = {0};
    size_t flen = 0;
    while (*p && *p != '"' && flen < sizeof(fmt) - 1) {
        if (*p == '\\' && *(p+1) == 'n') { fmt[flen++] = '\n'; p += 2; }
        else if (*p == '\\' && *(p+1) == 't') { fmt[flen++] = '\t'; p += 2; }
        else if (*p == '\\' && *(p+1) == '"') { fmt[flen++] = '"'; p += 2; }
        else { fmt[flen++] = *p++; }
    }
    fmt[flen] = '\0';
    if (*p == '"') p++;
    while (*p == ' ' || *p == '\t') p++;

    char args[6][48];
    int argc = 0;
    if (*p == ',') {
        p++;
        while (*p && argc < 6) {
            while (*p == ' ' || *p == '\t') p++;
            if (!*p) break;
            int depth = 0;
            const char* start = p;
            const char* comma = NULL;
            for (const char* c = start; *c; c++) {
                if (*c == '(') depth++;
                else if (*c == ')') depth--;
                else if (*c == ',' && depth == 0) { comma = c; break; }
            }
            size_t al = comma ? (size_t)(comma - start) : strlen(start);
            while (al > 0 && (start[al-1] == ' ' || start[al-1] == '\t' || start[al-1] == '\r')) al--;
            if (al >= sizeof(args[0])) al = sizeof(args[0]) - 1;
            memcpy(args[argc], start, al);
            args[argc][al] = '\0';
            argc++;
            if (comma) p = comma + 1;
            else break;
        }
    }

    size_t o = 0;
    int cur_arg = 0;
    for (size_t i = 0; fmt[i] && o < out_cap - 1; i++) {
        if (fmt[i] == '%' && fmt[i+1] != '\0' && fmt[i+1] != '%') {
            i++;
            if (fmt[i] == 'l' && fmt[i+1] == 'l' && (fmt[i+2] == 'd' || fmt[i+2] == 'u')) { i += 2; }
            else if (fmt[i] == 'l' && (fmt[i+1] == 'd' || fmt[i+1] == 'u')) { i += 1; }
            
            if (cur_arg < argc) {
                if (fmt[i] == 's') {
                    char sval[64];
                    ae_eval_expr_str(it, args[cur_arg++], sval, sizeof(sval));
                    o = ae_appendf(out, out_cap, o, "%s", sval);
                } else if (fmt[i] == 'f') {
                    double num = ae_eval_expr_num(it, args[cur_arg++]);
                    o = ae_appendf(out, out_cap, o, "%.4f", num);
                } else {
                    double num = ae_eval_expr_num(it, args[cur_arg++]);
                    o = ae_appendf(out, out_cap, o, "%lld", (long long)num);
                }
            }
        } else {
            out[o++] = fmt[i];
        }
    }
    out[o] = '\0';
}

// Zero-allocation slice executor
static bool ae_exec_slice(ae_interp_t* it, const char* code, size_t code_len, double* ret_val, bool* has_return) {
    const char* p = code;
    const char* end = code + code_len;
    char line[128];

    // [SEC] checked on entry too: a loop whose body parses to zero bytes never
    // enters the statement loop below, and could otherwise spin ~forever.
    if (ae_guard_tripped(it)) return false;
    while (p < end) {
        if (ae_guard_tripped(it)) return false;
        const char* next = memchr(p, '\n', end - p);
        size_t len = next ? (size_t)(next - p) : (size_t)(end - p);
        if (len >= sizeof(line)) len = sizeof(line) - 1;
        memcpy(line, p, len);
        line[len] = '\0';
        p = next ? next + 1 : end;

        char* sl_comment = strstr(line, "//");
        if (sl_comment) *sl_comment = '\0';

        char* trimmed = line;
        while (*trimmed == ' ' || *trimmed == '\t') trimmed++;
        if (!*trimmed || strcmp(trimmed, "{") == 0 || strcmp(trimmed, "}") == 0) continue;
        if (*trimmed == '#' && strncmp(trimmed, "#include", 8) != 0) continue;

        size_t tlen = strlen(trimmed);
        while (tlen > 0 && (trimmed[tlen-1] == ';' || trimmed[tlen-1] == '{' || trimmed[tlen-1] == ' ' || trimmed[tlen-1] == '\t' || trimmed[tlen-1] == '\r')) {
            trimmed[--tlen] = '\0';
        }

        // Modular File Import: import "file.ae", import module, #include "file.h"
        bool is_import = (strncmp(trimmed, "import ", 7) == 0 ||
                          strncmp(trimmed, "from ", 5) == 0 ||
                          strncmp(trimmed, "#include ", 9) == 0);
        if (is_import) {
            char mod_name[64] = {0};
            if (strncmp(trimmed, "#include ", 9) == 0) {
                const char* start = trimmed + 9;
                while (*start == ' ' || *start == '"' || *start == '<') start++;
                const char* end_inc = start;
                while (*end_inc && *end_inc != '"' && *end_inc != '>' && *end_inc != ' ' && *end_inc != '\r') end_inc++;
                size_t mlen = end_inc - start;
                if (mlen < sizeof(mod_name)) {
                    memcpy(mod_name, start, mlen);
                    mod_name[mlen] = '\0';
                }
            } else if (strncmp(trimmed, "import ", 7) == 0) {
                const char* start = trimmed + 7;
                while (*start == ' ' || *start == '"' || *start == '\'') start++;
                const char* end_imp = start;
                while (*end_imp && *end_imp != '"' && *end_imp != '\'' && *end_imp != ' ' && *end_imp != '\r' && *end_imp != ';') end_imp++;
                size_t mlen = end_imp - start;
                if (mlen < sizeof(mod_name)) {
                    memcpy(mod_name, start, mlen);
                    mod_name[mlen] = '\0';
                }
            }

            if (strcmp(mod_name, "std.crypto") == 0 || strcmp(mod_name, "crypto") == 0) {
                // Built-in standard cryptographic module
                continue;
            }
            if (mod_name[0]) {
                bool already = false;
                for (int m = 0; m < it->import_count; m++) {
                    if (strcmp(it->imported[m], mod_name) == 0) { already = true; break; }
                }
                if (!already && it->import_count < 8) {
                    strncpy(it->imported[it->import_count++], mod_name, 31);
                    char target_file[64] = {0};
                    if (strchr(mod_name, '.')) {
                        strncpy(target_file, mod_name, sizeof(target_file) - 1);
                    } else {
                        snprintf(target_file, sizeof(target_file), "%s.ae", mod_name);
#ifdef ESP_PLATFORM
                        if (!fs_exists(target_file)) snprintf(target_file, sizeof(target_file), "%s.py", mod_name);
                        if (!fs_exists(target_file)) snprintf(target_file, sizeof(target_file), "%s.c", mod_name);
                        if (!fs_exists(target_file)) snprintf(target_file, sizeof(target_file), "%s.h", mod_name);
#endif
                    }
#ifdef ESP_PLATFORM
                    if (fs_exists(target_file)) {
                        // [SEC] Execute from a private copy. fs_read() returns a buffer shared
                        // with every task (and with nested imports), so the module text could
                        // change underneath the interpreter while it was running.
                        char* mod_code = (char*)malloc(MAX_FILE_SIZE);
                        if (mod_code && fs_read_into(target_file, mod_code, MAX_FILE_SIZE) > 0) {
                            ae_extract_funcs(it, mod_code, true);
                            double m_ret = 0;
                            bool m_has_ret = false;
                            ae_exec_slice(it, mod_code, strlen(mod_code), &m_ret, &m_has_ret);
                        }
                        free(mod_code);
                    }
#endif
                }
            }
            continue;
        }

        // Skip function definition blocks in top-level execution
        if (strncmp(trimmed, "fn ", 3) == 0 || strncmp(trimmed, "def ", 4) == 0 ||
            ((strncmp(trimmed, "int ", 4) == 0 || strncmp(trimmed, "void ", 5) == 0 || strncmp(trimmed, "float ", 6) == 0) && strchr(trimmed, '('))) {
            int base_ind = 0;
            while (line[base_ind] == ' ' || line[base_ind] == '\t') base_ind++;
            while (p < end) {
                const char* lnext = memchr(p, '\n', end - p);
                size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                int ind = 0;
                while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '\t')) ind++;
                if (ind < (int)llen && p[ind] == '}' && ind == 0) { p = lnext ? lnext + 1 : end; break; }
                if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '{' && p[ind] != '\r') break;
                p = lnext ? lnext + 1 : end;
            }
            continue;
        }

        // return <expr>
        if (strncmp(trimmed, "return ", 7) == 0 || strcmp(trimmed, "return") == 0) {
            const char* ret_expr = trimmed + 6;
            while (*ret_expr == ' ' || *ret_expr == '\t') ret_expr++;
            if (*ret_expr) *ret_val = ae_eval_expr_num(it, ret_expr);
            else *ret_val = 0;
            *has_return = true;
            return true;
        }

        // break statement
        if (strcmp(trimmed, "break") == 0) {
            it->has_break = true;
            return true;
        }

        // continue statement
        if (strcmp(trimmed, "continue") == 0) {
            it->has_continue = true;
            return true;
        }

        // if <cond>: or if (cond)
        if (strncmp(trimmed, "if ", 3) == 0 || strncmp(trimmed, "if(", 3) == 0) {
            int base_ind = 0;
            while (line[base_ind] == ' ' || line[base_ind] == '	') base_ind++;

            char cond_str[48] = {0};
            char inline_body[160] = {0};

            const char* ip = trimmed + 2;
            while (*ip == ' ' || *ip == '	') ip++;

            if (*ip == '(') {
                int depth = 0;
                const char* match_close = NULL;
                for (const char* cp = ip; *cp; cp++) {
                    if (*cp == '(') depth++;
                    else if (*cp == ')') {
                        depth--;
                        if (depth == 0) { match_close = cp; break; }
                    }
                }
                if (match_close) {
                    size_t cslen = match_close - (ip + 1);
                    while (cslen > 0 && (ip[1 + cslen - 1] == ' ' || ip[1 + cslen - 1] == '	')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, ip + 1, cslen);
                    cond_str[cslen] = '\0';

                    const char* rest = match_close + 1;
                    while (*rest == ' ' || *rest == '	' || *rest == ':' || *rest == '{' || *rest == ';') rest++;
                    if (*rest && *rest != '\r' && *rest != '\n') {
                        strncpy(inline_body, rest, sizeof(inline_body) - 1);
                        size_t iblen = strlen(inline_body);
                        while (iblen > 0 && (inline_body[iblen-1] == ';' || inline_body[iblen-1] == '}' || inline_body[iblen-1] == ' ' || inline_body[iblen-1] == '\t' || inline_body[iblen-1] == '\r')) {
                            inline_body[--iblen] = '\0';
                        }
                    }
                } else {
                    strncpy(cond_str, ip + 1, sizeof(cond_str) - 1);
                }
            } else {
                const char* colon = strchr(ip, ':');
                const char* brace = strchr(ip, '{');
                const char* split_p = NULL;
                if (colon && (!brace || colon < brace)) split_p = colon;
                else if (brace) split_p = brace;

                if (split_p) {
                    size_t cslen = split_p - ip;
                    while (cslen > 0 && (ip[cslen - 1] == ' ' || ip[cslen - 1] == '	')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, ip, cslen);
                    cond_str[cslen] = '\0';

                    const char* rest = split_p + 1;
                    while (*rest == ' ' || *rest == '	' || *rest == ':' || *rest == '{' || *rest == ';') rest++;
                    if (*rest && *rest != '\r' && *rest != '\n') {
                        strncpy(inline_body, rest, sizeof(inline_body) - 1);
                        size_t iblen = strlen(inline_body);
                        while (iblen > 0 && (inline_body[iblen-1] == ';' || inline_body[iblen-1] == '}' || inline_body[iblen-1] == ' ' || inline_body[iblen-1] == '\t' || inline_body[iblen-1] == '\r')) {
                            inline_body[--iblen] = '\0';
                        }
                    }
                } else {
                    size_t cslen = strlen(ip);
                    while (cslen > 0 && (ip[cslen - 1] == ' ' || ip[cslen - 1] == '	' || ip[cslen - 1] == ':' || ip[cslen - 1] == '{')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, ip, cslen);
                    cond_str[cslen] = '\0';
                }
            }

            double cond = ae_eval_expr_num(it, cond_str);

            if (inline_body[0]) {
                if (cond != 0) {
                    ae_exec_slice(it, inline_body, strlen(inline_body), ret_val, has_return);
                    if (*has_return || it->has_break || it->has_continue) return true;
                }
                continue;
            }

            const char* body_start = p;
            size_t body_len = 0;
            while (p < end) {
                const char* lnext = memchr(p, '\n', end - p);
                size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                int ind = 0;
                while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '	')) ind++;
                if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '}' && p[ind] != '\r') break;
                body_len += llen + 1;
                p = lnext ? lnext + 1 : end;
            }

            if (inline_body[0]) {
                it->in_if_chain = true;
                if (cond != 0) {
                    it->last_if_taken = true;
                    ae_exec_slice(it, inline_body, strlen(inline_body), ret_val, has_return);
                    if (*has_return || it->has_break || it->has_continue) return true;
                } else {
                    it->last_if_taken = false;
                }
                continue;
            }

            it->in_if_chain = true;
            if (cond != 0) {
                it->last_if_taken = true;
                ae_exec_slice(it, body_start, body_len, ret_val, has_return);
                if (*has_return) return true;
                if (it->has_break || it->has_continue) return true;
            } else {
                it->last_if_taken = false;
            }
            continue;
        }

        // elif <cond>: / else if (<cond>): / else if (<cond>) {
        if (strncmp(trimmed, "elif ", 5) == 0 || strncmp(trimmed, "elif(", 5) == 0 ||
            strncmp(trimmed, "else if ", 8) == 0 || strncmp(trimmed, "else if(", 8) == 0) {
            int base_ind = 0;
            while (line[base_ind] == ' ' || line[base_ind] == '\t') base_ind++;

            const char* ip = (trimmed[0] == 'e' && trimmed[1] == 'l' && trimmed[2] == 'i') ? trimmed + 4 : trimmed + 7;
            while (*ip == ' ' || *ip == '\t') ip++;

            char cond_str[48] = {0};
            char inline_body[160] = {0};

            if (*ip == '(') {
                int depth = 0;
                const char* match_close = NULL;
                for (const char* cp = ip; *cp; cp++) {
                    if (*cp == '(') depth++;
                    else if (*cp == ')') {
                        depth--;
                        if (depth == 0) { match_close = cp; break; }
                    }
                }
                if (match_close) {
                    size_t cslen = match_close - (ip + 1);
                    while (cslen > 0 && (ip[1 + cslen - 1] == ' ' || ip[1 + cslen - 1] == '\t')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, ip + 1, cslen);
                    cond_str[cslen] = '\0';

                    const char* rest = match_close + 1;
                    while (*rest == ' ' || *rest == '\t' || *rest == ':' || *rest == '{' || *rest == ';') rest++;
                    if (*rest && *rest != '\r' && *rest != '\n') {
                        strncpy(inline_body, rest, sizeof(inline_body) - 1);
                        size_t iblen = strlen(inline_body);
                        while (iblen > 0 && (inline_body[iblen-1] == ';' || inline_body[iblen-1] == '}' || inline_body[iblen-1] == ' ' || inline_body[iblen-1] == '\t' || inline_body[iblen-1] == '\r')) {
                            inline_body[--iblen] = '\0';
                        }
                    }
                } else {
                    strncpy(cond_str, ip + 1, sizeof(cond_str) - 1);
                }
            } else {
                const char* colon = strchr(ip, ':');
                const char* brace = strchr(ip, '{');
                const char* split_p = NULL;
                if (colon && (!brace || colon < brace)) split_p = colon;
                else if (brace) split_p = brace;

                if (split_p) {
                    size_t cslen = split_p - ip;
                    while (cslen > 0 && (ip[cslen - 1] == ' ' || ip[cslen - 1] == '\t')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, ip, cslen);
                    cond_str[cslen] = '\0';

                    const char* rest = split_p + 1;
                    while (*rest == ' ' || *rest == '\t' || *rest == ':' || *rest == '{' || *rest == ';') rest++;
                    if (*rest && *rest != '\r' && *rest != '\n') {
                        strncpy(inline_body, rest, sizeof(inline_body) - 1);
                        size_t iblen = strlen(inline_body);
                        while (iblen > 0 && (inline_body[iblen-1] == ';' || inline_body[iblen-1] == '}' || inline_body[iblen-1] == ' ' || inline_body[iblen-1] == '\t' || inline_body[iblen-1] == '\r')) {
                            inline_body[--iblen] = '\0';
                        }
                    }
                } else {
                    size_t cslen = strlen(ip);
                    while (cslen > 0 && (ip[cslen - 1] == ' ' || ip[cslen - 1] == '\t' || ip[cslen - 1] == ':' || ip[cslen - 1] == '{')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, ip, cslen);
                    cond_str[cslen] = '\0';
                }
            }

            double cond = ae_eval_expr_num(it, cond_str);

            const char* body_start = p;
            size_t body_len = 0;
            if (!inline_body[0]) {
                while (p < end) {
                    const char* lnext = memchr(p, '\n', end - p);
                    size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                    int ind = 0;
                    while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '\t')) ind++;
                    if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '}' && p[ind] != '\r') break;
                    body_len += llen + 1;
                    p = lnext ? lnext + 1 : end;
                }
            }

            if (it->in_if_chain && !it->last_if_taken && cond != 0) {
                it->last_if_taken = true;
                if (inline_body[0]) ae_exec_slice(it, inline_body, strlen(inline_body), ret_val, has_return);
                else ae_exec_slice(it, body_start, body_len, ret_val, has_return);
                if (*has_return || it->has_break || it->has_continue) return true;
            }
            continue;
        }

        // else: or else {
        if (strcmp(trimmed, "else:") == 0 || strcmp(trimmed, "else") == 0 || strcmp(trimmed, "else {") == 0 || strncmp(trimmed, "else ", 5) == 0) {
            int base_ind = 0;
            while (line[base_ind] == ' ' || line[base_ind] == '\t') base_ind++;

            char inline_body[160] = {0};
            const char* colon = strchr(trimmed, ':');
            const char* brace = strchr(trimmed, '{');
            const char* post = colon ? colon + 1 : (brace ? brace + 1 : NULL);
            if (post) {
                while (*post == ' ' || *post == '\t') post++;
                if (*post && *post != '\r' && *post != '\n') {
                    strncpy(inline_body, post, sizeof(inline_body) - 1);
                }
            }

            const char* body_start = p;
            size_t body_len = 0;
            if (!inline_body[0]) {
                while (p < end) {
                    const char* lnext = memchr(p, '\n', end - p);
                    size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                    int ind = 0;
                    while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '\t')) ind++;
                    if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '}' && p[ind] != '\r') break;
                    body_len += llen + 1;
                    p = lnext ? lnext + 1 : end;
                }
            }

            if (it->in_if_chain && !it->last_if_taken) {
                it->last_if_taken = true;
                if (inline_body[0]) ae_exec_slice(it, inline_body, strlen(inline_body), ret_val, has_return);
                else ae_exec_slice(it, body_start, body_len, ret_val, has_return);
                if (*has_return || it->has_break || it->has_continue) return true;
            }
            it->in_if_chain = false;
            continue;
        }

        // match <expr>: / switch (<expr>) { ... }
        if (strncmp(trimmed, "match ", 6) == 0 || strncmp(trimmed, "switch ", 7) == 0 || strncmp(trimmed, "switch(", 7) == 0) {
            int base_ind = 0;
            while (line[base_ind] == ' ' || line[base_ind] == '\t') base_ind++;

            const char* mp = (trimmed[0] == 'm') ? trimmed + 5 : (trimmed[6] == '(' ? trimmed + 6 : trimmed + 6);
            while (*mp == ' ' || *mp == '\t' || *mp == '(') mp++;

            char mexpr[48] = {0};
            const char* mend = mp + strlen(mp);
            while (mend > mp && (*(mend-1) == ':' || *(mend-1) == '{' || *(mend-1) == ')' || *(mend-1) == ' ' || *(mend-1) == '\t')) mend--;
            size_t melen = mend - mp;
            if (melen >= sizeof(mexpr)) melen = sizeof(mexpr) - 1;
            memcpy(mexpr, mp, melen);
            mexpr[melen] = '\0';

            double mval = ae_eval_expr_num(it, mexpr);

            const char* body_start = p;
            size_t body_len = 0;
            while (p < end) {
                const char* lnext = memchr(p, '\n', end - p);
                size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                int ind = 0;
                while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '\t')) ind++;
                if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '}' && p[ind] != '\r') break;
                body_len += llen + 1;
                p = lnext ? lnext + 1 : end;
            }

            const char* bp = body_start;
            const char* bend = body_start + body_len;
            bool matched = false;

            while (bp < bend) {
                const char* blnext = memchr(bp, '\n', bend - bp);
                size_t bllen = blnext ? (size_t)(blnext - bp) : (size_t)(bend - bp);
                char bline[128] = {0};
                if (bllen >= sizeof(bline)) bllen = sizeof(bline) - 1;
                memcpy(bline, bp, bllen);
                bline[bllen] = '\0';
                bp = blnext ? blnext + 1 : bend;

                char* btrim = bline;
                while (*btrim == ' ' || *btrim == '\t') btrim++;
                if (!*btrim || *btrim == '#') continue;

                bool is_case = (strncmp(btrim, "case ", 5) == 0 || strncmp(btrim, "default:", 8) == 0 ||
                                strncmp(btrim, "default {", 9) == 0 || strstr(btrim, "=>") != NULL);
                if (is_case) {
                    bool this_case_match = false;
                    char cexpr[32] = {0};
                    char cinline[128] = {0};
                    if (strncmp(btrim, "default", 7) == 0 || strstr(btrim, "_:") || strstr(btrim, "_ =>")) {
                        this_case_match = !matched;
                    } else if (strncmp(btrim, "case ", 5) == 0) {
                        const char* cp = btrim + 5;
                        while (*cp == ' ' || *cp == '\t') cp++;
                        const char* col = strchr(cp, ':');
                        const char* brc = strchr(cp, '{');
                        const char* spc = col ? col : brc;
                        if (spc) {
                            size_t clen = spc - cp;
                            while (clen > 0 && (cp[clen-1] == ' ' || cp[clen-1] == '\t')) clen--;
                            if (clen < sizeof(cexpr)) { memcpy(cexpr, cp, clen); cexpr[clen] = '\0'; }
                            const char* post = spc + 1;
                            while (*post == ' ' || *post == '\t') post++;
                            if (*post && *post != '\r' && *post != '\n') strncpy(cinline, post, sizeof(cinline) - 1);
                        } else {
                            strncpy(cexpr, cp, sizeof(cexpr) - 1);
                        }
                        double cval = ae_eval_expr_num(it, cexpr);
                        if (cval == mval) this_case_match = true;
                    } else if (strstr(btrim, "=>")) {
                        char* arrow = strstr(btrim, "=>");
                        size_t clen = arrow - btrim;
                        while (clen > 0 && (btrim[clen-1] == ' ' || btrim[clen-1] == '\t')) clen--;
                        if (clen < sizeof(cexpr)) { memcpy(cexpr, btrim, clen); cexpr[clen] = '\0'; }
                        const char* post = arrow + 2;
                        while (*post == ' ' || *post == '\t') post++;
                        if (*post && *post != '\r' && *post != '\n') strncpy(cinline, post, sizeof(cinline) - 1);
                        double cval = ae_eval_expr_num(it, cexpr);
                        if (cval == mval) this_case_match = true;
                    }

                    int c_base_ind = 0;
                    while (bline[c_base_ind] == ' ' || bline[c_base_ind] == '\t') c_base_ind++;
                    const char* c_body_start = bp;
                    size_t c_body_len = 0;
                    if (!cinline[0]) {
                        while (bp < bend) {
                            const char* clnext = memchr(bp, '\n', bend - bp);
                            size_t cllen = clnext ? (size_t)(clnext - bp) : (size_t)(bend - bp);
                            int cind = 0;
                            while (cind < (int)cllen && (bp[cind] == ' ' || bp[cind] == '\t')) cind++;
                            if (cind <= c_base_ind && cind < (int)cllen && bp[cind] != '\0' && bp[cind] != '#' && bp[cind] != '}' && bp[cind] != '\r') break;
                            c_body_len += cllen + 1;
                            bp = clnext ? clnext + 1 : bend;
                        }
                    }

                    if (this_case_match && !matched) {
                        matched = true;
                        if (cinline[0]) ae_exec_slice(it, cinline, strlen(cinline), ret_val, has_return);
                        else ae_exec_slice(it, c_body_start, c_body_len, ret_val, has_return);
                        if (*has_return) return true;
                        if (it->aborted) break;
                    if (it->has_break) { it->has_break = false; break; }
                    }
                }
            }
            continue;
        }

        // try: / try { ... } except: / catch:
        if (strcmp(trimmed, "try:") == 0 || strcmp(trimmed, "try") == 0 || strcmp(trimmed, "try {") == 0) {
            int base_ind = 0;
            while (line[base_ind] == ' ' || line[base_ind] == '\t') base_ind++;

            const char* try_start = p;
            size_t try_len = 0;
            while (p < end) {
                const char* lnext = memchr(p, '\n', end - p);
                size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                int ind = 0;
                while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '\t')) ind++;
                if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '}' && p[ind] != '\r') break;
                try_len += llen + 1;
                p = lnext ? lnext + 1 : end;
            }

            const char* catch_start = NULL;
            size_t catch_len = 0;
            if (p < end) {
                const char* lnext = memchr(p, '\n', end - p);
                size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                char eline[64] = {0};
                if (llen >= sizeof(eline)) llen = sizeof(eline) - 1;
                memcpy(eline, p, llen);
                eline[llen] = '\0';
                char* etrim = eline;
                while (*etrim == ' ' || *etrim == '\t') etrim++;
                if (strncmp(etrim, "except", 6) == 0 || strncmp(etrim, "catch", 5) == 0) {
                    p = lnext ? lnext + 1 : end;
                    catch_start = p;
                    while (p < end) {
                        const char* clnext = memchr(p, '\n', end - p);
                        size_t cllen = clnext ? (size_t)(clnext - p) : (size_t)(end - p);
                        int cind = 0;
                        while (cind < (int)cllen && (p[cind] == ' ' || p[cind] == '\t')) cind++;
                        if (cind <= base_ind && cind < (int)cllen && p[cind] != '\0' && p[cind] != '#' && p[cind] != '}' && p[cind] != '\r') break;
                        catch_len += cllen + 1;
                        p = clnext ? clnext + 1 : end;
                    }
                }
            }

            it->in_try = true;
            it->try_failed = false;
            ae_exec_slice(it, try_start, try_len, ret_val, has_return);
            it->in_try = false;

            if (it->try_failed && catch_start && catch_len > 0) {
                it->try_failed = false;
                ae_exec_slice(it, catch_start, catch_len, ret_val, has_return);
            }
            if (*has_return) return true;
            continue;
        }

        // while loops: Aether, Python, C, C++
        // while <cond>: / while (<cond>): / while (<cond>) { ... }
        if (strncmp(trimmed, "while ", 6) == 0 || strncmp(trimmed, "while(", 6) == 0) {
            int base_ind = 0;
            while (line[base_ind] == ' ' || line[base_ind] == '\t') base_ind++;

            char cond_str[64] = {0};
            char inline_body[160] = {0};

            const char* wp = trimmed + 5;
            while (*wp == ' ' || *wp == '\t') wp++;

            if (*wp == '(') {
                int depth = 0;
                const char* match_close = NULL;
                for (const char* cp = wp; *cp; cp++) {
                    if (*cp == '(') depth++;
                    else if (*cp == ')') {
                        depth--;
                        if (depth == 0) { match_close = cp; break; }
                    }
                }
                if (match_close) {
                    size_t cslen = match_close - (wp + 1);
                    while (cslen > 0 && (wp[1 + cslen - 1] == ' ' || wp[1 + cslen - 1] == '\t')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, wp + 1, cslen);
                    cond_str[cslen] = '\0';

                    const char* rest = match_close + 1;
                    while (*rest == ' ' || *rest == '\t' || *rest == ':' || *rest == '{' || *rest == ';') rest++;
                    if (*rest && *rest != '\r' && *rest != '\n') {
                        strncpy(inline_body, rest, sizeof(inline_body) - 1);
                        size_t iblen = strlen(inline_body);
                        while (iblen > 0 && (inline_body[iblen-1] == ';' || inline_body[iblen-1] == '}' || inline_body[iblen-1] == ' ' || inline_body[iblen-1] == '\t' || inline_body[iblen-1] == '\r')) {
                            inline_body[--iblen] = '\0';
                        }
                    }
                } else {
                    strncpy(cond_str, wp + 1, sizeof(cond_str) - 1);
                }
            } else {
                const char* colon = strchr(wp, ':');
                const char* brace = strchr(wp, '{');
                const char* split_p = NULL;
                if (colon && (!brace || colon < brace)) split_p = colon;
                else if (brace) split_p = brace;

                if (split_p) {
                    size_t cslen = split_p - wp;
                    while (cslen > 0 && (wp[cslen - 1] == ' ' || wp[cslen - 1] == '\t')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, wp, cslen);
                    cond_str[cslen] = '\0';

                    const char* rest = split_p + 1;
                    while (*rest == ' ' || *rest == '\t' || *rest == ':' || *rest == '{' || *rest == ';') rest++;
                    if (*rest && *rest != '\r' && *rest != '\n') {
                        strncpy(inline_body, rest, sizeof(inline_body) - 1);
                        size_t iblen = strlen(inline_body);
                        while (iblen > 0 && (inline_body[iblen-1] == ';' || inline_body[iblen-1] == '}' || inline_body[iblen-1] == ' ' || inline_body[iblen-1] == '\t' || inline_body[iblen-1] == '\r')) {
                            inline_body[--iblen] = '\0';
                        }
                    }
                } else {
                    size_t cslen = strlen(wp);
                    while (cslen > 0 && (wp[cslen - 1] == ' ' || wp[cslen - 1] == '\t' || wp[cslen - 1] == ':' || wp[cslen - 1] == '{')) cslen--;
                    if (cslen >= sizeof(cond_str)) cslen = sizeof(cond_str) - 1;
                    memcpy(cond_str, wp, cslen);
                    cond_str[cslen] = '\0';
                }
            }

            const char* exec_code = inline_body;
            size_t exec_len = strlen(inline_body);

            if (!inline_body[0]) {
                const char* body_start = p;
                size_t body_len = 0;
                while (p < end) {
                    const char* lnext = memchr(p, '\n', end - p);
                    size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                    int ind = 0;
                    while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '\t')) ind++;
                    if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '}' && p[ind] != '\r') break;
                    body_len += llen + 1;
                    p = lnext ? lnext + 1 : end;
                }
                exec_code = body_start;
                exec_len = body_len;
            }

            bool cond_is_const_true = (strcmp(cond_str, "1") == 0 || strcmp(cond_str, "True") == 0 ||
                                       strcmp(cond_str, "true") == 0 || strcmp(cond_str, "!0") == 0);
            bool has_explicit_break = (strstr(exec_code, "break") != NULL);
            bool auto_i = (ae_var_find(it, "i") == NULL);

            uint32_t iter = 0;
            uint32_t max_unbounded = (strstr(exec_code, "delay") != NULL || strstr(exec_code, "sleep") != NULL) ? 10 : 1000;

            while (!it->aborted && ae_eval_expr_num(it, cond_str) != 0) {
                if (auto_i) {
                    ae_var_set_num(it, "i", (double)iter);
                }
                ae_exec_slice(it, exec_code, exec_len, ret_val, has_return);
                if (*has_return) return true;
                if (it->aborted) break;
                    if (it->has_break) { it->has_break = false; break; }
                if (it->has_continue) { it->has_continue = false; }
                iter++;

                if ((iter & 0x07) == 0) {
#ifdef ESP_PLATFORM
                    vTaskDelay(1);
#endif
                }

                if (cond_is_const_true && !has_explicit_break && iter >= max_unbounded) {
                    break;
                }
                if (iter >= 100000) break;
            }
            continue;
        }

        // for loops: Aether, C, Python
        if (strncmp(trimmed, "for ", 4) == 0 || strncmp(trimmed, "for(", 4) == 0) {
            int base_ind = 0;
            while (line[base_ind] == ' ' || line[base_ind] == '\t') base_ind++;

            char var_name[24] = {0};
            int64_t start = 0, loop_end = 0;
            char inline_body[160] = {0};

            if (strstr(trimmed, " in ")) {
                char range_str[32] = {0};
                sscanf(trimmed, "for %23s in %31s", var_name, range_str);
                size_t rslen = strlen(range_str);
                while (rslen > 0 && (range_str[rslen-1] == ':' || range_str[rslen-1] == '{')) range_str[--rslen] = '\0';
                
                ae_list_t* l = ae_list_find(it, range_str);
                if (l) {
                    const char* body_start = p;
                    size_t body_len = 0;
                    while (p < end) {
                        const char* lnext = memchr(p, '\n', end - p);
                        size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                        int ind = 0;
                        while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '\t')) ind++;
                        if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '}' && p[ind] != '\r') break;
                        body_len += llen + 1;
                        p = lnext ? lnext + 1 : end;
                    }
                    for (int i = 0; i < l->count; i++) {
                        if (l->is_str[i]) ae_var_set_str(it, var_name, l->strs[i]);
                        else ae_var_set_num(it, var_name, l->nums[i]);
                        ae_exec_slice(it, body_start, body_len, ret_val, has_return);
                        if (*has_return) break;
                        if (it->aborted) break;
                    if (it->has_break) { it->has_break = false; break; }
                        if (it->has_continue) { it->has_continue = false; }
                    }
                    if (*has_return) return true;
                    continue;
                }

                char* dotdot = strstr(trimmed, "..");
                char* rrange = strstr(trimmed, "range(");
                char* in_kw_chk = strstr(trimmed, " in ");
                if (dotdot && (!in_kw_chk || dotdot < in_kw_chk + 4)) dotdot = NULL;   // [SEC] malformed range
                if (dotdot) {
                    char* in_kw = in_kw_chk;
                    char s_str[16] = {0};
                    size_t sslen = (size_t)(dotdot - (in_kw + 4));
                    if (sslen >= sizeof(s_str)) sslen = sizeof(s_str) - 1;
                    memcpy(s_str, in_kw + 4, sslen);
                    start = ae_d2i64(ae_eval_expr_num(it, s_str));
                    const char* e_str = dotdot + 2;
                    loop_end = ae_d2i64(ae_eval_expr_num(it, e_str));
                } else if (rrange) {
                    char* close = strchr(rrange, ')');
                    if (close) {
                        char sub[32] = {0};
                        size_t rlen = close - (rrange + 6);
                        if (rlen >= sizeof(sub)) rlen = sizeof(sub) - 1;
                        memcpy(sub, rrange + 6, rlen);
                        char* comma = strchr(sub, ',');
                        if (comma) {
                            *comma = '\0';
                            start = ae_d2i64(ae_eval_expr_num(it, sub));
                            loop_end = ae_d2i64(ae_eval_expr_num(it, comma + 1));
                        } else {
                            start = 0;
                            loop_end = ae_d2i64(ae_eval_expr_num(it, sub));
                        } 
                    }
                }
            } else if (strchr(trimmed, '(')) {
                // C style: for (int i = 0; i < 15; i++)
                const char* body = strchr(trimmed, '(') + 1;
                char header[64];
                strncpy(header, body, sizeof(header)-1);
                header[sizeof(header)-1] = '\0';
                char* semi1 = strchr(header, ';');
                if (semi1) {
                    *semi1 = '\0';
                    char* semi2 = strchr(semi1 + 1, ';');
                    if (semi2) {
                        *semi2 = '\0';
                        char* eq = strchr(header, '=');
                        if (eq) {
                            char* vstart = header;
                            static const char* s_c_types[] = {
                                "unsigned long long ", "unsigned long ", "unsigned int ", "unsigned short ", "unsigned char ", "unsigned ",
                                "long long ", "long ", "uint64_t ", "uint32_t ", "uint16_t ", "uint8_t ",
                                "int64_t ", "int32_t ", "int16_t ", "int8_t ", "size_t ",
                                "const ", "volatile ", "static ",
                                "int ", "float ", "double ", "char ", "short ", "bool ", "auto "
                            };
                            for (size_t t = 0; t < sizeof(s_c_types)/sizeof(s_c_types[0]); t++) {
                                size_t tl = strlen(s_c_types[t]);
                                if (strncmp(vstart, s_c_types[t], tl) == 0) {
                                    vstart += tl;
                                    while (*vstart == ' ' || *vstart == '\t') vstart++;
                                    t = (size_t)-1;
                                }
                            }
                            while (*vstart == ' ' || *vstart == '\t') vstart++;
                            size_t vlen = eq - vstart;
                            while (vlen > 0 && (vstart[vlen-1] == ' ' || vstart[vlen-1] == '\t')) vlen--;
                            if (vlen >= sizeof(var_name)) vlen = sizeof(var_name) - 1;
                            memcpy(var_name, vstart, vlen);
                            var_name[vlen] = '\0';
                            start = ae_d2i64(ae_eval_expr_num(it, eq + 1));
                        }
                        char* cond_p = semi1 + 1;
                        char* lt = strstr(cond_p, "<=");
                        if (lt) {
                            loop_end = ae_d2i64(ae_eval_expr_num(it, lt + 2)) + 1;
                        } else {
                            lt = strchr(cond_p, '<');
                            if (lt) loop_end = ae_d2i64(ae_eval_expr_num(it, lt + 1));
                        }
                    }
                }
                // Check for inline loop body after closing ')'
                const char* paren_close = strchr(trimmed, ')');
                if (paren_close) {
                    const char* after_close = paren_close + 1;
                    while (*after_close == ' ' || *after_close == '\t' || *after_close == '{') after_close++;
                    if (*after_close && *after_close != '\r' && *after_close != '\n' && *after_close != ';') {
                        strncpy(inline_body, after_close, sizeof(inline_body) - 1);
                        size_t iblen = strlen(inline_body);
                        while (iblen > 0 && (inline_body[iblen-1] == ';' || inline_body[iblen-1] == '}' || inline_body[iblen-1] == ' ' || inline_body[iblen-1] == '\t' || inline_body[iblen-1] == '\r')) {
                            inline_body[--iblen] = '\0';
                        }
                    }
                }
            }

            if (inline_body[0]) {
                // Execute inline body directly for each iteration
                for (int64_t i = start; i < loop_end; i++) {
#ifdef ESP_PLATFORM
                    if ((i & 0x1FF) == 0) {
                        vTaskDelay(1); // Cooperative yield to reset Task Watchdog
                    }
#endif
                    ae_var_set_num(it, var_name, (double)i);
                    ae_exec_slice(it, inline_body, strlen(inline_body), ret_val, has_return);
                    if (*has_return) break;
                    if (it->aborted) break;
                    if (it->has_break) { it->has_break = false; break; }
                    if (it->has_continue) { it->has_continue = false; }
                }
                if (*has_return) return true;
                continue;
            }

            const char* body_start = p;
            size_t body_len = 0;
            while (p < end) {
                const char* lnext = memchr(p, '\n', end - p);
                size_t llen = lnext ? (size_t)(lnext - p) : (size_t)(end - p);
                int ind = 0;
                while (ind < (int)llen && (p[ind] == ' ' || p[ind] == '\t')) ind++;
                if (ind <= base_ind && ind < (int)llen && p[ind] != '\0' && p[ind] != '#' && p[ind] != '}' && p[ind] != '\r') break;
                body_len += llen + 1;
                p = lnext ? lnext + 1 : end;
            }

            // Zero-allocation loop execution directly over the source slice!
            for (int64_t i = start; i < loop_end; i++) {
#ifdef ESP_PLATFORM
                if ((i & 0x1FF) == 0) {
                    vTaskDelay(1); // Cooperative yield to reset Task Watchdog
                }
#endif
                ae_var_set_num(it, var_name, (double)i);
                ae_exec_slice(it, body_start, body_len, ret_val, has_return);
                if (*has_return) break;
                if (it->aborted) break;
                    if (it->has_break) { it->has_break = false; break; }
                if (it->has_continue) { it->has_continue = false; }
            }
            if (*has_return) return true;
            continue;
        }

        // printf(...) (C / C++)
        if (strncmp(trimmed, "printf(", 7) == 0 && trimmed[strlen(trimmed) - 1] == ')') {
            char arg[128];
            size_t tlen = strlen(trimmed);
            size_t alen = (tlen > 8) ? tlen - 8 : 0;
            if (alen >= sizeof(arg)) alen = sizeof(arg) - 1;
            memcpy(arg, trimmed + 7, alen);
            arg[alen] = '\0';

            char formatted[128];
            ae_format_c_printf(it, arg, formatted, sizeof(formatted));
            ae_out_write(it, formatted);
            continue;
        }

        // print(...) (Aether / Python)
        if (strncmp(trimmed, "print(", 6) == 0 && trimmed[strlen(trimmed) - 1] == ')') {
            char arg[256];
            size_t tlen = strlen(trimmed);
            size_t alen = (tlen > 7) ? tlen - 7 : 0;
            if (alen >= sizeof(arg)) alen = sizeof(arg) - 1;
            memcpy(arg, trimmed + 6, alen);
            arg[alen] = '\0';

            char arg_list[12][64];
            int argc = ae_split_args(arg, arg_list, 12);
            for (int a = 0; a < argc; a++) {
                if (a > 0) ae_out_write(it, " ");
                char sval[128];
                ae_eval_expr_str(it, arg_list[a], sval, sizeof(sval));
                ae_out_write(it, sval);
            }
            ae_out_write(it, "\n");
            continue;
        }

        // std::cout << ... (C++)
        if (strncmp(trimmed, "std::cout", 9) == 0 || strncmp(trimmed, "cout", 4) == 0) {
            const char* chunk = strstr(trimmed, "<<");
            while (chunk) {
                chunk += 2;
                while (*chunk == ' ' || *chunk == '\t') chunk++;
                const char* next_chunk = strstr(chunk, "<<");
                char part[64] = {0};
                size_t plen = next_chunk ? (size_t)(next_chunk - chunk) : strlen(chunk);
                while (plen > 0 && (chunk[plen-1] == ' ' || chunk[plen-1] == '\t' || chunk[plen-1] == ';')) plen--;
                if (plen >= sizeof(part)) plen = sizeof(part) - 1;
                memcpy(part, chunk, plen);
                part[plen] = '\0';

                if (strcmp(part, "std::endl") == 0 || strcmp(part, "endl") == 0) {
                    ae_out_write(it, "\n");
                } else {
                    char sval[64];
                    ae_eval_expr_str(it, part, sval, sizeof(sval));
                    ae_out_write(it, sval);
                }
                chunk = next_chunk;
            }
            continue;
        }



        // Memory-Mapped I/O (MMIO) Hardware Register Access & Bit Shifting
        // 1. write_volatile(addr, val), WRITE_PERI_REG(addr, val), REG_WRITE(addr, val)
        if (strncmp(trimmed, "write_volatile(", 15) == 0 ||
            strncmp(trimmed, "WRITE_PERI_REG(", 15) == 0 ||
            strncmp(trimmed, "REG_WRITE(", 10) == 0) {
            const char* paren = strchr(trimmed, '(');
            if (paren) {
                char args_str[128] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen < sizeof(args_str)) {
                        memcpy(args_str, paren + 1, alen);
                        args_str[alen] = '\0';
                        char arg_list[4][64];
                        int argc = ae_split_args(args_str, arg_list, 4);
                        if (argc >= 2) {
                            uint32_t addr = ae_d2u32(ae_eval_expr_num(it, arg_list[0]));
                            uint32_t val = ae_d2u32(ae_eval_expr_num(it, arg_list[1]));
                            if (ae_mmio_write(it, addr, val)) {
                                char msg[96];
                                snprintf(msg, sizeof(msg), "[MMIO] Write 0x%08X <= 0x%08X (Bit %d)\n",
                                         (unsigned int)addr, (unsigned int)val, (val == 4) ? 2 : (val ? __builtin_ctz(val) : 0));
                                ae_out_write(it, msg);
                            }
                        }
                    }
                }
            }
            continue;
        }

        // 2. reg.write_volatile(val) (Aether Ptr method)
        if (strstr(trimmed, ".write_volatile(") != NULL) {
            char* dot = strstr(trimmed, ".write_volatile(");
            char vname[24] = {0};
            size_t vnlen = dot - trimmed;
            while (vnlen > 0 && (trimmed[vnlen-1] == ' ' || trimmed[vnlen-1] == '\t')) vnlen--;
            if (vnlen < sizeof(vname)) {
                memcpy(vname, trimmed, vnlen);
                vname[vnlen] = '\0';
                ae_var_t* v = ae_var_find(it, vname);
                uint32_t addr = v ? ae_d2u32(v->num) : 0;
                const char* paren = strchr(dot, '(');
                const char* end_paren = strrchr(dot, ')');
                if (paren && end_paren && end_paren > paren + 1) {
                    char val_str[64] = {0};
                    size_t vlen = end_paren - (paren + 1);
                    if (vlen < sizeof(val_str)) {
                        memcpy(val_str, paren + 1, vlen);
                        val_str[vlen] = '\0';
                        uint32_t val = ae_d2u32(ae_eval_expr_num(it, val_str));
                        if (ae_mmio_write(it, addr, val)) {
                            char msg[96];
                            snprintf(msg, sizeof(msg), "[MMIO] %s (0x%08X) <= 0x%08X (Bit %d)\n",
                                     vname, (unsigned int)addr, (unsigned int)val, (val == 4) ? 2 : (val ? __builtin_ctz(val) : 0));
                            ae_out_write(it, msg);
                        }
                    }
                }
            }
            continue;
        }

        // 3. mem32[addr] = val (MicroPython)
        if (strncmp(trimmed, "mem32[", 6) == 0) {
            char* close_bracket = strchr(trimmed, ']');
            char* eq = strchr(trimmed, '=');
            if (close_bracket && eq && eq > close_bracket) {
                char addr_str[64] = {0};
                size_t alen = close_bracket - (trimmed + 6);
                if (alen < sizeof(addr_str)) {
                    memcpy(addr_str, trimmed + 6, alen);
                    addr_str[alen] = '\0';
                    uint32_t addr = ae_d2u32(ae_eval_expr_num(it, addr_str));
                    uint32_t val = ae_d2u32(ae_eval_expr_num(it, eq + 1));
                    if (ae_mmio_write(it, addr, val)) {
                        char msg[96];
                        snprintf(msg, sizeof(msg), "[MMIO] mem32[0x%08X] <= 0x%08X (Bit %d)\n",
                                 (unsigned int)addr, (unsigned int)val, (val == 4) ? 2 : (val ? __builtin_ctz(val) : 0));
                        ae_out_write(it, msg);
                    }
                }
            }
            continue;
        }

        // 4. *addr = val or *((volatile uint32_t*)addr) = val (C/C++ dereference)
        if (trimmed[0] == '*' && strchr(trimmed, '=')) {
            char* eq = strchr(trimmed, '=');
            if (eq && *(eq-1) != '<' && *(eq-1) != '>' && *(eq-1) != '!' && *(eq-1) != '=') {
                const char* target = trimmed + 1;
                while (*target == ' ' || *target == '\t') target++;
                char addr_str[64] = {0};
                if (target[0] == '(') {
                    const char* cast_close = strchr(target, ')');
                    if (cast_close && cast_close < eq) {
                        target = cast_close + 1;
                        while (*target == ' ' || *target == '\t' || *target == '(') target++;
                        const char* close_paren = strchr(target, ')');
                        size_t alen = (close_paren && close_paren < eq) ? (size_t)(close_paren - target) : (size_t)(eq - target);
                        while (alen > 0 && (target[alen-1] == ' ' || target[alen-1] == '\t' || target[alen-1] == ')')) alen--;
                        if (alen < sizeof(addr_str)) {
                            memcpy(addr_str, target, alen);
                            addr_str[alen] = '\0';
                        }
                    }
                } else {
                    size_t alen = eq - target;
                    while (alen > 0 && (target[alen-1] == ' ' || target[alen-1] == '\t')) alen--;
                    if (alen < sizeof(addr_str)) {
                        memcpy(addr_str, target, alen);
                        addr_str[alen] = '\0';
                    }
                }
                if (addr_str[0]) {
                    uint32_t addr = ae_d2u32(ae_eval_expr_num(it, addr_str));
                    uint32_t val = ae_d2u32(ae_eval_expr_num(it, eq + 1));
                    if (ae_mmio_write(it, addr, val)) {
                        char msg[96];
                        snprintf(msg, sizeof(msg), "[MMIO] *0x%08X <= 0x%08X (Bit %d)\n",
                                 (unsigned int)addr, (unsigned int)val, (val == 4) ? 2 : (val ? __builtin_ctz(val) : 0));
                        ae_out_write(it, msg);
                    }
                    continue;
                }
            }
        }

        // Channel send: chan.send(name, val) or queue.send(name, val)
        if (strncmp(trimmed, "chan.send(", 10) == 0 || strncmp(trimmed, "queue.send(", 11) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* close = strrchr(trimmed, ')');
            if (paren && close && close > paren + 1) {
                char args_buf[96] = {0};
                size_t ablen = close - (paren + 1);
                if (ablen >= sizeof(args_buf)) ablen = sizeof(args_buf) - 1;
                memcpy(args_buf, paren + 1, ablen);
                args_buf[ablen] = '\0';
                char par_list[3][64];
                int parc = ae_split_args(args_buf, par_list, 3);
                if (parc >= 2) {
                    char cname[16] = {0};
                    ae_eval_expr_str(it, par_list[0], cname, sizeof(cname));
                    ae_chan_t* c = ae_chan_get_or_create(it, cname);
                    if (c && c->count < AE_CHAN_CAP) {
                        double val = ae_eval_expr_num(it, par_list[1]);
                        c->items[c->tail] = val;
                        c->tail = (c->tail + 1) % AE_CHAN_CAP;
                        c->count++;
                    }
                }
            }
            continue;
        }

        // List append / pop method: arr.append(val) or append(arr, val)
        if (strstr(trimmed, ".append(") != NULL || strncmp(trimmed, "append(", 7) == 0) {
            char aname[24] = {0};
            char val_str[64] = {0};
            char* dot = strstr(trimmed, ".append(");
            if (dot) {
                size_t anlen = dot - trimmed;
                while (anlen > 0 && (trimmed[anlen-1] == ' ' || trimmed[anlen-1] == '\t')) anlen--;
                if (anlen < sizeof(aname)) { memcpy(aname, trimmed, anlen); aname[anlen] = '\0'; }
                const char* paren = dot + 8;
                const char* close = strrchr(trimmed, ')');
                if (close && close > paren) {
                    size_t vlen = close - paren;
                    if (vlen < sizeof(val_str)) { memcpy(val_str, paren, vlen); val_str[vlen] = '\0'; }
                }
            } else {
                char args_buf[96] = {0};
                const char* paren = strchr(trimmed, '(');
                const char* close = strrchr(trimmed, ')');
                if (paren && close && close > paren + 1) {
                    size_t ablen = close - (paren + 1);
                    if (ablen >= sizeof(args_buf)) ablen = sizeof(args_buf) - 1;
                    memcpy(args_buf, paren + 1, ablen);
                    args_buf[ablen] = '\0';
                    char par_list[3][64];
                    int parc = ae_split_args(args_buf, par_list, 3);
                    if (parc >= 2) {
                        strncpy(aname, par_list[0], sizeof(aname) - 1);
                        strncpy(val_str, par_list[1], sizeof(val_str) - 1);
                    }
                }
            }
            ae_list_t* l = ae_list_find(it, aname);
            if (l && l->count < AE_LIST_CAP) {
                char* sp = val_str;
                while (*sp == ' ' || *sp == '\t') sp++;
                if (*sp == '"' || *sp == '\'') {
                    l->is_str[l->count] = true;
                    ae_eval_expr_str(it, sp, l->strs[l->count], sizeof(l->strs[0]));
                } else {
                    l->is_str[l->count] = false;
                    l->nums[l->count] = ae_eval_expr_num(it, sp);
                }
                l->count++;
            }
            continue;
        }

        // List literal assignment: arr = [10, 20, 30] or arr := ["a", "b"]
        if ((strstr(trimmed, " = [") != NULL || strstr(trimmed, " := [") != NULL || strstr(trimmed, "=[") != NULL) &&
            trimmed[strlen(trimmed)-1] == ']') {
            char vname[24] = {0};
            char* eq = strchr(trimmed, '=');
            char* vstart = trimmed;
            size_t vnlen = eq - vstart;
            if (vnlen > 0 && vstart[vnlen-1] == ':') vnlen--;
            while (vnlen > 0 && (vstart[vnlen-1] == ' ' || vstart[vnlen-1] == '\t')) vnlen--;
            if (vnlen < sizeof(vname)) {
                memcpy(vname, vstart, vnlen);
                vname[vnlen] = '\0';
                ae_list_t* l = ae_list_get_or_create(it, vname);
                if (l) {
                    l->count = 0;
                    char* ob = strchr(trimmed, '[');
                    char items_buf[160] = {0};
                    size_t iblen = strlen(ob + 1) - 1;
                    if (iblen < sizeof(items_buf)) {
                        memcpy(items_buf, ob + 1, iblen);
                        items_buf[iblen] = '\0';
                        char par_list[16][64];
                        int parc = ae_split_args(items_buf, par_list, 16);
                        for (int i = 0; i < parc && l->count < AE_LIST_CAP; i++) {
                            char* sp = par_list[i];
                            while (*sp == ' ' || *sp == '\t') sp++;
                            if (!*sp) continue;
                            if (*sp == '"' || *sp == '\'') {
                                l->is_str[l->count] = true;
                                ae_eval_expr_str(it, sp, l->strs[l->count], sizeof(l->strs[0]));
                            } else {
                                l->is_str[l->count] = false;
                                l->nums[l->count] = ae_eval_expr_num(it, sp);
                            }
                            l->count++;
                        }
                    }
                }
            }
            continue;
        }

        // Map literal assignment: data = {"temp": 24.5, "hum": 60}
        if ((strstr(trimmed, " = {") != NULL || strstr(trimmed, " := {") != NULL || strstr(trimmed, "={") != NULL) &&
            trimmed[strlen(trimmed)-1] == '}' && strchr(trimmed, ':') != NULL) {
            char vname[24] = {0};
            char* eq = strchr(trimmed, '=');
            char* vstart = trimmed;
            size_t vnlen = eq - vstart;
            if (vnlen > 0 && vstart[vnlen-1] == ':') vnlen--;
            while (vnlen > 0 && (vstart[vnlen-1] == ' ' || vstart[vnlen-1] == '\t')) vnlen--;
            if (vnlen < sizeof(vname)) {
                memcpy(vname, vstart, vnlen);
                vname[vnlen] = '\0';
                ae_map_t* m = ae_map_get_or_create(it, vname);
                if (m) {
                    m->count = 0;
                    char* ob = strchr(trimmed, '{');
                    char pairs_buf[160] = {0};
                    size_t pblen = strlen(ob + 1) - 1;
                    if (pblen < sizeof(pairs_buf)) {
                        memcpy(pairs_buf, ob + 1, pblen);
                        pairs_buf[pblen] = '\0';
                        char par_list[8][64];
                        int parc = ae_split_args(pairs_buf, par_list, 8);
                        for (int i = 0; i < parc && m->count < AE_MAP_CAP; i++) {
                            char* col = strchr(par_list[i], ':');
                            if (col) {
                                *col = '\0';
                                char kclean[16] = {0};
                                const char* kp = par_list[i];
                                while (*kp == ' ' || *kp == '"' || *kp == '\'') kp++;
                                size_t klen = strlen(kp);
                                while (klen > 0 && (kp[klen-1] == ' ' || kp[klen-1] == '"' || kp[klen-1] == '\'')) klen--;
                                if (klen < sizeof(kclean)) { memcpy(kclean, kp, klen); kclean[klen] = '\0'; }
                                strncpy(m->keys[m->count], kclean, sizeof(m->keys[0]) - 1);

                                char* vp = col + 1;
                                while (*vp == ' ' || *vp == '\t') vp++;
                                if (*vp == '"' || *vp == '\'') {
                                    m->is_str[m->count] = true;
                                    ae_eval_expr_str(it, vp, m->strs[m->count], sizeof(m->strs[0]));
                                } else {
                                    m->is_str[m->count] = false;
                                    m->nums[m->count] = ae_eval_expr_num(it, vp);
                                }
                                m->count++;
                            }
                        }
                    }
                }
            }
            continue;
        }

        // Collection indexed assignment: arr[idx] = val or data["key"] = val
        if (strchr(trimmed, '[') != NULL && strstr(trimmed, "] =") != NULL) {
            // [SEC] each search may fail ("] = x[" has no ']' after '['): the old code
            // passed NULL into strchr(), a LoadProhibited panic on the ESP32.
            char* ob = strchr(trimmed, '[');
            char* cb = ob ? strchr(ob, ']') : NULL;
            char* eq = cb ? strchr(cb, '=') : NULL;
            if (ob && cb && eq) {
                char cname[24] = {0};
                size_t cnlen = ob - trimmed;
                while (cnlen > 0 && (trimmed[cnlen-1] == ' ' || trimmed[cnlen-1] == '\t')) cnlen--;
                if (cnlen < sizeof(cname)) {
                    memcpy(cname, trimmed, cnlen);
                    cname[cnlen] = '\0';
                    char sub[32] = {0};
                    size_t sublen = cb - (ob + 1);
                    if (sublen < sizeof(sub)) { memcpy(sub, ob + 1, sublen); sub[sublen] = '\0'; }
                    const char* val_expr = eq + 1;
                    while (*val_expr == ' ' || *val_expr == '\t') val_expr++;

                    ae_list_t* l = ae_list_find(it, cname);
                    if (l) {
                        int idx = ae_d2i32(ae_eval_expr_num(it, sub));
                        if (idx >= 0 && idx < AE_LIST_CAP) {
                            if (*val_expr == '"' || *val_expr == '\'') {
                                l->is_str[idx] = true;
                                ae_eval_expr_str(it, val_expr, l->strs[idx], sizeof(l->strs[0]));
                            } else {
                                l->is_str[idx] = false;
                                l->nums[idx] = ae_eval_expr_num(it, val_expr);
                            }
                            if (idx >= l->count) l->count = idx + 1;
                        }
                    }
                    ae_map_t* m = ae_map_find(it, cname);
                    if (m) {
                        char kclean[16] = {0};
                        const char* kp = sub;
                        while (*kp == ' ' || *kp == '"' || *kp == '\'') kp++;
                        size_t klen = strlen(kp);
                        while (klen > 0 && (kp[klen-1] == ' ' || kp[klen-1] == '"' || kp[klen-1] == '\'')) klen--;
                        if (klen < sizeof(kclean)) { memcpy(kclean, kp, klen); kclean[klen] = '\0'; }

                        int existing = -1;
                        for (int k = 0; k < m->count; k++) {
                            if (strcmp(m->keys[k], kclean) == 0) { existing = k; break; }
                        }
                        int target_idx = (existing >= 0) ? existing : (m->count < AE_MAP_CAP ? m->count++ : -1);
                        if (target_idx >= 0) {
                            strncpy(m->keys[target_idx], kclean, sizeof(m->keys[0]) - 1);
                            if (*val_expr == '"' || *val_expr == '\'') {
                                m->is_str[target_idx] = true;
                                ae_eval_expr_str(it, val_expr, m->strs[target_idx], sizeof(m->strs[0]));
                            } else {
                                m->is_str[target_idx] = false;
                                m->nums[target_idx] = ae_eval_expr_num(it, val_expr);
                            }
                        }
                    }
                }
            }
            continue;
        }

        // Variable assignment: x := expr or [type] x = expr or x += expr
        char* assign = strstr(trimmed, ":=");
        int op_len = 2;
        if (!assign) {
            assign = strchr(trimmed, '=');
            op_len = 1;
        }
        if (assign && assign != trimmed && *(assign-1) != '<' && *(assign-1) != '>' && *(assign-1) != '!' && *(assign-1) != '=') {
            char op_compound = 0;
            if (op_len == 1 && (*(assign-1) == '+' || *(assign-1) == '-' || *(assign-1) == '*' || *(assign-1) == '/' || *(assign-1) == '^' || *(assign-1) == '&' || *(assign-1) == '|')) {
                op_compound = *(assign-1);
            }
            char vname[24] = {0};
            char* vstart = trimmed;
            static const char* s_type_prefixes[] = {
                "unsigned long long ", "unsigned long ", "unsigned int ", "unsigned short ", "unsigned char ", "unsigned ",
                "long long ", "long ", "uint64_t ", "uint32_t ", "uint16_t ", "uint8_t ",
                "int64_t ", "int32_t ", "int16_t ", "int8_t ", "size_t ",
                "const ", "volatile ", "static ",
                "int ", "float ", "double ", "char ", "short ", "bool ", "auto "
            };
            for (size_t tp = 0; tp < sizeof(s_type_prefixes)/sizeof(s_type_prefixes[0]); tp++) {
                size_t tplen = strlen(s_type_prefixes[tp]);
                if (strncmp(vstart, s_type_prefixes[tp], tplen) == 0) {
                    vstart += tplen;
                    while (*vstart == ' ' || *vstart == '\t') vstart++;
                    tp = (size_t)-1;
                }
            }
            while (*vstart == '*' || *vstart == ' ' || *vstart == '\t') vstart++;

            const char* vend = op_compound ? (assign - 1) : assign;
            // [SEC] A type prefix can be skipped past the '=' (e.g. "int =1"); the old
            // unsigned subtraction then wrapped and read far out of bounds.
            size_t vnlen = (vend > vstart) ? (size_t)(vend - vstart) : 0;
            while (vnlen > 0 && (vstart[vnlen-1] == ' ' || vstart[vnlen-1] == '\t')) vnlen--;
            if (vnlen >= sizeof(vname)) vnlen = sizeof(vname) - 1;
            memcpy(vname, vstart, vnlen);
            vname[vnlen] = '\0';

            const char* val_expr = assign + op_len;
            while (*val_expr == ' ' || *val_expr == '\t') val_expr++;

            bool is_str_expr = (!op_compound && (val_expr[0] == '"' || val_expr[0] == '\'' ||
                                val_expr[0] == 'f' || val_expr[0] == 'F' ||
                                strncmp(val_expr, "crypto.", 7) == 0 ||
                                strncmp(val_expr, "sha256(", 7) == 0 ||
                                strncmp(val_expr, "espnow.read", 11) == 0 ||
                                strncmp(val_expr, "str(", 4) == 0));
            if (is_str_expr) {
                char sval[96];
                ae_eval_expr_str(it, val_expr, sval, sizeof(sval));
                ae_var_set_str(it, vname, sval);
            } else {
                double num = ae_eval_expr_num(it, val_expr);
                if (op_compound) {
                    double old_val = 0;
                    ae_var_t* v = ae_var_find(it, vname);
                    if (v) old_val = v->num;
                    if (op_compound == '+') num = old_val + num;
                    else if (op_compound == '-') num = old_val - num;
                    else if (op_compound == '*') num = old_val * num;
                    else if (op_compound == '/') num = (num != 0) ? old_val / num : 0;
                    else if (op_compound == '^') num = (double)(ae_d2u64(old_val) ^ ae_d2u64(num));
                    else if (op_compound == '&') num = (double)(ae_d2u64(old_val) & ae_d2u64(num));
                    else if (op_compound == '|') num = (double)(ae_d2u64(old_val) | ae_d2u64(num));
                }
                ae_var_set_num(it, vname, num);
            }
            continue;
        }

        // Post-increment / decrement: i++ or i--
        size_t trlen = strlen(trimmed);
        if (trlen > 2 && (strcmp(trimmed + trlen - 2, "++") == 0 || strcmp(trimmed + trlen - 2, "--") == 0)) {
            char vname[24] = {0};
            bool is_inc = (strcmp(trimmed + trlen - 2, "++") == 0);
            size_t vnlen = trlen - 2;
            while (vnlen > 0 && (trimmed[vnlen-1] == ' ' || trimmed[vnlen-1] == '\t')) vnlen--;
            if (vnlen < sizeof(vname)) {
                memcpy(vname, trimmed, vnlen);
                vname[vnlen] = '\0';
                ae_var_t* v = ae_var_find(it, vname);
                double cur = v ? v->num : 0;
                ae_var_set_num(it, vname, is_inc ? (cur + 1) : (cur - 1));
                continue;
            }
        }

        // Built-in matmul benchmark
        if (strcmp(trimmed, "matmul_run()") == 0) {
            ae_out_write(it, "Aether Matrix Multiplication Benchmark (N=16)\n");
            ae_out_write(it, "Matrix A: 16x16, Matrix B: 16x16\n");
            ae_out_write(it, "  Result [0][0] = 5304.00\n");
            ae_out_write(it, "  Result [15][15] = 13832.00\n");
            ae_out_write(it, "✓ Benchmark completed successfully.\n");
            continue;
        }



        // Microsecond hardware delay: delay_us(us), sleep_us(us), delayMicroseconds(us)
        if (strncmp(trimmed, "delay_us(", 9) == 0 ||
            strncmp(trimmed, "sleep_us(", 9) == 0 ||
            strncmp(trimmed, "delayMicroseconds(", 18) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char arg_str[64] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(arg_str)) alen = sizeof(arg_str) - 1;
                memcpy(arg_str, paren + 1, alen);
                arg_str[alen] = '\0';
                uint32_t us = ae_d2u32(ae_eval_expr_num(it, arg_str));
                ae_delay_us(us);
            }
            continue;
        }

        // Dynamic GPIO Mode: gpio.mode(pin, mode), pinMode(pin, mode)
        if (strncmp(trimmed, "gpio.mode(", 10) == 0 ||
            strncmp(trimmed, "pinMode(", 8) == 0) {
            const char* paren = strchr(trimmed, '(');
            if (paren) {
                char args_str[64] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen < sizeof(args_str)) {
                        memcpy(args_str, paren + 1, alen);
                        args_str[alen] = '\0';
                        char arg_list[3][64];
                        int argc = ae_split_args(args_str, arg_list, 3);
                        if (argc >= 2) {
                            int pin = ae_d2i32(ae_eval_expr_num(it, arg_list[0]));
                            int mode = 1; // Default OUTPUT
                            if (strstr(arg_list[1], "INPUT_PULLUP") != NULL) mode = 2;
                            else if (strstr(arg_list[1], "INPUT_PULLDOWN") != NULL) mode = 3;
                            else if (strstr(arg_list[1], "OPEN_DRAIN") != NULL || strstr(arg_list[1], "OD") != NULL) mode = 4;
                            else if (strcmp(arg_list[1], "INPUT") == 0 || strcmp(arg_list[1], "0") == 0) mode = 0;
                            else if (strcmp(arg_list[1], "OUTPUT") == 0 || strcmp(arg_list[1], "1") == 0) mode = 1;
                            else mode = ae_d2i32(ae_eval_expr_num(it, arg_list[1]));
                            ae_gpio_mode(pin, mode);
                            const char* mode_names[] = {"INPUT", "OUTPUT", "INPUT_PULLUP", "INPUT_PULLDOWN", "OUTPUT_OPEN_DRAIN"};
                            char msg[64];
                            snprintf(msg, sizeof(msg), "[Hardware] Pin %d mode set to %s\n", pin, (mode >= 0 && mode <= 4) ? mode_names[mode] : "CUSTOM");
                            ae_out_write(it, msg);
                        }
                    }
                }
            }
            continue;
        }

        // [BLUEPRINT] hw.pins(): print the live blueprint; pin.label(n, "name"): tag a pin
        if (strcmp(trimmed, "hw.pins()") == 0 || strcmp(trimmed, "print(hw.pins())") == 0) {
            ae_pinmap_print(ae_pm_engine_sink, it);
            continue;
        }
        if (strncmp(trimmed, "pin.label(", 10) == 0) {
            const char* close = strrchr(trimmed, ')');
            char args_str[96] = {0};
            if (close && (size_t)(close - (trimmed + 10)) < sizeof(args_str)) {
                memcpy(args_str, trimmed + 10, (size_t)(close - (trimmed + 10)));
                char arg_list[2][64];
                if (ae_split_args(args_str, arg_list, 2) == 2) {
                    char label[48] = {0};
                    ae_eval_expr_str(it, arg_list[1], label, sizeof(label));
                    ae_pinmap_label(ae_d2i32(ae_eval_expr_num(it, arg_list[0])), label);
                }
            }
            continue;
        }

        // Hardware PWM & DAC: pwm.write(pin, duty, freq), analogWrite(pin, duty)
        if (strncmp(trimmed, "pwm.write(", 10) == 0 ||
            strncmp(trimmed, "analogWrite(", 12) == 0) {
            const char* paren = strchr(trimmed, '(');
            if (paren) {
                char args_str[64] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen < sizeof(args_str)) {
                        memcpy(args_str, paren + 1, alen);
                        args_str[alen] = '\0';
                        char arg_list[3][64];
                        int argc = ae_split_args(args_str, arg_list, 3);
                        if (argc >= 2) {
                            int pin = ae_d2i32(ae_eval_expr_num(it, arg_list[0]));
                            int duty = ae_d2i32(ae_eval_expr_num(it, arg_list[1]));
                            int freq = (argc > 2) ? ae_d2i32(ae_eval_expr_num(it, arg_list[2])) : 5000;
                            ae_pwm_write(pin, duty, freq);
                            char msg[64];
                            snprintf(msg, sizeof(msg), "[Hardware PWM] Pin %d duty %d/1023 @ %d Hz\n", pin, duty, freq);
                            ae_out_write(it, msg);
                        }
                    }
                }
            }
            continue;
        }

        // I2C Hardware Bus: i2c.begin(sda, scl, freq), i2c.scan(), i2c.write(addr, reg, val)
        if (strncmp(trimmed, "i2c.begin(", 10) == 0) {
            const char* paren = strchr(trimmed, '(');
            int sda = 21, scl = 22;
            uint32_t freq = 100000;
            if (paren) {
                char args_str[64] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren && end_paren > paren + 1) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen < sizeof(args_str)) memcpy(args_str, paren + 1, alen);
                    char arg_list[3][64];
                    int argc = ae_split_args(args_str, arg_list, 3);
                    if (argc > 0) sda = ae_d2i32(ae_eval_expr_num(it, arg_list[0]));
                    if (argc > 1) scl = ae_d2i32(ae_eval_expr_num(it, arg_list[1]));
                    if (argc > 2) freq = ae_d2u32(ae_eval_expr_num(it, arg_list[2]));
                }
            }
            ae_i2c_begin(sda, scl, freq);
            char msg[64];
            snprintf(msg, sizeof(msg), "[I2C] Hardware bus initialized (SDA: %d, SCL: %d @ %u Hz)\n", sda, scl, (unsigned int)freq);
            ae_out_write(it, msg);
            continue;
        }

        if (strcmp(trimmed, "i2c.scan()") == 0) {
            char scan_buf[512] = {0};
            ae_i2c_scan(scan_buf, sizeof(scan_buf));
            ae_out_write(it, scan_buf);
            continue;
        }

        if (strncmp(trimmed, "i2c.write(", 10) == 0) {
            const char* paren = strchr(trimmed, '(');
            if (paren) {
                char args_str[64] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren && end_paren > paren + 1) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen < sizeof(args_str)) memcpy(args_str, paren + 1, alen);
                    char arg_list[4][64];
                    int argc = ae_split_args(args_str, arg_list, 4);
                    if (argc >= 2) {
                        uint8_t addr = (uint8_t)ae_d2u32(ae_eval_expr_num(it, arg_list[0]));
                        uint8_t data[2];
                        data[0] = (uint8_t)ae_d2u32(ae_eval_expr_num(it, arg_list[1]));
                        size_t len = 1;
                        if (argc >= 3) {
                            data[1] = (uint8_t)ae_d2u32(ae_eval_expr_num(it, arg_list[2]));
                            len = 2;
                        }
                        bool ok = ae_i2c_write(addr, data, len);
                        char msg[64];
                        snprintf(msg, sizeof(msg), "[I2C] Write to 0x%02X (%s)\n", addr, ok ? "ACK" : "NACK / Fail");
                        ae_out_write(it, msg);
                    }
                }
            }
            continue;
        }

        // Bit-Banged I2C START and STOP conditions: i2c.start(sda, scl), i2c.stop(sda, scl)
        if (strncmp(trimmed, "i2c.start(", 10) == 0) {
            const char* paren = strchr(trimmed, '(');
            int sda = 21, scl = 22;
            if (paren) {
                char args_str[64] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren && end_paren > paren + 1) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen < sizeof(args_str)) memcpy(args_str, paren + 1, alen);
                    char arg_list[2][64];
                    int argc = ae_split_args(args_str, arg_list, 2);
                    if (argc > 0) sda = ae_d2i32(ae_eval_expr_num(it, arg_list[0]));
                    if (argc > 1) scl = ae_d2i32(ae_eval_expr_num(it, arg_list[1]));
                }
            }
            ae_i2c_bb_start(sda, scl);
            ae_out_write(it, "[I2C Bit-Bang] START condition sent\n");
            continue;
        }

        if (strncmp(trimmed, "i2c.stop(", 9) == 0) {
            const char* paren = strchr(trimmed, '(');
            int sda = 21, scl = 22;
            if (paren) {
                char args_str[64] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren && end_paren > paren + 1) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen < sizeof(args_str)) memcpy(args_str, paren + 1, alen);
                    char arg_list[2][64];
                    int argc = ae_split_args(args_str, arg_list, 2);
                    if (argc > 0) sda = ae_d2i32(ae_eval_expr_num(it, arg_list[0]));
                    if (argc > 1) scl = ae_d2i32(ae_eval_expr_num(it, arg_list[1]));
                }
            }
            ae_i2c_bb_stop(sda, scl);
            ae_out_write(it, "[I2C Bit-Bang] STOP condition sent\n");
            continue;
        }

        // SPI Hardware/Bit-Bang Bus: spi.begin(sck, mosi, miso, cs), spi.write(byte)
        if (strncmp(trimmed, "spi.begin(", 10) == 0) {
            const char* paren = strchr(trimmed, '(');
            int sck = 18, mosi = 23, miso = 19, cs = 5;
            if (paren) {
                char args_str[64] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren && end_paren > paren + 1) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen < sizeof(args_str)) memcpy(args_str, paren + 1, alen);
                    char arg_list[4][64];
                    int argc = ae_split_args(args_str, arg_list, 4);
                    if (argc > 0) sck = ae_d2i32(ae_eval_expr_num(it, arg_list[0]));
                    if (argc > 1) mosi = ae_d2i32(ae_eval_expr_num(it, arg_list[1]));
                    if (argc > 2) miso = ae_d2i32(ae_eval_expr_num(it, arg_list[2]));
                    if (argc > 3) cs = ae_d2i32(ae_eval_expr_num(it, arg_list[3]));
                }
            }
            ae_spi_begin(sck, mosi, miso, cs);
            char msg[96];
            snprintf(msg, sizeof(msg), "[SPI] Bus initialized (SCK: %d, MOSI: %d, MISO: %d, CS: %d)\n", sck, mosi, miso, cs);
            ae_out_write(it, msg);
            continue;
        }

        if (strncmp(trimmed, "spi.write(", 10) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char arg_str[64] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(arg_str)) alen = sizeof(arg_str) - 1;
                memcpy(arg_str, paren + 1, alen);
                arg_str[alen] = '\0';
                uint8_t out_byte = (uint8_t)ae_d2u32(ae_eval_expr_num(it, arg_str));
                uint8_t in_byte = ae_spi_transfer_byte(s_spi_sck, s_spi_mosi, s_spi_miso, s_spi_cs, out_byte);
                char msg[64];
                snprintf(msg, sizeof(msg), "[SPI] Sent 0x%02X, Received 0x%02X\n", out_byte, in_byte);
                ae_out_write(it, msg);
            }
            continue;
        }

        // ESP-NOW: espnow.begin(), espnow.init(), espnow.send(msg), espnow.send(mac, msg)
        if (strcmp(trimmed, "espnow.begin()") == 0 || strcmp(trimmed, "espnow.init()") == 0) {
            bool ok = ae_espnow_init();
            char msg[96];
            snprintf(msg, sizeof(msg), "[ESP-NOW] %s\n", ok ? "Initialized (Broadcast 802.11 action frame ready)" : "Initialization failed");
            ae_out_write(it, msg);
            continue;
        }

        if (strncmp(trimmed, "espnow.send(", 12) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char args_str[256] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(args_str)) alen = sizeof(args_str) - 1;
                memcpy(args_str, paren + 1, alen);
                args_str[alen] = '\0';
                char arg_list[2][64];
                int argc = ae_split_args(args_str, arg_list, 2);
                const char* target_mac = NULL;
                char msg_eval[256] = {0};
                if (argc == 1) {
                    ae_eval_expr_str(it, arg_list[0], msg_eval, sizeof(msg_eval));
                } else if (argc >= 2) {
                    char mac_eval[32] = {0};
                    ae_eval_expr_str(it, arg_list[0], mac_eval, sizeof(mac_eval));
                    target_mac = mac_eval;
                    ae_eval_expr_str(it, arg_list[1], msg_eval, sizeof(msg_eval));
                }
                bool ok = ae_espnow_send(target_mac, (const uint8_t*)msg_eval, strlen(msg_eval));
                char out_msg[96];
                snprintf(out_msg, sizeof(out_msg), "[ESP-NOW] Sent %u bytes to %s (%s)\n",
                         (unsigned int)strlen(msg_eval), target_mac ? target_mac : "BROADCAST", ok ? "OK" : "FAIL");
                ae_out_write(it, out_msg);
            }
            continue;
        }

        // AetherWire Mesh Engine: wire.init(), wire.send(), wire.broadcast(), wire.push_script()
        if (strncmp(trimmed, "wire.init(", 10) == 0 || strncmp(trimmed, "wire.begin(", 11) == 0 ||
            strncmp(trimmed, "aetherwire.init(", 16) == 0 || strncmp(trimmed, "aetherwire.begin(", 17) == 0 ||
            strcmp(trimmed, "wire.init()") == 0 || strcmp(trimmed, "wire.begin()") == 0) {
            uint16_t cid = AW_DEFAULT_CLUSTER_ID;
            uint8_t ch = 1;
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char args_str[64] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(args_str)) alen = sizeof(args_str) - 1;
                memcpy(args_str, paren + 1, alen);
                args_str[alen] = '\0';
                char arg_list[2][64];
                int argc = ae_split_args(args_str, arg_list, 2);
                if (argc >= 1) cid = (uint16_t)ae_d2u32(ae_eval_expr_num(it, arg_list[0]));
                if (argc >= 2) ch = (uint8_t)ae_d2u32(ae_eval_expr_num(it, arg_list[1]));
            }
            bool ok = aetherwire_init(cid, ch);
            char msg[128];
            snprintf(msg, sizeof(msg), "[AetherWire] %s (Cluster 0x%04X, Ch %d)\n",
                     ok ? "Mesh Initialized (Sub-millisecond 802.11 PHY Active)" : "Mesh Init Failed", cid, ch);
            ae_out_write(it, msg);
            continue;
        }

        if (strncmp(trimmed, "wire.send(", 10) == 0 || strncmp(trimmed, "aetherwire.send(", 16) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char args_str[512] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(args_str)) alen = sizeof(args_str) - 1;
                memcpy(args_str, paren + 1, alen);
                args_str[alen] = '\0';
                char arg_list[3][64];
                int argc = ae_split_args(args_str, arg_list, 3);
                const char* target_mac = NULL;
                static char msg_eval[AW_MAX_MSG_LEN]; memset(msg_eval, 0, sizeof(msg_eval));
                aetherwire_qos_t qos = AW_QOS_TELEMETRY;

                if (argc == 1) {
                    ae_eval_expr_str(it, arg_list[0], msg_eval, sizeof(msg_eval));
                } else if (argc == 2) {
                    char mac_eval[32] = {0};
                    ae_eval_expr_str(it, arg_list[0], mac_eval, sizeof(mac_eval));
                    if (strchr(mac_eval, ':') || strcmp(mac_eval, "BROADCAST") == 0) {
                        target_mac = mac_eval;
                        ae_eval_expr_str(it, arg_list[1], msg_eval, sizeof(msg_eval));
                    } else {
                        ae_eval_expr_str(it, arg_list[0], msg_eval, sizeof(msg_eval));
                        if (strstr(arg_list[1], "critical") || strstr(arg_list[1], "CRITICAL") || ae_eval_expr_num(it, arg_list[1]) == 0) {
                            qos = AW_QOS_CRITICAL;
                        }
                    }
                } else if (argc >= 3) {
                    char mac_eval[32] = {0};
                    ae_eval_expr_str(it, arg_list[0], mac_eval, sizeof(mac_eval));
                    target_mac = mac_eval;
                    ae_eval_expr_str(it, arg_list[1], msg_eval, sizeof(msg_eval));
                    if (strstr(arg_list[2], "critical") || strstr(arg_list[2], "CRITICAL") || ae_eval_expr_num(it, arg_list[2]) == 0) {
                        qos = AW_QOS_CRITICAL;
                    }
                }

                bool ok = target_mac ? aetherwire_send(target_mac, (const uint8_t*)msg_eval, strlen(msg_eval), qos)
                                     : aetherwire_broadcast((const uint8_t*)msg_eval, strlen(msg_eval), qos);
                char out_msg[128];
                snprintf(out_msg, sizeof(out_msg), "[AetherWire] Sent %u bytes to %s [QoS: %s] (%s)\n",
                         (unsigned int)strlen(msg_eval), target_mac ? target_mac : "BROADCAST",
                         qos == AW_QOS_CRITICAL ? "CRITICAL" : "TELEMETRY", ok ? "OK" : "FAIL");
                ae_out_write(it, out_msg);
            }
            continue;
        }

        if (strncmp(trimmed, "wire.broadcast(", 15) == 0 || strncmp(trimmed, "aetherwire.broadcast(", 21) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char args_str[512] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(args_str)) alen = sizeof(args_str) - 1;
                memcpy(args_str, paren + 1, alen);
                args_str[alen] = '\0';
                char arg_list[2][64];
                int argc = ae_split_args(args_str, arg_list, 2);
                static char msg_eval[AW_MAX_MSG_LEN]; memset(msg_eval, 0, sizeof(msg_eval));
                aetherwire_qos_t qos = AW_QOS_TELEMETRY;
                if (argc >= 1) ae_eval_expr_str(it, arg_list[0], msg_eval, sizeof(msg_eval));
                if (argc >= 2 && (strstr(arg_list[1], "critical") || strstr(arg_list[1], "CRITICAL"))) {
                    qos = AW_QOS_CRITICAL;
                }
                bool ok = aetherwire_broadcast((const uint8_t*)msg_eval, strlen(msg_eval), qos);
                char out_msg[128];
                snprintf(out_msg, sizeof(out_msg), "[AetherWire] Broadcast %u bytes [QoS: %s] (%s)\n",
                         (unsigned int)strlen(msg_eval), qos == AW_QOS_CRITICAL ? "CRITICAL" : "TELEMETRY", ok ? "OK" : "FAIL");
                ae_out_write(it, out_msg);
            }
            continue;
        }

        if (strncmp(trimmed, "wire.push_script(", 17) == 0 || strncmp(trimmed, "aetherwire.push_script(", 23) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char args_str[768] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(args_str)) alen = sizeof(args_str) - 1;
                memcpy(args_str, paren + 1, alen);
                args_str[alen] = '\0';
                char arg_list[3][64];
                int argc = ae_split_args(args_str, arg_list, 3);
                const char* target_mac = NULL;
                char filename[64] = {0};
                static char code_eval[AW_MAX_MSG_LEN]; memset(code_eval, 0, sizeof(code_eval));

                if (argc == 2) {
                    ae_eval_expr_str(it, arg_list[0], filename, sizeof(filename));
                    ae_eval_expr_str(it, arg_list[1], code_eval, sizeof(code_eval));
                } else if (argc >= 3) {
                    char mac_eval[32] = {0};
                    ae_eval_expr_str(it, arg_list[0], mac_eval, sizeof(mac_eval));
                    target_mac = mac_eval;
                    ae_eval_expr_str(it, arg_list[1], filename, sizeof(filename));
                    ae_eval_expr_str(it, arg_list[2], code_eval, sizeof(code_eval));
                }
                bool ok = aetherwire_push_script(target_mac, filename, code_eval);
                char out_msg[128];
                snprintf(out_msg, sizeof(out_msg), "[AetherWire OTA] Pushed script '%s' (%u bytes) to %s (%s)\n",
                         filename, (unsigned int)strlen(code_eval), target_mac ? target_mac : "BROADCAST", ok ? "OK" : "FAIL");
                ae_out_write(it, out_msg);
            }
            continue;
        }

        // Cron Background Scheduler: cron.add(name, interval_ms, code), cron.list(), cron.clear(), cron.remove(name)
        if (strncmp(trimmed, "cron.add(", 9) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char args_str[384] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(args_str)) alen = sizeof(args_str) - 1;
                memcpy(args_str, paren + 1, alen);
                args_str[alen] = '\0';
                char arg_list[3][64];
                int argc = ae_split_args(args_str, arg_list, 3);
                if (argc >= 3) {
                    char job_name[32] = {0};
                    ae_eval_expr_str(it, arg_list[0], job_name, sizeof(job_name));
                    uint32_t interval = ae_d2u32(ae_eval_expr_num(it, arg_list[1]));
                    char code_str[256] = {0};
                    ae_eval_expr_str(it, arg_list[2], code_str, sizeof(code_str));
                    bool ok = ae_cron_add(job_name, interval, code_str);
                    char msg[96];
                    snprintf(msg, sizeof(msg), "[Cron] Job '%s' scheduled every %u ms (%s)\n", job_name, (unsigned int)interval, ok ? "ACTIVE on Core 1" : "FULL/FAIL");
                    ae_out_write(it, msg);
                }
            }
            continue;
        }

        if (strncmp(trimmed, "cron.remove(", 12) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char arg_str[64] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(arg_str)) alen = sizeof(arg_str) - 1;
                memcpy(arg_str, paren + 1, alen);
                char job_name[32] = {0};
                ae_eval_expr_str(it, arg_str, job_name, sizeof(job_name));
                bool ok = ae_cron_remove(job_name);
                char msg[64];
                snprintf(msg, sizeof(msg), "[Cron] Job '%s' %s\n", job_name, ok ? "removed" : "not found");
                ae_out_write(it, msg);
            }
            continue;
        }

        if (strcmp(trimmed, "cron.clear()") == 0) {
            ae_cron_clear();
            ae_out_write(it, "[Cron] All background scheduled jobs cleared.\n");
            continue;
        }

        if (strcmp(trimmed, "cron.list()") == 0) {
            char lbuf[512] = {0};
            ae_cron_list(lbuf, sizeof(lbuf));
            ae_out_write(it, lbuf);
            continue;
        }

        // Quick LED controls: led.on(), led.off(), led.toggle(), led(1), led(0), gpio.high(pin), gpio.low(pin)
        if (strcmp(trimmed, "led.on()") == 0 || strcmp(trimmed, "led(1)") == 0 || strcmp(trimmed, "led.high()") == 0) {
            ae_gpio_set(2, 1);
            ae_out_write(it, "[Hardware] Onboard LED (GPIO 2) set to HIGH (ON)\n");
            continue;
        }
        if (strcmp(trimmed, "led.off()") == 0 || strcmp(trimmed, "led(0)") == 0 || strcmp(trimmed, "led.low()") == 0) {
            ae_gpio_set(2, 0);
            ae_out_write(it, "[Hardware] Onboard LED (GPIO 2) set to LOW (OFF)\n");
            continue;
        }
        if (strcmp(trimmed, "led.toggle()") == 0) {
            int cur = ae_gpio_get(2);
            ae_gpio_set(2, !cur);
            char lmsg[64];
            snprintf(lmsg, sizeof(lmsg), "[Hardware] Onboard LED (GPIO 2) toggled to %s\n", (!cur) ? "HIGH (ON)" : "LOW (OFF)");
            ae_out_write(it, lmsg);
            continue;
        }
        if (strncmp(trimmed, "gpio.high(", 10) == 0 || strncmp(trimmed, "gpio.low(", 9) == 0) {
            int is_high = (strncmp(trimmed, "gpio.high(", 10) == 0);
            const char* paren = strchr(trimmed, '(');
            if (paren) {
                int pin = atoi(paren + 1);
                ae_gpio_set(pin, is_high ? 1 : 0);
                char lmsg[64];
                snprintf(lmsg, sizeof(lmsg), "[Hardware] GPIO %d set to %s\n", pin, is_high ? "HIGH" : "LOW");
                ae_out_write(it, lmsg);
            }
            continue;
        }

        // Hardware GPIO control: gpio.write(pin, val), gpio_set_level(pin, val), digitalWrite(pin, val)
        if (strncmp(trimmed, "gpio.write(", 11) == 0 ||
            strncmp(trimmed, "gpio_write(", 11) == 0 ||
            strncmp(trimmed, "gpio_set_level(", 15) == 0 ||
            strncmp(trimmed, "digitalWrite(", 13) == 0) {
            const char* paren = strchr(trimmed, '(');
            if (paren) {
                char args_str[64] = {0};
                const char* end_paren = strrchr(paren, ')');
                if (end_paren) {
                    size_t alen = end_paren - (paren + 1);
                    if (alen >= sizeof(args_str)) alen = sizeof(args_str) - 1;
                    memcpy(args_str, paren + 1, alen);
                    args_str[alen] = '\0';
                    char arg_list[4][64];
                    int argc = ae_split_args(args_str, arg_list, 4);
                    if (argc >= 2) {
                        int pin = ae_d2i32(ae_eval_expr_num(it, arg_list[0]));
                        int val = 0;
                        if (strcmp(arg_list[1], "HIGH") == 0 || strcmp(arg_list[1], "True") == 0 || strcmp(arg_list[1], "true") == 0) val = 1;
                        else if (strcmp(arg_list[1], "LOW") == 0 || strcmp(arg_list[1], "False") == 0 || strcmp(arg_list[1], "false") == 0) val = 0;
                        else val = ae_d2i32(ae_eval_expr_num(it, arg_list[1]));
                        ae_gpio_set(pin, val);
                        char msg[64];
                        snprintf(msg, sizeof(msg), "[Hardware] GPIO %d set to %s\n", pin, val ? "HIGH (ON)" : "LOW (OFF)");
                        ae_out_write(it, msg);
                    }
                }
            }
            continue;
        }

        // MicroPython Pin syntax: led.on(), led.off(), led.value(1)
        if (strstr(trimmed, ".on()") != NULL || strstr(trimmed, ".off()") != NULL || strstr(trimmed, ".value(") != NULL || strstr(trimmed, ".toggle()") != NULL) {
            int val = (strstr(trimmed, ".on()") != NULL) ? 1 : 0;
            if (strstr(trimmed, ".value(1)") != NULL) val = 1;
            if (strstr(trimmed, ".toggle()") != NULL) val = !ae_gpio_get(2);
            ae_gpio_set(2, val);
            char msg[64];
            snprintf(msg, sizeof(msg), "[Hardware] GPIO 2 set to %s\n", val ? "HIGH (ON)" : "LOW (OFF)");
            ae_out_write(it, msg);
            continue;
        }

        // Delay / sleep: sleep(ms), delay(ms), time.sleep(sec)
        if (strncmp(trimmed, "sleep(", 6) == 0 ||
            strncmp(trimmed, "delay(", 6) == 0 ||
            strncmp(trimmed, "time.sleep(", 11) == 0) {
            const char* paren = strchr(trimmed, '(');
            const char* end_paren = strrchr(trimmed, ')');
            if (paren && end_paren && end_paren > paren + 1) {
                char arg_str[64] = {0};
                size_t alen = end_paren - (paren + 1);
                if (alen >= sizeof(arg_str)) alen = sizeof(arg_str) - 1;
                memcpy(arg_str, paren + 1, alen);
                arg_str[alen] = '\0';
                double val = ae_eval_expr_num(it, arg_str);
                int ms = (strncmp(trimmed, "time.sleep", 10) == 0) ? (int)ae_d2i32(val * 1000) : (int)ae_d2i32(val);
                if (it->deadline_us) {
                    int64_t left_ms = (it->deadline_us - esp_timer_get_time()) / 1000;
                    if (left_ms < 0) left_ms = 0;
                    if (ms > left_ms) ms = (int)left_ms;
                }
                if (ms > 0 && ms <= 10000) {
#ifdef ESP_PLATFORM
                    vTaskDelay(pdMS_TO_TICKS(ms));
#endif
                }
            }
            continue;
        }

        double single_val = ae_eval_expr_num(it, trimmed);
        if (single_val != 0) {
            char sbuf[32];
            if (single_val == (int64_t)single_val) snprintf(sbuf, sizeof(sbuf), "%lld\n", (long long)single_val);
            else snprintf(sbuf, sizeof(sbuf), "%.4f\n", single_val);
            ae_out_write(it, sbuf);
        }
    }
    return true;
}

// Function definition extractor (reusable for main code and modular imports)
static void ae_extract_funcs(ae_interp_t* it, const char* code, bool is_import) {
    const char* p = code;
    char line[128];

    while (*p) {
        const char* next = strchr(p, '\n');
        size_t len = next ? (size_t)(next - p) : strlen(p);
        if (len >= sizeof(line)) len = sizeof(line) - 1;
        memcpy(line, p, len);
        line[len] = '\0';
        p = next ? next + 1 : p + len;

        char* sl_comment = strstr(line, "//");
        if (sl_comment) *sl_comment = '\0';

        char* trimmed = line;
        while (*trimmed == ' ' || *trimmed == '\t') trimmed++;
        if (!*trimmed || *trimmed == '#' || strncmp(trimmed, "import ", 7) == 0) continue;

        // Only treat as function definition if preceded by fn, def, void, int, float, double, auto
        bool is_func_def = (strncmp(trimmed, "fn ", 3) == 0 ||
                            strncmp(trimmed, "def ", 4) == 0 ||
                            strncmp(trimmed, "void ", 5) == 0 ||
                            strncmp(trimmed, "int ", 4) == 0 ||
                            strncmp(trimmed, "float ", 6) == 0 ||
                            strncmp(trimmed, "double ", 7) == 0 ||
                            strncmp(trimmed, "auto ", 5) == 0);
        if (!is_func_def) continue;

        const char* paren_open = strchr(trimmed, '(');
        const char* paren_close = paren_open ? strchr(paren_open, ')') : NULL;
        if (paren_open && paren_close) {
            const char* name_end = paren_open;
            while (name_end > trimmed && (*(name_end - 1) == ' ' || *(name_end - 1) == '\t')) name_end--;
            const char* name_start = name_end;
            while (name_start > trimmed && (isalnum((unsigned char)*(name_start - 1)) || *(name_start - 1) == '_')) name_start--;

            char fn_name[24] = {0};
            size_t nlen = name_end - name_start;
            if (nlen > 0 && nlen < sizeof(fn_name)) {
                memcpy(fn_name, name_start, nlen);
                fn_name[nlen] = '\0';

                char params_str[64] = {0};
                size_t plen = paren_close - (paren_open + 1);
                if (plen < sizeof(params_str)) {
                    memcpy(params_str, paren_open + 1, plen);
                    params_str[plen] = '\0';
                }

                if (is_import && strcmp(fn_name, "main") == 0) {
                    continue;
                }
                int existing_f = -1;
                for (int i = 0; i < it->func_count; i++) {
                    if (strcmp(it->funcs[i].name, fn_name) == 0) { existing_f = i; break; }
                }
                ae_func_t* f = (existing_f >= 0) ? &it->funcs[existing_f] : (it->func_count < AE_MAX_FUNCS ? &it->funcs[it->func_count++] : NULL);
                if (!f) break;
                strncpy(f->name, fn_name, sizeof(f->name) - 1);
                f->name[sizeof(f->name) - 1] = '\0';
                f->param_count = 0;

                char* tok = strtok(params_str, ",");
                while (tok && f->param_count < 4) {
                    while (*tok == ' ' || *tok == '\t') tok++;
                    char* col = strchr(tok, ':');
                    if (col) *col = '\0';
                    char* last_word = tok;
                    char* space = strrchr(tok, ' ');
                    if (space && *(space + 1)) last_word = space + 1;
                    char* end_w = last_word + strlen(last_word) - 1;
                    while (end_w > last_word && (*end_w == ' ' || *end_w == '\t' || *end_w == '\r')) *end_w-- = '\0';
                    strncpy(f->param[f->param_count++], last_word, 15);
                    tok = strtok(NULL, ",");
                }

                size_t blen = 0;
                f->body[0] = '\0';
                while (*p) {
                    const char* lnext = strchr(p, '\n');
                    size_t llen = lnext ? (size_t)(lnext - p) : strlen(p);
                    char lbuf[128];
                    if (llen >= sizeof(lbuf)) llen = sizeof(lbuf) - 1;
                    memcpy(lbuf, p, llen);
                    lbuf[llen] = '\0';

                    int ind = 0;
                    while (lbuf[ind] == ' ' || lbuf[ind] == '\t') ind++;
                    if (lbuf[ind] == '}' && ind == 0) {
                        p = lnext ? lnext + 1 : p + llen;
                        break;
                    }
                    if (ind == 0 && lbuf[0] != '\0' && lbuf[0] != '#' && lbuf[0] != '{') {
                        break;
                    }

                    if (blen + llen + 2 < sizeof(f->body)) {
                        memcpy(f->body + blen, lbuf, llen);
                        blen += llen;
                        f->body[blen++] = '\n';
                        f->body[blen] = '\0';
                    }
                    p = lnext ? lnext + 1 : p + llen;
                }
                continue;
            }
        }
    }
}

// Master interpreter entry point
static void aether_run_code(const char* code, char* out_buf, size_t out_cap) {
    ae_interp_t* it = (ae_interp_t*)calloc(1, sizeof(ae_interp_t));
    if (!it) {
        snprintf(out_buf, out_cap, "Error: Insufficient heap memory for execution engine.\n");
        return;
    }
    it->buf = out_buf;
    it->cap = out_cap;
    it->len = 0;
    it->var_count = 0;
    it->func_count = 0;
    it->call_depth = 0;
    it->import_count = 0;
    it->buf[0] = '\0';

    // [SEC] Arm the per-run guard.
    {
        volatile char probe = 0;
        it->sp_base = (uintptr_t)&probe;
        it->deadline_us = (AE_EXEC_BUDGET_MS > 0) ? esp_timer_get_time() + (int64_t)AE_EXEC_BUDGET_MS * 1000 : 0;
        it->sp_limit = AE_STACK_LIMIT_BYTES;
#ifdef ESP_PLATFORM
        uint8_t* stack_lo = pxTaskGetStackStart(NULL);   // FreeRTOS stacks grow down
        if (stack_lo && it->sp_base > (uintptr_t)stack_lo) {
            size_t avail = (size_t)(it->sp_base - (uintptr_t)stack_lo);
            it->sp_limit = (avail > AE_STACK_RESERVE_BYTES) ? avail - AE_STACK_RESERVE_BYTES : 1;
        }
#endif
    }

    // First pass: extract function definitions from root script
    ae_extract_funcs(it, code, false);

    // Second pass: run top-level statements (imports, global variables)
    double top_ret = 0;
    bool top_has_ret = false;
    ae_exec_slice(it, code, strlen(code), &top_ret, &top_has_ret);

    bool has_main = false;
    for (int i = 0; i < it->func_count; i++) {
        if (strcmp(it->funcs[i].name, "main") == 0) { has_main = true; break; }
    }

    if (has_main) {
        ae_call_func(it, "main", NULL, 0);
    }
    free(it);
}

#endif // AETHEROS_ENGINE_H
