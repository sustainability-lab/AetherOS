// wasm3 baseline for the AetherOS same-board comparison.
//
// Runs the same WebAssembly modules as the WARDuino head-to-head (AssemblyScript programs from
// bench/aetheros_benchmark.py: as_program(), compiled on the host with the same asc flags), on the
// unmodified wasm3 v0.5.0 interpreter. The host provides the seven imports those modules use
// (as-warduino's env.* API). Updates use WARDuino's serial framing so the bytes sent are identical:
//   <hex of 0x22 + LEB128(len) + module>\n   -> parse + load; prints "W3 CHANGE Module <len>"
//   01\n                                     -> run main(); the module prints "WDR <tag> ..."
// main() ends in `while (true) delay(50)`; delay() returns a trap as soon as the next serial line
// arrives, which unwinds main() (the counterpart of WARDuino's update interrupt).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_idf_version.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "wasm3.h"

#define CONSOLE_UART UART_NUM_0
#define LINE_CAP     (24 * 1024)          // hex line: 2 chars per byte; modules are about 2.3 KB
#define W3_STACK     (32 * 1024)          // wasm3 value stack in bytes

static char s_line[LINE_CAP];
static uint8_t *s_wasm = NULL;            // module bytes must outlive the module (wasm3 keeps references)
static IM3Environment s_env = NULL;
static IM3Runtime s_rt = NULL;
static IM3Function s_main = NULL;
static const char *const k_interrupted = "[trap] interrupted by update";

static bool input_pending(void) {
    size_t n = 0;
    uart_get_buffered_data_len(CONSOLE_UART, &n);
    return n > 0;
}

// ---- the imports used by the benchmark modules (as-warduino API)
m3ApiRawFunction(h_millis) {
    m3ApiReturnType(uint32_t);
    m3ApiReturn((uint32_t)(esp_timer_get_time() / 1000));
}
m3ApiRawFunction(h_micros) {
    m3ApiReturnType(uint64_t);
    m3ApiReturn((uint64_t)esp_timer_get_time());
}
m3ApiRawFunction(h_abort) {
    m3ApiGetArg(int32_t, msg); m3ApiGetArg(int32_t, file); m3ApiGetArg(int32_t, line); m3ApiGetArg(int32_t, col);
    (void)msg; (void)file;
    printf("W3 ABORT line %d col %d\n", (int)line, (int)col);
    m3ApiTrap(m3Err_trapAbort);
}
m3ApiRawFunction(h_print_string) {
    m3ApiGetArgMem(const char *, text);
    m3ApiGetArg(uint32_t, len);
    m3ApiCheckMem(text, len);
    size_t n = strnlen(text, len);         // as-warduino passes UTF-8 with a NUL terminator
    fwrite(text, 1, n, stdout);
    fflush(stdout);
    m3ApiSuccess();
}
m3ApiRawFunction(h_chip_delay) {
    m3ApiGetArg(uint32_t, ms);
    if (input_pending()) m3ApiTrap(k_interrupted);
    TickType_t t = pdMS_TO_TICKS(ms);
    vTaskDelay(t > 0 ? t : 1);
    if (input_pending()) m3ApiTrap(k_interrupted);
    m3ApiSuccess();
}
m3ApiRawFunction(h_chip_pin_mode) {
    m3ApiGetArg(uint32_t, pin); m3ApiGetArg(uint32_t, mode);
    gpio_reset_pin((gpio_num_t)pin);
    gpio_set_direction((gpio_num_t)pin, mode == 0x2 ? GPIO_MODE_OUTPUT : GPIO_MODE_INPUT);   // PinMode.OUTPUT = 0x2
    m3ApiSuccess();
}
m3ApiRawFunction(h_chip_digital_write) {
    m3ApiGetArg(uint32_t, pin); m3ApiGetArg(uint32_t, value);
    gpio_set_level((gpio_num_t)pin, value ? 1 : 0);
    m3ApiSuccess();
}

static void link_all(IM3Module m) {
    // A module imports only what it uses; a missing import is not an error here.
    m3_LinkRawFunction(m, "env", "millis", "i()", &h_millis);
    m3_LinkRawFunction(m, "env", "micros", "I()", &h_micros);
    m3_LinkRawFunction(m, "env", "abort", "v(iiii)", &h_abort);
    m3_LinkRawFunction(m, "env", "print_string", "v(ii)", &h_print_string);
    m3_LinkRawFunction(m, "env", "chip_delay", "v(i)", &h_chip_delay);
    m3_LinkRawFunction(m, "env", "chip_pin_mode", "v(ii)", &h_chip_pin_mode);
    m3_LinkRawFunction(m, "env", "chip_digital_write", "v(ii)", &h_chip_digital_write);
}

static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static size_t read_line(void) {
    size_t n = 0;
    while (1) {
        uint8_t c;
        if (uart_read_bytes(CONSOLE_UART, &c, 1, pdMS_TO_TICKS(100)) != 1) continue;
        if (c == '\r') continue;
        if (c == '\n') { s_line[n] = 0; return n; }
        if (n < LINE_CAP - 1) s_line[n++] = (char)c;
    }
}

static void unload(void) {
    if (s_rt) { m3_FreeRuntime(s_rt); s_rt = NULL; }     // frees the loaded module too
    s_main = NULL;
    free(s_wasm); s_wasm = NULL;
}

static void handle_update(size_t n) {
    size_t nb = n / 2;
    uint8_t *msg = malloc(nb ? nb : 1);
    if (!msg) { printf("W3 ERROR alloc %u\n", (unsigned)nb); return; }
    for (size_t i = 0; i < nb; i++) {
        int hi = hexval(s_line[2 * i]), lo = hexval(s_line[2 * i + 1]);
        if (hi < 0 || lo < 0) { printf("W3 ERROR hex at %u\n", (unsigned)i); free(msg); return; }
        msg[i] = (uint8_t)(hi << 4 | lo);
    }
    // 0x22 + LEB128 length + module
    size_t p = 1; uint32_t len = 0; int shift = 0;
    while (p < nb) { uint8_t b = msg[p++]; len |= (uint32_t)(b & 0x7F) << shift; shift += 7; if (!(b & 0x80)) break; }
    if (msg[0] != 0x22 || p + len != nb) { printf("W3 ERROR framing len=%u have=%u\n", (unsigned)len, (unsigned)(nb - p)); free(msg); return; }
    unload();
    s_wasm = malloc(len);
    if (!s_wasm) { printf("W3 ERROR alloc module\n"); free(msg); return; }
    memcpy(s_wasm, msg + p, len);
    free(msg);
    s_rt = m3_NewRuntime(s_env, W3_STACK, NULL);
    if (!s_rt) { printf("W3 ERROR runtime\n"); unload(); return; }
    IM3Module mod = NULL;
    M3Result r = m3_ParseModule(s_env, &mod, s_wasm, len);
    if (r) { printf("W3 ERROR parse %s\n", r); unload(); return; }
    r = m3_LoadModule(s_rt, mod);
    if (r) { printf("W3 ERROR load %s\n", r); m3_FreeModule(mod); unload(); return; }
    link_all(mod);
    r = m3_RunStart(mod);
    if (r) { printf("W3 ERROR start %s\n", r); unload(); return; }
    r = m3_FindFunction(&s_main, s_rt, "main");
    if (r) { printf("W3 ERROR find main %s\n", r); unload(); return; }
    printf("W3 CHANGE Module %u\n", (unsigned)len);
    fflush(stdout);
}

static void handle_run(void) {
    if (!s_main) { printf("W3 ERROR no module\n"); return; }
    M3Result r = m3_CallV(s_main);
    if (r && r != k_interrupted) {
        M3ErrorInfo info;
        m3_GetErrorInfo(s_rt, &info);
        printf("W3 TRAP %s %s\n", r, info.message ? info.message : "");
    }
    fflush(stdout);
}

void app_main(void) {
    uart_driver_install(CONSOLE_UART, 16 * 1024, 0, 0, NULL, 0);
    s_env = m3_NewEnvironment();
    printf("W3 ready wasm3 v%s ESP-IDF %s\n", M3_VERSION, esp_get_idf_version());
    fflush(stdout);
    while (1) {
        size_t n = read_line();
        if (n == 2 && s_line[0] == '0' && s_line[1] == '1') handle_run();
        else if (n >= 6 && s_line[0] == '2' && s_line[1] == '2') handle_update(n);
        else if (n == 1 && s_line[0] == 'P') { printf("W3 pong\n"); fflush(stdout); }
        else if (n > 0) { printf("W3 ERROR unknown command (%u chars)\n", (unsigned)n); fflush(stdout); }
    }
}
