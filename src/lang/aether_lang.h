// ==============================================================================
// AetherOS language runtimes
//
//   aether  : the Aether interpreter (aetheros_engine.h), DSL + hw.* built-ins
//   python  : MicroPython (real Python 3 core language), embedded per run
//   c       : PicoC (C89 interpreter), embedded per run
//
// Every run gets its own heap (freed afterwards), the AetherOS execution
// budget, a stack limit, and captured output. Hardware access goes through
// the ae_bind_* functions below, implemented once per firmware image (in
// aetheros_eval.h), so all languages share GPIO, blueprint and MMIO policy.
// ==============================================================================
#ifndef AETHER_LANG_H
#define AETHER_LANG_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int64_t   deadline_us;    // absolute ae time; 0 = no budget
    uintptr_t sp_base;        // stack pointer at entry
    size_t    sp_limit;       // max stack bytes; 0 = no limit
    size_t    heap_bytes;     // interpreter heap for this run
} ae_lang_limits_t;

// Run `code`; output (stdout + error report) goes to out (NUL-terminated).
// Returns 0 on success, non-zero if the program failed or was stopped.
int aether_python_run(const char* code, char* out, size_t out_cap, const ae_lang_limits_t* lim);
int aether_c_run(const char* code, char* out, size_t out_cap, const ae_lang_limits_t* lim);
const char* aether_python_version(void);
const char* aether_c_version(void);
size_t      aether_c_arena_peak(void);     // bytes of the C arena used by the last run (high-water mark)

// ---- bindings provided by the firmware image (aetheros_eval.h) ----
bool     ae_bind_gpio_mode(int pin, int mode);
bool     ae_bind_gpio_write(int pin, int level);
int      ae_bind_gpio_read(int pin);
void     ae_bind_pin_label(int pin, const char* label);
void     ae_bind_pin_text(int pin, char* out, size_t cap);
void     ae_bind_chip_text(char* out, size_t cap);
void     ae_bind_pins_print(void);        // prints through the current run's output
bool     ae_bind_mmio_write(uint32_t addr, uint32_t val);
bool     ae_bind_mmio_read(uint32_t addr, uint32_t* val);
bool     ae_bind_mmio_addr_ok(uintptr_t addr, bool write);   // policy for raw pointers (C)
uint64_t ae_bind_time_us(void);
void     ae_bind_sleep_ms(int ms);
void     ae_lang_out_write(const char* s, size_t n);   // current run's output sink
void     ae_lang_out_begin(char* out, size_t cap);     // start a run's output (reserves room for the footer)
void     ae_lang_out_end(void);                        // on overflow: "[... output truncated ...]" + last bytes

#ifdef __cplusplus
}
#endif
#endif
