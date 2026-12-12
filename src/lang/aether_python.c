// ==============================================================================
// AetherOS Python runtime: MicroPython (MIT, micropython.org) embedded per run.
//
// Each run: fresh GC heap (malloc, freed afterwards), stack limit, execution
// budget enforced from the VM's loop/return hooks, output captured. A budget
// stop unwinds straight out of the interpreter with longjmp, so Python code
// cannot catch and ignore it; the whole interpreter state is then discarded.
// ==============================================================================
#include <setjmp.h>
#include "ae_yield.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "py/compile.h"
#include "py/gc.h"
#include "py/runtime.h"
#include "py/stackctrl.h"
#include "py/mphal.h"
#include "py/mpstate.h"
#include "py/builtin.h"
#include "py/lexer.h"
#include "shared/runtime/gchelper.h"
#include "aether_lang.h"


static jmp_buf  s_abort;
static int64_t  s_deadline;
static uint32_t s_ticks;
static bool     s_running;

const char* aether_python_version(void) { return "MicroPython " MICROPY_VERSION_STRING; }

// Output from print(), exceptions, etc.
void mp_hal_stdout_tx_strn_cooked(const char* str, size_t len) { ae_lang_out_write(str, len); }
mp_uint_t mp_hal_stdout_tx_strn(const char* str, size_t len) { ae_lang_out_write(str, len); return (mp_uint_t)len; }

// Called by the VM on every backwards jump and function return.
void aether_mp_vm_hook(void) {
    if (!s_running || !s_deadline) return;
    if ((++s_ticks & 255u) == 0) {
        int64_t now = (int64_t)ae_bind_time_us();
        if (now > s_deadline) longjmp(s_abort, 2);
        ae_lang_yield_if_due(now, s_deadline);
    }
}

void gc_collect(void) {
    gc_collect_start();
#if defined(__XTENSA__)
    // Windowed ABI: live pointers can sit in register windows of caller frames.
    // Spill them to the stack so the conservative stack scan sees them.
    extern void xthal_window_spill(void);
    xthal_window_spill();
#endif
    gc_helper_collect_regs_and_stack();
    gc_collect_end();
}

// An exception escaped every handler: abandon the run rather than spin forever.
void nlr_jump_fail(void* val) { (void)val; longjmp(s_abort, 3); }

#if MICROPY_ENABLE_EXTERNAL_IMPORT
// No filesystem imports: only built-in modules (math, sys, gc, aether, ...).
mp_import_stat_t mp_import_stat(const char* path) { (void)path; return MP_IMPORT_STAT_NO_EXIST; }
#endif

int aether_python_run(const char* code, char* out, size_t out_cap, const ae_lang_limits_t* lim) {
    ae_lang_out_begin(out, out_cap);
    size_t heap_bytes = (lim && lim->heap_bytes) ? lim->heap_bytes : 48 * 1024;
    char* volatile heap = (char*)malloc(heap_bytes);
    if (!heap) { static const char m[] = "MemoryError: cannot allocate the Python heap\n"; ae_lang_out_write(m, sizeof(m) - 1); return -1; }
    volatile int rc = 0;
    volatile char stack_top_marker = 0;
    s_deadline = lim ? lim->deadline_us : 0;
    s_ticks = 0;

    // Defensive: start every run from the interpreter's boot-time state (BSS is zero),
    // since a budget stop longjmps out of the VM mid-execution. Tests show runs after a
    // budget stop also succeed without this; it guarantees no state can carry over.
    memset(&mp_state_ctx, 0, sizeof(mp_state_ctx));

    int why = setjmp(s_abort);
    if (why == 0) {
        mp_stack_set_top((void*)&stack_top_marker);
        if (lim && lim->sp_limit) mp_stack_set_limit(lim->sp_limit > 2048 ? lim->sp_limit - 1024 : lim->sp_limit);
        gc_init(heap, heap + heap_bytes);
        mp_init();
        s_running = true;
        nlr_buf_t nlr;
        if (nlr_push(&nlr) == 0) {
            mp_lexer_t* lex = mp_lexer_new_from_str_len(MP_QSTR__lt_stdin_gt_, code, strlen(code), 0);
            qstr source_name = lex->source_name;
            mp_parse_tree_t tree = mp_parse(lex, MP_PARSE_FILE_INPUT);
            mp_obj_t fun = mp_compile(&tree, source_name, false);
            mp_call_function_0(fun);
            nlr_pop();
        } else {
            mp_obj_print_exception(&mp_plat_print, (mp_obj_t)nlr.ret_val);
            rc = 1;
        }
    } else {
        MP_STATE_THREAD(nlr_top) = NULL;   // frames we jumped over are gone
        static const char m2[] = "\nError: script stopped (exceeded execution budget).\n";
        static const char m3[] = "\nError: internal interpreter failure; run abandoned.\n";
        if (why == 2) ae_lang_out_write(m2, sizeof(m2) - 1); else ae_lang_out_write(m3, sizeof(m3) - 1);
        rc = 2;
    }
    s_running = false;
    mp_deinit();
    free(heap);
    ae_lang_out_end();
    return rc;
}
