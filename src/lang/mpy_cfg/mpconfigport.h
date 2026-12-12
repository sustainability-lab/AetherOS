// AetherOS MicroPython configuration (embedded Python 3 interpreter)
#include <limits.h>
#include <stdint.h>
#ifndef SSIZE_MAX                     // newlib defines it only with POSIX feature macros
#define SSIZE_MAX INTPTR_MAX
#endif
#include <port/mpconfigport_common.h>

// Full core language: classes, exceptions, generators, comprehensions, lambdas,
// slicing, f-strings, sets, *args/**kwargs, etc.
#define MICROPY_CONFIG_ROM_LEVEL                (MICROPY_CONFIG_ROM_LEVEL_EXTRA_FEATURES)
#define MICROPY_ENABLE_COMPILER                 (1)
#define MICROPY_ENABLE_GC                       (1)
#define MICROPY_PY_GC                           (1)
#define MICROPY_FLOAT_IMPL                      (MICROPY_FLOAT_IMPL_FLOAT)
#define MICROPY_PY_MATH                         (1)
#define MICROPY_PY_CMATH                        (0)
#define MICROPY_PY_SYS                          (1)
#define MICROPY_PY_SYS_PLATFORM                 "aetheros"
#define MICROPY_PY_IO                           (0)
#define MICROPY_PY_STRUCT                       (1)
#define MICROPY_PY_COLLECTIONS                  (1)
#define MICROPY_PY_MICROPYTHON_MEM_INFO         (0)
#define MICROPY_HELPER_REPL                     (0)
#define MICROPY_PY_BUILTINS_INPUT               (0)   // no keyboard: input() would need readline
#define MICROPY_ENABLE_EXTERNAL_IMPORT          (0)   // built-in modules only, no filesystem imports
#define MICROPY_PY_BUILTINS_EXECFILE            (0)
#define MICROPY_PY_SYS_STDFILES                 (0)
#define MICROPY_PY_UCTYPES                      (0)   // raw memory access would bypass the MMIO guard
#define MICROPY_PY_MACHINE                      (0)
#define MICROPY_PY_OS                           (0)
#define MICROPY_PY_SELECT                       (0)
#define MICROPY_PY_TIME                         (0)
#define MICROPY_PY_RANDOM                       (0)
#define MICROPY_PY_JSON                         (0)   // lives in extmod (not packaged)
#define MICROPY_PY_RE                           (0)
#define MICROPY_PY_HEAPQ                        (0)
#define MICROPY_PY_BINASCII                     (0)
#define MICROPY_PY_HASHLIB                      (0)
#define MICROPY_PY_ERRNO                        (0)
#define MICROPY_PY_ARRAY                        (1)
#define MICROPY_ENABLE_FINALISER                (0)   // runs are torn down wholesale
#define MICROPY_STACK_CHECK                     (1)   // deep recursion -> RuntimeError, not a crash
#define MICROPY_KBD_EXCEPTION                   (0)
#define MICROPY_ERROR_REPORTING                 (MICROPY_ERROR_REPORTING_NORMAL)
#define MICROPY_LONGINT_IMPL                    (MICROPY_LONGINT_IMPL_MPZ)

// Xtensa (ESP32): no generic register-capture code; use setjmp after spilling the
// register windows (see gc_collect in aether_python.c), as MicroPython's ESP32 port does.
#if defined(__XTENSA__)
#define MICROPY_GCREGS_SETJMP                   (1)
// MicroPython's hand-written Xtensa NLR targets the ESP8266's call0 ABI; the ESP32
// uses the windowed ABI, so use the portable setjmp/longjmp implementation.
#define MICROPY_NLR_SETJMP                      (1)
#endif

// AetherOS execution budget: checked on every backwards jump and function return.
void aether_mp_vm_hook(void);
#define MICROPY_VM_HOOK_LOOP                    aether_mp_vm_hook();
#define MICROPY_VM_HOOK_RETURN                  aether_mp_vm_hook();
