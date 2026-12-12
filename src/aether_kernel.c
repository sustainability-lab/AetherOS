/* ==========================================================================
 * Aether native runtime (inlined into every program built with `ae build --native`)
 *
 *  - exact dec128: 128-bit two's-complement integer of 10^-4 units, portable
 *    (no __int128 needed); multiplication / division use 256-bit intermediates
 *    and round half away from zero exactly like the AVM.
 *  - checked 64-bit Int arithmetic with Python floor-division semantics.
 *  - region arena for strings / lists (thread-safe, released at exit).
 *  - OS threads: worker pool for `parallel for`, tasks for `spawn`, bounded
 *    MPMC channels.  Win32 API on Windows, pthreads elsewhere.
 * ========================================================================== */
#define __USE_MINGW_ANSI_STDIO 1
/* ESP32 / ESP-IDF (FreeRTOS): one Aether thread, no fibers, no processes -- the AE_NO_THREADS runtime */
#if defined(ESP_PLATFORM) && !defined(AE_NO_THREADS)
#  define AE_NO_THREADS 1
#endif
#if !defined(_WIN32) && !defined(_GNU_SOURCE)
#  define _GNU_SOURCE 1                       /* pthread_getattr_np (stack bounds for overflow reports) */
#endif
#ifdef _WIN32
#  ifndef _WIN32_WINNT
#    define _WIN32_WINNT 0x0601
#  endif
#  include <winsock2.h>               /* before windows.h (std.net sockets) */
#  include <windows.h>
#else
#  include <pthread.h>
#  include <unistd.h>
#endif
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
/* single-threaded targets: plain statics (newlib/FreeRTOS and wasm32 have no usable TLS) */
#if defined(AE_NO_THREADS)
#  undef _Thread_local
#  define _Thread_local
#endif

typedef const char* ae_str;

/* shadow stack of Aether frames (per thread) for panic tracebacks, formatted like the AVM's */
typedef struct ae_frame { const char* fn; int line; struct ae_frame* prev; } ae_frame;
static _Thread_local ae_frame* ae_top_frame = NULL;
/* Fibers can resume on a different OS thread after parking. Compilers treat a thread-local's address
   as constant within a function, so code that may run across a park reaches thread-locals only
   through these non-inlined accessors (the asm memory clobber also stops calls being merged). */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline)) static ae_frame** ae_tf(void) { __asm__ volatile("" ::: "memory"); return &ae_top_frame; }
#else
static ae_frame** ae_tf(void) { return &ae_top_frame; }
#endif
#define AE_TOPF (*ae_tf())

/* library mode (`@aether.jit`, `ae build --shared`): a panic unwinds to the exported entry point
   instead of terminating the host process */
static _Thread_local char ae_panic_msg[2048];
#if !defined(__wasm__)
#include <setjmp.h>
static _Thread_local jmp_buf* ae_panic_jmp = NULL;
#endif

/* "  at fn (line N)" per frame, innermost first; a deep stack shows its innermost 20 and outermost 10
   frames around one "... N frames omitted" line (same rule as the AVM) */
#define AE_TRACE_HEAD 20
#define AE_TRACE_TAIL 10
static void ae_print_trace(ae_frame* top) {
    long n = 0;
    for (ae_frame* f = top; f; f = f->prev) n++;
    long i = 0;
    for (ae_frame* f = top; f; f = f->prev, i++) {
        if (n > AE_TRACE_HEAD + AE_TRACE_TAIL && i >= AE_TRACE_HEAD && i < n - AE_TRACE_TAIL) {
            if (i == AE_TRACE_HEAD) fprintf(stderr, "  ... %ld frames omitted\n", n - AE_TRACE_HEAD - AE_TRACE_TAIL);
            continue;
        }
        fprintf(stderr, "  at %s (line %d)\n", f->fn, f->line);
    }
}

static void ae_panic(const char* msg) {
#if !defined(__wasm__)
    if (ae_panic_jmp) {
        snprintf(ae_panic_msg, sizeof ae_panic_msg, "%s", msg);
        jmp_buf* j = ae_panic_jmp; ae_panic_jmp = NULL;
        longjmp(*j, 1);
    }
#endif
    fflush(stdout);
    fprintf(stderr, "panic: %s\n", msg);
    ae_print_trace(ae_top_frame);
    fflush(stderr);
    exit(101);
}

/* ------------------------------------------------------------------ stack overflow -> panic
   Running off the end of a thread's or fiber's stack hits a guard page. Executables (not libraries
   loaded into another process) turn that fault into the same report as any panic: "panic: stack
   overflow", the Aether traceback, exit status 101. Every thread gets room to run the handler: an
   alternate signal stack on POSIX, a stack guarantee on Windows. */
static _Thread_local char* ae_guard_lo = NULL;   /* lowest address of the stack this thread is running on */
static void ae_overflow_exit(void) {
    fflush(stdout);
    fprintf(stderr, "panic: stack overflow\n");
    ae_print_trace(ae_top_frame);
    fflush(stderr);
    _Exit(101);
}
#if defined(_WIN32)
static LONG CALLBACK ae_veh(EXCEPTION_POINTERS* e) {
    if (e->ExceptionRecord->ExceptionCode == EXCEPTION_STACK_OVERFLOW) ae_overflow_exit();
    return EXCEPTION_CONTINUE_SEARCH;
}
static int ae_overflow_on = 0;
static void ae_thread_guard(void) { if (ae_overflow_on) { ULONG g = 64 * 1024; SetThreadStackGuarantee(&g); } }
static void ae_install_overflow(void) { ae_overflow_on = 1; AddVectoredExceptionHandler(1, ae_veh); ae_thread_guard(); }
#elif !defined(__wasm__) && !defined(AE_NO_THREADS)
#  include <signal.h>
static int ae_overflow_on = 0;
static void ae_segv(int sig, siginfo_t* si, void* uc) {
    (void)uc;
    char* a = (char*)si->si_addr;
    char* lo = ae_guard_lo;
    if (lo && a >= lo - 256 * 1024 && a < lo + 64 * 1024) ae_overflow_exit();
    signal(sig, SIG_DFL);                                /* any other fault: the usual crash */
    raise(sig);
}
static void ae_thread_guard(void) {
    if (!ae_overflow_on) return;
    stack_t ss;
    ss.ss_size = 64 * 1024; ss.ss_sp = malloc(ss.ss_size); ss.ss_flags = 0;
    if (ss.ss_sp) sigaltstack(&ss, NULL);
#  if defined(__APPLE__)
    char* top = (char*)pthread_get_stackaddr_np(pthread_self());
    ae_guard_lo = top - pthread_get_stacksize_np(pthread_self());
#  else
    pthread_attr_t at; void* addr; size_t size;
    if (pthread_getattr_np(pthread_self(), &at) == 0) {
        if (pthread_attr_getstack(&at, &addr, &size) == 0) ae_guard_lo = (char*)addr;
        pthread_attr_destroy(&at);
    }
#  endif
}
#  include <sys/resource.h>
static void ae_install_overflow(void) {
    /* With `ulimit -s unlimited` (common in containers) the main thread's stack has no end to overflow
       into: deep recursion eats memory until the OOM killer ends the process. Give it the usual 8 MiB
       limit instead, so runaway recursion is the same `stack overflow` panic everywhere. The kernel
       applies the soft limit when the stack grows; a finite limit chosen by the user is kept. */
    struct rlimit rl;
    if (getrlimit(RLIMIT_STACK, &rl) == 0 && rl.rlim_cur == RLIM_INFINITY) {
        rl.rlim_cur = 8 * 1024 * 1024;
        setrlimit(RLIMIT_STACK, &rl);
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_sigaction = ae_segv;
    sa.sa_flags = SA_SIGINFO | SA_ONSTACK;
    sigemptyset(&sa.sa_mask);
    ae_overflow_on = 1;
    sigaction(SIGSEGV, &sa, NULL);
    sigaction(SIGBUS, &sa, NULL);
    ae_thread_guard();
}
#else
static void ae_thread_guard(void) {}
static void ae_install_overflow(void) {}
#endif

/* ------------------------------------------------------------------ stdout
   print() output is buffered for speed, and flushed whenever the program is about to wait (for a socket, a
   timer, a channel, a task or input), so whatever a program printed is visible before it blocks -- as on
   the AVM, which writes through. */
static volatile int ae_out_dirty = 0;
static void ae_out_flush(void) { if (ae_out_dirty) { ae_out_dirty = 0; fflush(stdout); } }

/* ------------------------------------------------------------------ sampling profiler hooks (`ae profile`)
   Built with -DAE_PROFILE, a ticker thread advances ae_prof_tick every interval and compiled code checks it
   at every function entry and loop iteration; the running thread then records its own shadow stack
   (aether_prof.h). A thread resyncs after blocking, so time spent waiting is not counted. */
#if defined(AE_PROFILE) && !defined(AE_NO_THREADS)
static volatile long ae_prof_tick = 0;
static _Thread_local long ae_prof_seen = 0;
static void ae_prof_sample(void);
#  define AE_PROF_POINT() do { if (__builtin_expect(ae_prof_tick != ae_prof_seen, 0)) ae_prof_sample(); } while (0)
#  define ae_prof_resync() (ae_prof_seen = ae_prof_tick)
#else
#  define AE_PROF_POINT() ((void)0)
#  define ae_prof_resync() ((void)0)
static void ae_prof_setup(void) {}
#endif

/* ------------------------------------------------------------------ sync primitives */
#ifdef _WIN32
typedef CRITICAL_SECTION ae_mutex;
/* critical sections here are a few dozen instructions: spin briefly before sleeping in the kernel */
static void ae_mutex_init(ae_mutex* m) { InitializeCriticalSectionAndSpinCount(m, 2000); }
static void ae_lock(ae_mutex* m) { EnterCriticalSection(m); }
static void ae_unlock(ae_mutex* m) { LeaveCriticalSection(m); }
typedef struct { HANDLE h; } ae_sem;
static void ae_sem_init(ae_sem* s, long initial) { s->h = CreateSemaphore(NULL, initial, 0x7fffffff, NULL); }
static void ae_sem_wait(ae_sem* s) { ae_out_flush(); WaitForSingleObject(s->h, INFINITE); ae_prof_resync(); }
static void ae_sem_post(ae_sem* s, long n) { ReleaseSemaphore(s->h, n, NULL); }
typedef HANDLE ae_thread;
typedef struct { void (*fn)(void*); void* arg; } ae_thread_start;
static DWORD WINAPI ae_thread_tramp(LPVOID p) { ae_thread_start s = *(ae_thread_start*)p; free(p); ae_thread_guard(); s.fn(s.arg); return 0; }
static ae_thread ae_thread_spawn(void (*fn)(void*), void* arg) {
    ae_thread_start* s = (ae_thread_start*)malloc(sizeof *s); s->fn = fn; s->arg = arg;
    return CreateThread(NULL, 0, ae_thread_tramp, s, 0, NULL);
}
static void ae_thread_join(ae_thread t) { WaitForSingleObject(t, INFINITE); CloseHandle(t); }
static int ae_hw_threads(void) { SYSTEM_INFO si; GetSystemInfo(&si); return (int)si.dwNumberOfProcessors; }
static long ae_atomic_inc(volatile long* p) { return InterlockedIncrement(p) - 1; }
#elif defined(AE_NO_THREADS)
/* targets without threads (wasm32-wasi): spawned tasks run to completion immediately, `parallel for`
   runs sequentially, and a channel operation that would block can never be woken (deadlock panic). */
typedef int ae_mutex;
static void ae_mutex_init(ae_mutex* m) { *m = 0; }
static void ae_lock(ae_mutex* m) { (void)m; }
static void ae_unlock(ae_mutex* m) { (void)m; }
static void ae_panic(const char* msg);
typedef struct { long n; } ae_sem;
static void ae_sem_init(ae_sem* s, long initial) { s->n = initial; }
static void ae_sem_wait(ae_sem* s) { if (s->n <= 0) ae_panic("channel operation would block forever (this target has no threads)"); s->n--; }
static void ae_sem_post(ae_sem* s, long k) { s->n += k; }
typedef int ae_thread;
static ae_thread ae_thread_spawn(void (*fn)(void*), void* arg) { fn(arg); return 0; }
static void ae_thread_join(ae_thread t) { (void)t; }
static int ae_hw_threads(void) { return 1; }
static long ae_atomic_inc(volatile long* p) { return (*p)++; }
#if defined(ESP_PLATFORM)
#  include "freertos/FreeRTOS.h"
#  include "freertos/task.h"
#  define sched_yield() taskYIELD()
#else
#  define sched_yield() ((void)0)
#endif
#define pthread_detach(t) ((void)(t))
#else
typedef pthread_mutex_t ae_mutex;
static void ae_mutex_init(ae_mutex* m) { pthread_mutex_init(m, NULL); }
/* critical sections here are a few dozen instructions: spin briefly before sleeping in the kernel */
static void ae_lock(ae_mutex* m) {
    for (int i = 0; i < 100; i++) {
        if (pthread_mutex_trylock(m) == 0) return;
#  if defined(__x86_64__) || defined(__i386__)
        __builtin_ia32_pause();
#  elif defined(__aarch64__)
        __asm__ __volatile__("yield");
#  endif
    }
    pthread_mutex_lock(m);
}
static void ae_unlock(ae_mutex* m) { pthread_mutex_unlock(m); }
typedef struct { pthread_mutex_t m; pthread_cond_t c; long n; } ae_sem;
static void ae_sem_init(ae_sem* s, long initial) { pthread_mutex_init(&s->m, NULL); pthread_cond_init(&s->c, NULL); s->n = initial; }
static void ae_sem_wait(ae_sem* s) { ae_out_flush(); pthread_mutex_lock(&s->m); while (s->n <= 0) pthread_cond_wait(&s->c, &s->m); s->n--; pthread_mutex_unlock(&s->m); ae_prof_resync(); }
static void ae_sem_post(ae_sem* s, long k) { pthread_mutex_lock(&s->m); s->n += k; pthread_cond_broadcast(&s->c); pthread_mutex_unlock(&s->m); }
typedef pthread_t ae_thread;
typedef struct { void (*fn)(void*); void* arg; } ae_thread_start;
static void* ae_thread_tramp(void* p) { ae_thread_start s = *(ae_thread_start*)p; free(p); ae_thread_guard(); s.fn(s.arg); return NULL; }
static ae_thread ae_thread_spawn(void (*fn)(void*), void* arg) {
    ae_thread_start* s = (ae_thread_start*)malloc(sizeof *s); s->fn = fn; s->arg = arg;
    pthread_t t; pthread_create(&t, NULL, ae_thread_tramp, s); return t;
}
static void ae_thread_join(ae_thread t) { pthread_join(t, NULL); }
static int ae_hw_threads(void) { long n = sysconf(_SC_NPROCESSORS_ONLN); return n > 0 ? (int)n : 1; }
static long ae_atomic_inc(volatile long* p) { return __atomic_fetch_add(p, 1, __ATOMIC_SEQ_CST); }
#endif

/* ------------------------------------------------------------------ region arena */
typedef struct ae_chunk { struct ae_chunk* next; size_t used, cap; char data[]; } ae_chunk;
static ae_chunk* ae_arena = NULL;
static ae_mutex ae_arena_lock;
static int ae_arena_ready = 0;
static void* ae_alloc(size_t n) {
    n = (n + 15) & ~(size_t)15;
    ae_lock(&ae_arena_lock);
    if (!ae_arena || ae_arena->used + n > ae_arena->cap) {
        #if defined(ESP_PLATFORM)
            size_t cap = n > 4096 ? n : 4096;
        #else
            size_t cap = n > (1u << 20) ? n : (1u << 20);
        #endif
        ae_chunk* c = (ae_chunk*)malloc(sizeof(ae_chunk) + cap);
        if (!c) ae_panic("out of memory");
        c->next = ae_arena; c->used = 0; c->cap = cap; ae_arena = c;
    }
    void* p = ae_arena->data + ae_arena->used;
    ae_arena->used += n;
    ae_unlock(&ae_arena_lock);
    return p;
}
static void ae_runtime_init(void) { if (!ae_arena_ready) { ae_mutex_init(&ae_arena_lock); ae_arena_ready = 1; } }

/* ------------------------------------------------------------------ checked Int */
static int64_t ae_add(int64_t a, int64_t b) { int64_t r; if (__builtin_add_overflow(a, b, &r)) ae_panic("Int overflow (Int is 64-bit)"); return r; }
static int64_t ae_sub(int64_t a, int64_t b) { int64_t r; if (__builtin_sub_overflow(a, b, &r)) ae_panic("Int overflow (Int is 64-bit)"); return r; }
static int64_t ae_mul(int64_t a, int64_t b) { int64_t r; if (__builtin_mul_overflow(a, b, &r)) ae_panic("Int overflow (Int is 64-bit)"); return r; }
static int64_t ae_floordiv(int64_t a, int64_t b) {
    if (b == 0) ae_panic("division by zero");
    if (a == INT64_MIN && b == -1) ae_panic("Int overflow (Int is 64-bit)");
    int64_t q = a / b; if ((a % b != 0) && ((a < 0) != (b < 0))) q--; return q;
}
static int64_t ae_mod(int64_t a, int64_t b) {
    if (b == 0) ae_panic("modulo by zero");
    if (b == -1) return 0;
    int64_t r = a % b; if (r != 0 && ((r < 0) != (b < 0))) r += b; return r;
}
static int64_t ae_ipow(int64_t base, int64_t e) {
    if (e < 0) ae_panic("negative Int exponent (use a Float base)");
    int64_t r = 1;
    while (e) { if (e & 1) r = ae_mul(r, base); e >>= 1; if (e) base = ae_mul(base, base); }
    return r;
}
static double ae_fdiv(double a, double b) { if (b == 0.0) ae_panic("division by zero"); return a / b; }
static int64_t ae_index(int64_t i, int64_t n) { if (i < 0) i += n; if (i < 0 || i >= n) ae_panic("list index out of bounds"); return i; }
static void ae_check_range(int64_t v, int64_t lo, int64_t hi, const char* what) {
    if (v < lo || v > hi) { char b[160]; snprintf(b, sizeof b, "value %lld out of range for %s", (long long)v, what); ae_panic(b); }
}
static double ae_f32(double x) { return (double)(float)x; }
static double ae_f16(double x) {            /* round to IEEE binary16 (half-even) and back */
    if (x != x || x == 0.0 || isinf(x)) return x;
    int e; double m = frexp(fabs(x), &e);      /* |x| = m * 2^e, m in [0.5,1) */
    double q;
    if (e > 16) return x > 0 ? INFINITY : -INFINITY;
    if (e < -13) q = ldexp(nearbyint(ldexp(fabs(x), 24)), -24);   /* subnormal half: 2^-24 grid */
    else q = ldexp(nearbyint(ldexp(m, 11)), e - 11);              /* 11 significant bits */
    if (q >= 65520.0) return x > 0 ? INFINITY : -INFINITY;
    return x < 0 ? -q : q;
}

/* ------------------------------------------------------------------ strings */
static ae_str ae_strn(const char* s, size_t n) { char* p = (char*)ae_alloc(n + 1); memcpy(p, s, n); p[n] = 0; return p; }
static ae_str ae_concat(ae_str a, ae_str b) {
    size_t la = strlen(a), lb = strlen(b); char* p = (char*)ae_alloc(la + lb + 1);
    memcpy(p, a, la); memcpy(p + la, b, lb + 1); return p;
}
static ae_str ae_i64_str(int64_t v) { char b[32]; snprintf(b, sizeof b, "%lld", (long long)v); return ae_strn(b, strlen(b)); }
static ae_str ae_bool_str(bool v) { return v ? "true" : "false"; }
static ae_str ae_f64_str(double v) {        /* Python repr(): shortest round-trip digits */
    if (v != v) return "nan";
    if (isinf(v)) return v > 0 ? "inf" : "-inf";
    if (v == 0.0) return signbit(v) ? "-0.0" : "0.0";
    char e[40]; int p;
    for (p = 1; p <= 17; p++) { snprintf(e, sizeof e, "%.*e", p - 1, v); if (strtod(e, NULL) == v) break; }
    char digits[24]; int nd = 0, neg = 0; const char* s = e;
    if (*s == '-') { neg = 1; s++; }
    for (; *s && *s != 'e'; s++) if (*s >= '0' && *s <= '9') digits[nd++] = *s;
    int exp = atoi(s + 1);
    while (nd > 1 && digits[nd - 1] == '0') nd--;
    char out[64]; int o = 0;
    if (neg) out[o++] = '-';
    if (exp >= -4 && exp < 16) {
        if (exp < 0) { out[o++] = '0'; out[o++] = '.'; for (int k = 0; k < -exp - 1; k++) out[o++] = '0'; for (int k = 0; k < nd; k++) out[o++] = digits[k]; }
        else {
            for (int k = 0; k <= exp; k++) out[o++] = k < nd ? digits[k] : '0';
            out[o++] = '.';
            if (nd > exp + 1) for (int k = exp + 1; k < nd; k++) out[o++] = digits[k]; else out[o++] = '0';
        }
    } else {
        out[o++] = digits[0];
        if (nd > 1) { out[o++] = '.'; for (int k = 1; k < nd; k++) out[o++] = digits[k]; }
        o += snprintf(out + o, sizeof out - o, "e%c%02d", exp < 0 ? '-' : '+', exp < 0 ? -exp : exp);
    }
    return ae_strn(out, o);
}
static ae_str ae_str_repr(ae_str s) {
    size_t n = strlen(s); char* p = (char*)ae_alloc(2 * n + 3); size_t o = 0; p[o++] = '"';
    for (size_t k = 0; k < n; k++) {
        if (s[k] == '"' || s[k] == '\\') p[o++] = '\\';
        if (s[k] == '\n') { p[o++] = '\\'; p[o++] = 'n'; continue; }
        p[o++] = s[k];
    }
    p[o++] = '"'; p[o] = 0; return p;
}
static int64_t ae_str_len(ae_str s) {        /* length in code points, like the AVM */
    int64_t n = 0; for (const unsigned char* p = (const unsigned char*)s; *p; p++) if ((*p & 0xC0) != 0x80) n++; return n;
}

/* ------------------------------------------------------------------ dec128 (portable 128-bit) */
typedef struct { uint64_t lo; uint64_t hi; } ae_dec;     /* two's complement, units of 10^-4 */
static ae_dec ae_dec_make(uint64_t hi, uint64_t lo) { ae_dec d; d.lo = lo; d.hi = hi; return d; }
static ae_dec ae_dec_from_i64(int64_t v) { ae_dec d; d.lo = (uint64_t)v; d.hi = v < 0 ? ~(uint64_t)0 : 0; return d; }
static int ae_dec_neg_p(ae_dec a) { return (int64_t)a.hi < 0; }
static ae_dec ae_dec_negate_raw(ae_dec a) { ae_dec r; r.lo = ~a.lo + 1; r.hi = ~a.hi + (r.lo == 0); return r; }
static ae_dec ae_dec_add(ae_dec a, ae_dec b) {
    ae_dec r; r.lo = a.lo + b.lo; r.hi = a.hi + b.hi + (r.lo < a.lo);
    if (ae_dec_neg_p(a) == ae_dec_neg_p(b) && ae_dec_neg_p(r) != ae_dec_neg_p(a)) ae_panic("dec128 overflow");
    return r;
}
static ae_dec ae_dec_sub(ae_dec a, ae_dec b) {
    ae_dec r; r.lo = a.lo - b.lo; r.hi = a.hi - b.hi - (a.lo < b.lo);
    if (ae_dec_neg_p(a) != ae_dec_neg_p(b) && ae_dec_neg_p(r) != ae_dec_neg_p(a)) ae_panic("dec128 overflow");
    return r;
}
static ae_dec ae_dec_neg(ae_dec a) {
    if (a.hi == 0x8000000000000000ULL && a.lo == 0) ae_panic("dec128 overflow");
    return ae_dec_negate_raw(a);
}
static int ae_dec_cmp(ae_dec a, ae_dec b) {
    if (a.hi != b.hi) return (int64_t)a.hi < (int64_t)b.hi ? -1 : 1;
    if (a.lo != b.lo) return a.lo < b.lo ? -1 : 1;
    return 0;
}
/* unsigned multi-limb helpers: little-endian uint32 limbs */
static void ae_u128_limbs(ae_dec m, uint32_t* L) { L[0] = (uint32_t)m.lo; L[1] = (uint32_t)(m.lo >> 32); L[2] = (uint32_t)m.hi; L[3] = (uint32_t)(m.hi >> 32); }
static uint32_t ae_limbs_divsmall(uint32_t* L, int n, uint32_t d) {      /* L /= d, returns remainder */
    uint64_t r = 0;
    for (int i = n - 1; i >= 0; i--) { uint64_t cur = (r << 32) | L[i]; L[i] = (uint32_t)(cur / d); r = cur % d; }
    return (uint32_t)r;
}
static void ae_limbs_addsmall(uint32_t* L, int n, uint32_t v) { uint64_t c = v; for (int i = 0; i < n && c; i++) { c += L[i]; L[i] = (uint32_t)c; c >>= 32; } }
static ae_dec ae_dec_from_mag(const uint32_t* L, int n, int neg) {
    for (int i = 4; i < n; i++) if (L[i]) ae_panic("dec128 overflow");
    ae_dec m; m.lo = (uint64_t)L[0] | ((uint64_t)L[1] << 32); m.hi = (uint64_t)L[2] | ((uint64_t)L[3] << 32);
    if (!neg) { if ((int64_t)m.hi < 0) ae_panic("dec128 overflow"); return m; }
    if ((int64_t)m.hi < 0 && !(m.hi == 0x8000000000000000ULL && m.lo == 0)) ae_panic("dec128 overflow");
    return ae_dec_negate_raw(m);
}
static ae_dec ae_dec_mul(ae_dec a, ae_dec b) {
    int neg = ae_dec_neg_p(a) != ae_dec_neg_p(b);
    ae_dec ma = ae_dec_neg_p(a) ? ae_dec_negate_raw(a) : a, mb = ae_dec_neg_p(b) ? ae_dec_negate_raw(b) : b;
    uint32_t A[4], B[4], P[9] = {0};
    ae_u128_limbs(ma, A); ae_u128_limbs(mb, B);
    for (int i = 0; i < 4; i++) { uint64_t c = 0; for (int j = 0; j < 4; j++) { uint64_t t = (uint64_t)A[i] * B[j] + P[i + j] + c; P[i + j] = (uint32_t)t; c = t >> 32; } P[i + 4] += (uint32_t)c; }
    uint32_t r = ae_limbs_divsmall(P, 8, 10000);
    if (2 * (uint64_t)r >= 10000) ae_limbs_addsmall(P, 8, 1);                  /* round half away from zero */
    int zero = 1; for (int i = 0; i < 8; i++) if (P[i]) zero = 0;
    return ae_dec_from_mag(P, 8, neg && !zero);
}
static ae_dec ae_dec_div(ae_dec a, ae_dec b) {
    if (b.lo == 0 && b.hi == 0) ae_panic("dec128 division by zero");
    int neg = ae_dec_neg_p(a) != ae_dec_neg_p(b);
    ae_dec ma = ae_dec_neg_p(a) ? ae_dec_negate_raw(a) : a, mb = ae_dec_neg_p(b) ? ae_dec_negate_raw(b) : b;
    uint32_t N[8] = {0}, D[4];
    ae_u128_limbs(ma, N); ae_u128_limbs(mb, D);
    uint64_t c = 0; for (int i = 0; i < 8; i++) { uint64_t t = (uint64_t)N[i] * 10000 + c; N[i] = (uint32_t)t; c = t >> 32; }
    /* binary long division: Q = N / D, R = N % D (R < D fits in 4 limbs + 1 bit) */
    uint32_t Q[8] = {0}, R[5] = {0};
    for (int bit = 255; bit >= 0; bit--) {
        uint32_t carry = (N[bit >> 5] >> (bit & 31)) & 1;
        for (int i = 0; i < 5; i++) { uint32_t nc = R[i] >> 31; R[i] = (R[i] << 1) | carry; carry = nc; }
        int ge = 1;                                    /* R >= D ? */
        if (R[4]) ge = 1; else for (int i = 3; i >= 0; i--) { if (R[i] != D[i]) { ge = R[i] > D[i]; break; } }
        if (ge) { int64_t bw = 0; for (int i = 0; i < 5; i++) { int64_t t = (int64_t)R[i] - (i < 4 ? D[i] : 0) - bw; bw = t < 0; R[i] = (uint32_t)t; } Q[bit >> 5] |= 1u << (bit & 31); }
    }
    /* round half away from zero: 2R >= D */
    uint32_t R2[5]; uint32_t cc = 0; for (int i = 0; i < 5; i++) { R2[i] = (R[i] << 1) | cc; cc = R[i] >> 31; }
    int ge = 1; if (R2[4] || cc) ge = 1; else for (int i = 3; i >= 0; i--) { if (R2[i] != D[i]) { ge = R2[i] > D[i]; break; } }
    if (ge) ae_limbs_addsmall(Q, 8, 1);
    int zero = 1; for (int i = 0; i < 8; i++) if (Q[i]) zero = 0;
    return ae_dec_from_mag(Q, 8, neg && !zero);
}
static ae_dec ae_dec_round(ae_dec a, int places) {
    uint32_t q = 1; for (int i = places; i < 4; i++) q *= 10;
    int neg = ae_dec_neg_p(a); ae_dec m = neg ? ae_dec_negate_raw(a) : a;
    uint32_t L[5] = {0}; ae_u128_limbs(m, L);
    uint32_t r = ae_limbs_divsmall(L, 4, q);
    if (2 * (uint64_t)r >= q) ae_limbs_addsmall(L, 5, 1);
    uint64_t c = 0; for (int i = 0; i < 5; i++) { uint64_t t = (uint64_t)L[i] * q + c; L[i] = (uint32_t)t; c = t >> 32; }
    return ae_dec_from_mag(L, 5, neg);
}
static ae_str ae_dec_str(ae_dec a) {            /* same text as the AVM: 2..4 fraction digits */
    int neg = ae_dec_neg_p(a); ae_dec m = neg ? ae_dec_negate_raw(a) : a;
    uint32_t L[4]; ae_u128_limbs(m, L);
    uint32_t frac = ae_limbs_divsmall(L, 4, 10000);
    char whole[48]; int n = 0;
    do { whole[n++] = (char)('0' + ae_limbs_divsmall(L, 4, 10)); } while (L[0] | L[1] | L[2] | L[3]);
    char out[64]; int o = 0; if (neg && (frac || n > 1 || whole[0] != '0')) out[o++] = '-';
    while (n) out[o++] = whole[--n];
    char f[5]; snprintf(f, sizeof f, "%04u", (unsigned)frac); int fl = 4; while (fl > 2 && f[fl - 1] == '0') fl--;
    out[o++] = '.'; memcpy(out + o, f, fl); o += fl;
    return ae_strn(out, o);
}
static double ae_dec_to_f64(ae_dec a) { int neg = ae_dec_neg_p(a); ae_dec m = neg ? ae_dec_negate_raw(a) : a;
    double v = ((double)m.hi * 18446744073709551616.0 + (double)m.lo) / 10000.0; return neg ? -v : v; }

/* ------------------------------------------------------------------ lists (value semantics) */
typedef struct { int64_t len, cap; size_t esz; char* data; } ae_list;
static ae_list ae_list_new(size_t esz, int64_t cap) { ae_list l; l.len = 0; l.cap = cap < 4 ? 4 : cap; l.esz = esz; l.data = (char*)ae_alloc(l.cap * esz); return l; }
static void* ae_list_push(ae_list* l) {
    if (l->len == l->cap) { int64_t nc = l->cap * 2; char* nd = (char*)ae_alloc(nc * l->esz); memcpy(nd, l->data, l->len * l->esz); l->data = nd; l->cap = nc; }
    return l->data + (l->len++) * l->esz;
}
static void* ae_list_at(ae_list l, int64_t i) { return l.data + ae_index(i, l.len) * l.esz; }
static ae_list ae_list_copy(ae_list l) { ae_list c = ae_list_new(l.esz, l.len); memcpy(c.data, l.data, l.len * l.esz); c.len = l.len; return c; }

/* ------------------------------------------------------------------ parallel for (worker pool) */
typedef struct { void (*body)(void* ctx, int64_t i); void* ctx; int64_t n; volatile long next; } ae_pfor;
static void ae_pfor_worker(void* p) {
    ae_pfor* job = (ae_pfor*)p;
    for (;;) { long i = ae_atomic_inc(&job->next); if (i >= job->n) break; job->body(job->ctx, i); }
}
static int ae_threads_override = 0;
static void ae_parallel_for(int64_t n, void (*body)(void*, int64_t), void* ctx) {
    ae_pfor job; job.body = body; job.ctx = ctx; job.n = n; job.next = 0;
    int t = ae_threads_override > 0 ? ae_threads_override : ae_hw_threads();
    if (t > n) t = (int)n;
    if (t <= 1) { ae_pfor_worker(&job); return; }
    ae_thread* ts = (ae_thread*)malloc(sizeof(ae_thread) * t);
    for (int k = 1; k < t; k++) ts[k] = ae_thread_spawn(ae_pfor_worker, &job);
    ae_pfor_worker(&job);                    /* the calling thread works too */
    for (int k = 1; k < t; k++) ae_thread_join(ts[k]);
    free(ts);
}
typedef struct { ae_mutex m; ae_str err; } ae_errslot;
static void ae_errslot_init(ae_errslot* e) { ae_mutex_init(&e->m); e->err = NULL; }
static void ae_errslot_set(ae_errslot* e, ae_str msg) { ae_lock(&e->m); if (!e->err) e->err = msg; ae_unlock(&e->m); }


/* Aether runtime: decimal helpers shared by the native backend and aetherc. */
static ae_dec ae_dec_int(int64_t v) {
    int neg = v < 0; uint64_t m = neg ? (uint64_t)0 - (uint64_t)v : (uint64_t)v;
    uint32_t L[5] = {(uint32_t)m, (uint32_t)(m >> 32), 0, 0, 0};
    uint64_t c = 0; for (int i = 0; i < 5; i++) { uint64_t t = (uint64_t)L[i] * 10000 + c; L[i] = (uint32_t)t; c = t >> 32; }
    return ae_dec_from_mag(L, 5, neg);
}
static ae_str ae_fmt_f64(double v, const char* spec) {
    char f[32], b[128]; snprintf(f, sizeof f, "%%%s", spec); snprintf(b, sizeof b, f, v); return ae_strn(b, strlen(b));
}
static ae_str ae_fmt_i64(int64_t v, const char* spec) {
    char f[32], b[128]; snprintf(f, sizeof f, "%%%sll%c", spec, 'd'); snprintf(b, sizeof b, f, (long long)v); return ae_strn(b, strlen(b));
}
static ae_str ae_dec_fixed(ae_dec d, int places) {      /* f"{x:.2f}" on a dec128 */
    ae_str s = ae_dec_str(ae_dec_round(d, places));
    const char* dot = strchr(s, '.'); size_t whole = dot - s, have = strlen(dot + 1);
    char* p = (char*)ae_alloc(whole + places + 2); memcpy(p, s, whole);
    if (places == 0) { p[whole] = 0; return p; }
    p[whole] = '.'; for (int k = 0; k < places; k++) p[whole + 1 + k] = k < (int)have ? dot[1 + k] : '0';
    p[whole + 1 + places] = 0; return p;
}
static ae_str ae_upper(ae_str s) { size_t n = strlen(s); char* p = (char*)ae_alloc(n + 1); for (size_t i = 0; i <= n; i++) p[i] = (s[i] >= 'a' && s[i] <= 'z') ? s[i] - 32 : s[i]; return p; }
static ae_str ae_lower(ae_str s) { size_t n = strlen(s); char* p = (char*)ae_alloc(n + 1); for (size_t i = 0; i <= n; i++) p[i] = (s[i] >= 'A' && s[i] <= 'Z') ? s[i] + 32 : s[i]; return p; }
static bool ae_starts(ae_str s, ae_str p) { return strncmp(s, p, strlen(p)) == 0; }
static bool ae_ends(ae_str s, ae_str p) { size_t a = strlen(s), b = strlen(p); return a >= b && strcmp(s + a - b, p) == 0; }
static ae_str ae_join(ae_list l, ae_str sep) {
    ae_str out = ""; for (int64_t i = 0; i < l.len; i++) { if (i) out = ae_concat(out, sep); out = ae_concat(out, ((ae_str*)l.data)[i]); } return out;
}
static void ae_println(ae_str s) { fputs(s, stdout); fputc('\n', stdout); }

/* ==========================================================================
 * Aether native M:N fiber scheduler, channels and timers (included after aether_rt.h)
 *
 *  - `spawn` creates a stackful fiber (64 KiB guarded stack by default,
 *    $AETHER_FIBER_STACK) instead of an OS thread; fibers are multiplexed onto
 *    one worker thread per hardware thread ($AETHER_FIBER_WORKERS).
 *  - Each worker owns a lock-free Chase-Lev work-stealing deque; idle workers
 *    steal from random victims, then take externally woken fibers from a shared
 *    injection queue, then sleep on a condition variable.
 *  - Blocking operations (channel send/recv on a full/empty channel, join,
 *    sleep, yield_now) *park* the calling fiber; the worker runs other fibers.
 *    Callers that are not fibers (the main thread, `parallel for` workers)
 *    block their OS thread on a condition variable instead, so both kinds of
 *    caller interoperate on the same channels.
 *  - Context switches: hand-written for x86-64 (SysV), AArch64 (AAPCS64) and
 *    RISC-V 64; the Win32 Fiber API on Windows. Other targets fall back to one
 *    OS thread per task; targets without threads (WASI) run tasks inline.
 * ========================================================================== */

static void ae_sleep_ms(double ms);
static void ae_yield(void);

#if defined(AE_NO_THREADS)
#  define AE_NO_FIBERS 1
#elif defined(_WIN32)
#  define AE_FIBER_WIN 1
#elif defined(__x86_64__) || defined(__aarch64__) || (defined(__riscv) && __riscv_xlen == 64)
#  define AE_FIBER_ASM 1
#  include <sys/mman.h>
#else
#  define AE_NO_FIBERS 1
#endif

/* ------------------------------------------------------------------ condition variables, monotonic time */
#if !defined(AE_NO_THREADS)
#  ifdef _WIN32
typedef CONDITION_VARIABLE ae_cond;
static void ae_cond_init(ae_cond* c) { InitializeConditionVariable(c); }
static void ae_cond_wait(ae_cond* c, ae_mutex* m) { ae_out_flush(); SleepConditionVariableCS(c, m, INFINITE); ae_prof_resync(); }
static void ae_cond_timedwait_ms(ae_cond* c, ae_mutex* m, int ms) { SleepConditionVariableCS(c, m, (DWORD)ms); }
static void ae_cond_signal(ae_cond* c) { WakeConditionVariable(c); }
static void ae_cond_broadcast(ae_cond* c) { WakeAllConditionVariable(c); }
static void ae_cond_destroy(ae_cond* c) { (void)c; }
static int64_t ae_mono_ns(void) {
    static LARGE_INTEGER f; LARGE_INTEGER c; if (!f.QuadPart) QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c); return (int64_t)((double)c.QuadPart * 1e9 / (double)f.QuadPart);
}
#  else
typedef pthread_cond_t ae_cond;
static void ae_cond_init(ae_cond* c) { pthread_cond_init(c, NULL); }
static void ae_cond_wait(ae_cond* c, ae_mutex* m) { ae_out_flush(); pthread_cond_wait(c, m); ae_prof_resync(); }
static void ae_cond_timedwait_ms(ae_cond* c, ae_mutex* m, int ms) {
    struct timespec ts; clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += ms / 1000; ts.tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
    pthread_cond_timedwait(c, m, &ts);
}
static void ae_cond_signal(ae_cond* c) { pthread_cond_signal(c); }
static void ae_cond_broadcast(ae_cond* c) { pthread_cond_broadcast(c); }
static void ae_cond_destroy(ae_cond* c) { pthread_cond_destroy(c); }
static int64_t ae_mono_ns(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec; }
#  endif
#endif

/* ------------------------------------------------------------------ fibers */
typedef struct ae_fiber {
    void* sp;                     /* saved stack pointer (asm switch) */
    void* win;                    /* Win32 fiber handle */
    void* stack; size_t stack_size;
    void (*fn)(void*); void* arg;
    volatile int state;           /* 0 runnable, 1 running, 2 parked, 3 done, 4 yielding */
    ae_mutex* unlock_after;       /* released by the scheduler once this fiber's context is saved */
    ae_frame* frames;             /* this fiber's traceback shadow stack */
    int64_t wake_at;
    struct ae_fiber* pool_next;   /* free list of finished fibers kept for reuse */
} ae_fiber;

#if defined(AE_FIBER_ASM)
#  if defined(__APPLE__)
#    define AE_ASM_SYM(n) "_" #n
#  else
#    define AE_ASM_SYM(n) #n
#  endif
void ae_ctx_swap(void** save_sp, void* load_sp);
void ae_fiber_entry_asm(void);
#  if defined(__x86_64__)
__asm__(
    ".text\n.globl " AE_ASM_SYM(ae_ctx_swap) "\n" AE_ASM_SYM(ae_ctx_swap) ":\n"
    "  pushq %rbp\n  pushq %rbx\n  pushq %r12\n  pushq %r13\n  pushq %r14\n  pushq %r15\n"
    "  subq $8, %rsp\n  stmxcsr (%rsp)\n  fnstcw 4(%rsp)\n"
    "  movq %rsp, (%rdi)\n  movq %rsi, %rsp\n"
    "  ldmxcsr (%rsp)\n  fldcw 4(%rsp)\n  addq $8, %rsp\n"
    "  popq %r15\n  popq %r14\n  popq %r13\n  popq %r12\n  popq %rbx\n  popq %rbp\n"
    "  ret\n");
#  elif defined(__aarch64__)
__asm__(
    ".text\n.globl " AE_ASM_SYM(ae_ctx_swap) "\n.p2align 2\n" AE_ASM_SYM(ae_ctx_swap) ":\n"
    "  sub sp, sp, #176\n"
    "  stp x19, x20, [sp, #0]\n  stp x21, x22, [sp, #16]\n  stp x23, x24, [sp, #32]\n"
    "  stp x25, x26, [sp, #48]\n  stp x27, x28, [sp, #64]\n  stp x29, x30, [sp, #80]\n"
    "  stp d8, d9, [sp, #96]\n  stp d10, d11, [sp, #112]\n  stp d12, d13, [sp, #128]\n  stp d14, d15, [sp, #144]\n"
    "  mov x2, sp\n  str x2, [x0]\n  mov sp, x1\n"
    "  ldp x19, x20, [sp, #0]\n  ldp x21, x22, [sp, #16]\n  ldp x23, x24, [sp, #32]\n"
    "  ldp x25, x26, [sp, #48]\n  ldp x27, x28, [sp, #64]\n  ldp x29, x30, [sp, #80]\n"
    "  ldp d8, d9, [sp, #96]\n  ldp d10, d11, [sp, #112]\n  ldp d12, d13, [sp, #128]\n  ldp d14, d15, [sp, #144]\n"
    "  add sp, sp, #176\n  ret\n");
#  elif defined(__riscv)
__asm__(
    ".text\n.globl ae_ctx_swap\n.p2align 2\nae_ctx_swap:\n"
    "  addi sp, sp, -208\n"
    "  sd ra, 0(sp)\n  sd s0, 8(sp)\n  sd s1, 16(sp)\n  sd s2, 24(sp)\n  sd s3, 32(sp)\n  sd s4, 40(sp)\n"
    "  sd s5, 48(sp)\n  sd s6, 56(sp)\n  sd s7, 64(sp)\n  sd s8, 72(sp)\n  sd s9, 80(sp)\n  sd s10, 88(sp)\n  sd s11, 96(sp)\n"
    "  fsd fs0, 104(sp)\n  fsd fs1, 112(sp)\n  fsd fs2, 120(sp)\n  fsd fs3, 128(sp)\n  fsd fs4, 136(sp)\n  fsd fs5, 144(sp)\n"
    "  fsd fs6, 152(sp)\n  fsd fs7, 160(sp)\n  fsd fs8, 168(sp)\n  fsd fs9, 176(sp)\n  fsd fs10, 184(sp)\n  fsd fs11, 192(sp)\n"
    "  sd sp, 0(a0)\n  mv sp, a1\n"
    "  ld ra, 0(sp)\n  ld s0, 8(sp)\n  ld s1, 16(sp)\n  ld s2, 24(sp)\n  ld s3, 32(sp)\n  ld s4, 40(sp)\n"
    "  ld s5, 48(sp)\n  ld s6, 56(sp)\n  ld s7, 64(sp)\n  ld s8, 72(sp)\n  ld s9, 80(sp)\n  ld s10, 88(sp)\n  ld s11, 96(sp)\n"
    "  fld fs0, 104(sp)\n  fld fs1, 112(sp)\n  fld fs2, 120(sp)\n  fld fs3, 128(sp)\n  fld fs4, 136(sp)\n  fld fs5, 144(sp)\n"
    "  fld fs6, 152(sp)\n  fld fs7, 160(sp)\n  fld fs8, 168(sp)\n  fld fs9, 176(sp)\n  fld fs10, 184(sp)\n  fld fs11, 192(sp)\n"
    "  addi sp, sp, 208\n  ret\n");
#  endif
#endif

#if !defined(AE_NO_FIBERS)
/* ------------------------------------------------------------------ Chase-Lev work-stealing deque */
typedef struct { int64_t cap; ae_fiber* buf[]; } ae_dq_arr;
typedef struct { volatile int64_t top, bottom; ae_dq_arr* volatile arr; } ae_deque;
static ae_dq_arr* ae_dq_new_arr(int64_t cap) { ae_dq_arr* a = (ae_dq_arr*)malloc(sizeof(ae_dq_arr) + sizeof(ae_fiber*) * cap); a->cap = cap; return a; }
static void ae_dq_init(ae_deque* d) { d->top = 0; d->bottom = 0; d->arr = ae_dq_new_arr(1024); }
static void ae_dq_push(ae_deque* d, ae_fiber* f) {               /* owner only */
    int64_t b = __atomic_load_n(&d->bottom, __ATOMIC_RELAXED), t = __atomic_load_n(&d->top, __ATOMIC_ACQUIRE);
    ae_dq_arr* a = __atomic_load_n(&d->arr, __ATOMIC_RELAXED);
    if (b - t > a->cap - 1) {                                     /* grow (old arrays are kept: thieves may still read them) */
        ae_dq_arr* n = ae_dq_new_arr(a->cap * 2);
        for (int64_t i = t; i < b; i++) n->buf[i & (n->cap - 1)] = a->buf[i & (a->cap - 1)];
        __atomic_store_n(&d->arr, n, __ATOMIC_RELEASE); a = n;
    }
    a->buf[b & (a->cap - 1)] = f;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&d->bottom, b + 1, __ATOMIC_RELAXED);
}
static ae_fiber* ae_dq_pop(ae_deque* d) {                         /* owner only */
    int64_t b = __atomic_load_n(&d->bottom, __ATOMIC_RELAXED) - 1;
    ae_dq_arr* a = __atomic_load_n(&d->arr, __ATOMIC_RELAXED);
    __atomic_store_n(&d->bottom, b, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    int64_t t = __atomic_load_n(&d->top, __ATOMIC_RELAXED);
    ae_fiber* f = NULL;
    if (t <= b) {
        f = a->buf[b & (a->cap - 1)];
        if (t == b) {
            if (!__atomic_compare_exchange_n(&d->top, &t, t + 1, 0, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) f = NULL;
            __atomic_store_n(&d->bottom, b + 1, __ATOMIC_RELAXED);
        }
    } else {
        __atomic_store_n(&d->bottom, b + 1, __ATOMIC_RELAXED);
    }
    return f;
}
static ae_fiber* ae_dq_steal(ae_deque* d) {                       /* any thread */
    int64_t t = __atomic_load_n(&d->top, __ATOMIC_ACQUIRE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    int64_t b = __atomic_load_n(&d->bottom, __ATOMIC_ACQUIRE);
    if (t < b) {
        ae_dq_arr* a = __atomic_load_n(&d->arr, __ATOMIC_ACQUIRE);
        ae_fiber* f = a->buf[t & (a->cap - 1)];
        if (!__atomic_compare_exchange_n(&d->top, &t, t + 1, 0, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) return NULL;
        return f;
    }
    return NULL;
}

/* ------------------------------------------------------------------ workers */
typedef struct ae_worker {
    ae_deque dq;
    void* sched_sp;               /* scheduler context (asm) */
    void* sched_win;              /* scheduler fiber (Win32) */
    ae_fiber* current;
    int id;
    uint64_t rng;
    ae_fiber* volatile runnext;   /* a fiber woken by this worker's current fiber: run next on this core */
    volatile int64_t runnext_at;  /* when it was placed there: after 200 us other workers may steal it */
    int runnext_streak;           /* consecutive runnext picks (fairness: the shared queue is served every 64) */
    volatile int64_t slice_start; /* when the running fiber was switched in (0: none running) */
} ae_worker;

static ae_worker* ae_workers = NULL;
static int ae_nworkers = 0;
static volatile long ae_active = 1;     /* workers that run fibers (all of them once started) */
static volatile int ae_sched_started = 0;
static ae_mutex ae_sched_lock;                 /* injection queue, idle sleeping, startup */
static ae_cond ae_sched_cv;
static ae_fiber** ae_inject = NULL; static int64_t ae_inject_n = 0, ae_inject_cap = 0, ae_inject_head = 0;
static volatile long ae_fibers_live = 0;
static volatile long ae_fibers_parked = 0;   /* parked (channel, lock, socket or timer) and not yet woken */
static volatile long ae_idle = 0;
static volatile int ae_preempt_req = 0;  /* a fiber has run past its time slice (see ae_sysmon) */
static int64_t ae_slice_ns = 10000000;
static void ae_sysmon(void* arg);
static void ae_preempt_slow(void);
static void ae_fiber_recycle(struct ae_fiber* f);
static void ae_fiber_yield(void);
/* loop back-edges in compiled code: yield if this fiber's time slice is over */
#define AE_SAFEPOINT() do { AE_PROF_POINT(); if (__builtin_expect(ae_preempt_req, 0)) ae_preempt_slow(); } while (0)
static volatile long ae_spinning = 0;     /* idle workers busy-polling for work (at most one; see the worker loop) */
static inline long ae_atomic_load(volatile long* p) { return __atomic_load_n(p, __ATOMIC_SEQ_CST); }
static inline void ae_atomic_dec(volatile long* p) {
#  ifdef _WIN32
    InterlockedDecrement(p);
#  else
    __atomic_sub_fetch(p, 1, __ATOMIC_SEQ_CST);
#  endif
}
static inline void ae_cpu_relax(void) {
#  if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#  elif defined(__aarch64__)
    __asm__ volatile("yield");
#  endif
}
static _Thread_local ae_worker* ae_self_tls = NULL;
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline)) static ae_worker** ae_selfp(void) { __asm__ volatile("" ::: "memory"); return &ae_self_tls; }
#else
static ae_worker** ae_selfp(void) { return &ae_self_tls; }
#endif
#define ae_self (*ae_selfp())
/* Address space reserved per fiber stack (like a thread's): pages are only backed by memory once
   touched, so a fiber costs a page or two until it recurses deeply. Reserving is free on Linux and
   macOS (8 MiB, like a main thread) but costs ~35 us per fiber at 8 MiB on Windows, which reserves
   1 MiB (its default thread stack). $AETHER_FIBER_STACK overrides. */
#  if defined(_WIN32)
static size_t ae_fiber_stack = 1024 * 1024;
#  else
static size_t ae_fiber_stack = 8 * 1024 * 1024;
#  endif

/* timers: binary min-heap on wake_at */
static ae_fiber** ae_timers = NULL; static int64_t ae_ntimers = 0, ae_timers_cap = 0;
static ae_mutex ae_timer_lock;
static volatile int64_t ae_next_deadline = INT64_MAX;

static void ae_sched_start(void);
static void ae_switch_to_sched(ae_fiber* f);

static ae_fiber* ae_current_fiber(void) { return ae_self ? ae_self->current : NULL; }

static volatile long ae_stat_steals = 0, ae_stat_rnsteals = 0, ae_stat_inject = 0, ae_stat_sleeps = 0,
                     ae_stat_fifo = 0, ae_stat_runs = 0;
static void ae_sched_report(void) {
    fprintf(stderr, "[aether scheduler] workers=%d runs=%ld steals=%ld runnext-steals=%ld inject-pops=%ld "
            "fifo-pushes=%ld sleeps=%ld\n", ae_nworkers, (long)ae_stat_runs, (long)ae_stat_steals,
            (long)ae_stat_rnsteals, (long)ae_stat_inject, (long)ae_stat_fifo, (long)ae_stat_sleeps);
}
static int ae_sched_debug = 0;
#define AE_STAT(x) do { if (ae_sched_debug) ae_atomic_inc(&(x)); } while (0)
static void ae_inject_push_locked(ae_fiber* f) {
    if (ae_inject_n == ae_inject_cap) {
        int64_t nc = ae_inject_cap ? ae_inject_cap * 2 : 256;
        ae_fiber** n = (ae_fiber**)malloc(sizeof(ae_fiber*) * nc);
        for (int64_t i = 0; i < ae_inject_n; i++) n[i] = ae_inject[(ae_inject_head + i) % ae_inject_cap];
        free(ae_inject); ae_inject = n; ae_inject_cap = nc; ae_inject_head = 0;
    }
    ae_inject[(ae_inject_head + ae_inject_n) % ae_inject_cap] = f; ae_inject_n++;
}
static ae_fiber* ae_inject_pop_locked(void) {
    if (!ae_inject_n) return NULL;
    ae_fiber* f = ae_inject[ae_inject_head]; ae_inject_head = (ae_inject_head + 1) % ae_inject_cap; ae_inject_n--;
    return f;
}
/* FIFO through the shared queue (timers, wakeups from non-worker threads) */
static void ae_unpark_count(ae_fiber* f) {
    if (f->state != 2) return;                     /* a new or yielding fiber was not parked */
#  ifdef _WIN32
    InterlockedDecrement(&ae_fibers_parked);
#  else
    __atomic_sub_fetch(&ae_fibers_parked, 1, __ATOMIC_SEQ_CST);
#  endif
}
static void ae_enqueue_fifo(ae_fiber* f) {
    ae_unpark_count(f);
    f->state = 0;
    ae_lock(&ae_sched_lock);
    ae_inject_push_locked(f);
    AE_STAT(ae_stat_fifo);
    if (ae_idle > 0 && ae_atomic_load(&ae_spinning) == 0) ae_cond_signal(&ae_sched_cv);
    ae_unlock(&ae_sched_lock);
}
static void ae_enqueue(ae_fiber* f) {
    ae_unpark_count(f);
    f->state = 0;
    if (ae_self && ae_self->current != f) {
        ae_worker* w = ae_self;
        w->runnext_at = ae_mono_ns();
        ae_fiber* old = __atomic_exchange_n(&w->runnext, f, __ATOMIC_ACQ_REL);
        if (!old) return;                 /* the handoff stays on this core */
        f = old;
        ae_dq_push(&w->dq, f);
        /* Wake a sleeping worker only when this worker has a backlog it cannot run next itself:
           waking on every handoff makes thieves migrate fibers between cores on each message. */
        int64_t backlog = __atomic_load_n(&ae_self->dq.bottom, __ATOMIC_RELAXED) -
                          __atomic_load_n(&ae_self->dq.top, __ATOMIC_RELAXED);
        if (backlog > 1 && ae_atomic_load(&ae_idle) > 0 && ae_atomic_load(&ae_spinning) == 0) {
            ae_lock(&ae_sched_lock); ae_cond_signal(&ae_sched_cv); ae_unlock(&ae_sched_lock);
        }
        return;
    }
    ae_enqueue_fifo(f);
}
#define ae_wake ae_enqueue

/* park the current fiber; `held` (locked by the caller) is released once the fiber's context is saved */
static void ae_park(ae_mutex* held) {
    ae_fiber* f = ae_self->current;
    ae_out_flush();
    ae_atomic_inc(&ae_fibers_parked);
    f->state = 2; f->unlock_after = held;
    ae_switch_to_sched(f);
}

static void ae_timer_push(ae_fiber* f) {
    if (ae_ntimers == ae_timers_cap) { ae_timers_cap = ae_timers_cap ? ae_timers_cap * 2 : 64; ae_timers = (ae_fiber**)realloc(ae_timers, sizeof(ae_fiber*) * ae_timers_cap); }
    int64_t i = ae_ntimers++;
    while (i > 0) { int64_t p = (i - 1) / 2; if (ae_timers[p]->wake_at <= f->wake_at) break; ae_timers[i] = ae_timers[p]; i = p; }
    ae_timers[i] = f;
    ae_next_deadline = ae_timers[0]->wake_at;
}
static ae_fiber* ae_timer_pop(void) {
    ae_fiber* top = ae_timers[0]; ae_fiber* last = ae_timers[--ae_ntimers]; int64_t i = 0;
    for (;;) { int64_t c = 2 * i + 1; if (c >= ae_ntimers) break; if (c + 1 < ae_ntimers && ae_timers[c + 1]->wake_at < ae_timers[c]->wake_at) c++;
               if (last->wake_at <= ae_timers[c]->wake_at) break; ae_timers[i] = ae_timers[c]; i = c; }
    if (ae_ntimers) ae_timers[i] = last;
    ae_next_deadline = ae_ntimers ? ae_timers[0]->wake_at : INT64_MAX;
    return top;
}
static void ae_fire_timers(void) {
    if (ae_next_deadline > ae_mono_ns()) return;
    ae_lock(&ae_timer_lock);
    int64_t now = ae_mono_ns();
    while (ae_ntimers && ae_timers[0]->wake_at <= now) ae_enqueue_fifo(ae_timer_pop());   /* deadline order */
    ae_unlock(&ae_timer_lock);
}

/* ------------------------------------------------------------------ context switching */
static void ae_fiber_finish(ae_fiber* f) { f->state = 3; ae_switch_to_sched(f); }
static void ae_fiber_body(void) {
    for (;;) {                                       /* resumed again only after being recycled */
        ae_fiber* f = ae_self->current;
        f->fn(f->arg);
        ae_fiber_finish(ae_self->current);
    }
}
#  if defined(AE_FIBER_WIN)
static VOID CALLBACK ae_fiber_proc(LPVOID p) { (void)p; ae_thread_guard(); ae_fiber_body(); }
static void ae_switch_to_sched(ae_fiber* f) { f->frames = AE_TOPF; AE_TOPF = NULL; SwitchToFiber(ae_self->sched_win); }
static void ae_run_fiber(ae_worker* w, ae_fiber* f) { w->current = f; f->state = 1; AE_TOPF = f->frames; ae_prof_resync(); SwitchToFiber(f->win); }
static int ae_fiber_alloc(ae_fiber* f) {
    f->win = CreateFiberEx(0, ae_fiber_stack, FIBER_FLAG_FLOAT_SWITCH, ae_fiber_proc, f);
    return f->win != NULL;
}
static void ae_fiber_free(ae_fiber* f) { DeleteFiber(f->win); }
#  else
static void ae_fiber_trampoline(void) { ae_fiber_body(); }
static void ae_switch_to_sched(ae_fiber* f) { f->frames = AE_TOPF; AE_TOPF = NULL; ae_ctx_swap(&f->sp, ae_self->sched_sp); }
static void ae_run_fiber(ae_worker* w, ae_fiber* f) {
    w->current = f; f->state = 1; AE_TOPF = f->frames; ae_prof_resync();
    char* own = ae_guard_lo;
    ae_guard_lo = (char*)f->stack;                    /* its guard page: overflow reports point here */
    ae_ctx_swap(&w->sched_sp, f->sp);
    ae_guard_lo = own;
}
static int ae_fiber_alloc(ae_fiber* f) {
    long page = sysconf(_SC_PAGESIZE);
    size_t size = (ae_fiber_stack + page - 1) / page * page + page;           /* + guard page */
#    ifndef MAP_NORESERVE
#      define MAP_NORESERVE 0
#    endif
    char* mem = (char*)mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    if (mem == MAP_FAILED) return 0;
    mprotect(mem, page, PROT_NONE);
    f->stack = mem; f->stack_size = size;
    uintptr_t top = ((uintptr_t)(mem + size)) & ~(uintptr_t)15;
#    if defined(__x86_64__)
    uint64_t* s = (uint64_t*)top;
    *--s = 0;                                         /* fake return slot keeps entry alignment */
    *--s = (uint64_t)(uintptr_t)ae_fiber_trampoline;  /* `ret` target */
    for (int i = 0; i < 6; i++) *--s = 0;             /* rbp rbx r12 r13 r14 r15 */
    *--s = (uint64_t)0x037F << 32 | 0x1F80;           /* fpcw : mxcsr */
    f->sp = s;
#    elif defined(__aarch64__)
    uint64_t* s = (uint64_t*)(top - 176);
    memset(s, 0, 176);
    s[11] = (uint64_t)(uintptr_t)ae_fiber_trampoline; /* x30 (lr) */
    f->sp = s;
#    elif defined(__riscv)
    uint64_t* s = (uint64_t*)(top - 208);
    memset(s, 0, 208);
    s[0] = (uint64_t)(uintptr_t)ae_fiber_trampoline;  /* ra */
    f->sp = s;
#    endif
    return 1;
}
static void ae_fiber_free(ae_fiber* f) { munmap(f->stack, f->stack_size); }
#  endif

static ae_fiber* ae_find_work(ae_worker* w) {
    ae_fiber* f = __atomic_exchange_n(&w->runnext, NULL, __ATOMIC_ACQ_REL);
    if (f) {
        if (w->runnext_streak < 64) { w->runnext_streak++; return f; }
        w->runnext_streak = 0;
        ae_enqueue_fifo(f);               /* fairness: older queued work runs first */
    }
    f = ae_dq_pop(&w->dq);
    if (f) { w->runnext_streak = 0; return f; }
    if (__atomic_load_n(&ae_inject_n, __ATOMIC_ACQUIRE)) {
        ae_lock(&ae_sched_lock);
        f = ae_inject_pop_locked();
        ae_unlock(&ae_sched_lock);
        if (f) { AE_STAT(ae_stat_inject); return f; }
    }
    long active = __atomic_load_n(&ae_active, __ATOMIC_ACQUIRE);
    for (int k = 0; k < active; k++) {
        w->rng = w->rng * 6364136223846793005ULL + 1442695040888963407ULL;
        ae_worker* v = &ae_workers[(w->rng >> 33) % active];
        if (v != w && (f = ae_dq_steal(&v->dq)) != NULL) { ae_atomic_inc(&ae_stat_steals); return f; }
    }
    /* a runnext fiber stuck behind a long-running fiber on its worker may be taken after 200 us */
    int64_t now = ae_mono_ns();
    for (int k = 0; k < active; k++) {
        ae_worker* v = &ae_workers[k];
        ae_fiber* r = v->runnext;
        if (v != w && r && now - v->runnext_at > 200000 &&
                __atomic_compare_exchange_n(&v->runnext, &r, NULL, 0, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
            { AE_STAT(ae_stat_rnsteals); return r; }
    }
    return NULL;
}

static void ae_worker_loop(ae_worker* w) {
    ae_self = w;
#  if defined(AE_FIBER_WIN)
    w->sched_win = ConvertThreadToFiber(NULL);
#  endif
    for (;;) {
        ae_fire_timers();
        ae_fiber* f = ae_find_work(w);
        long none = 0;
        if (!f && ae_nworkers > 1 && ae_atomic_load(&ae_spinning) == 0 &&
                __atomic_compare_exchange_n(&ae_spinning, &none, 1, 0, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED)) {
            int64_t until = ae_mono_ns() + 50000;
            do {
                for (int k = 0; k < 32; k++) ae_cpu_relax();
                f = ae_find_work(w);
            } while (!f && ae_mono_ns() < until);
            __atomic_sub_fetch(&ae_spinning, 1, __ATOMIC_SEQ_CST);
            /* hand the spinning role on: more queued work may need another worker */
            if (f && __atomic_load_n(&ae_inject_n, __ATOMIC_ACQUIRE) && ae_atomic_load(&ae_idle) > 0) {
                ae_lock(&ae_sched_lock); ae_cond_signal(&ae_sched_cv); ae_unlock(&ae_sched_lock);
            }
        }
        if (!f) {
            ae_lock(&ae_sched_lock);
            if (!ae_inject_n) {
                ae_atomic_inc(&ae_idle);
                int64_t wait = ae_next_deadline == INT64_MAX ? 50 : (ae_next_deadline - ae_mono_ns()) / 1000000;
                if (wait > 50) wait = 50;
                AE_STAT(ae_stat_sleeps);
                if (wait > 0) ae_cond_timedwait_ms(&ae_sched_cv, &ae_sched_lock, (int)wait);
#  ifdef _WIN32
                InterlockedDecrement(&ae_idle);
#  else
                __atomic_sub_fetch(&ae_idle, 1, __ATOMIC_SEQ_CST);
#  endif
            }
            ae_unlock(&ae_sched_lock);
            continue;
        }
        AE_STAT(ae_stat_runs);
        w->slice_start = ae_mono_ns();
        ae_run_fiber(w, f);
        w->slice_start = 0;
        /* back on the scheduler: the fiber parked, yielded or finished */
        w->current = NULL;
        AE_TOPF = NULL;
        /* Read everything we need *before* releasing the fiber's lock: once it is released, another
           worker may wake, run and free the fiber, so `f` must not be touched afterwards. */
        int st = f->state;
        ae_mutex* held = f->unlock_after;
        if (held) {
            f->unlock_after = NULL;
            ae_unlock(held);
            continue;
        }
        if (st == 3) {
            ae_fiber_recycle(f);
#  ifdef _WIN32
            InterlockedDecrement(&ae_fibers_live);
#  else
            __atomic_sub_fetch(&ae_fibers_live, 1, __ATOMIC_SEQ_CST);
#  endif
        }
        else if (st == 4) ae_enqueue_fifo(f);          /* yielded or preempted: back of the line */
    }
}
static void ae_worker_thread(void* p) { ae_worker_loop((ae_worker*)p); }

static void ae_sched_start(void) {
    ae_lock(&ae_sched_lock);
    if (!ae_sched_started) {
        const char* s = getenv("AETHER_FIBER_WORKERS");
        /* one worker per core */
        int hw = ae_hw_threads();
        int n = s ? atoi(s) : (ae_threads_override > 0 ? ae_threads_override : hw);
        if (n < 1) n = 1;
        const char* st = getenv("AETHER_FIBER_STACK");
        if (st && atol(st) >= 16384) ae_fiber_stack = (size_t)atol(st);
        ae_workers = (ae_worker*)calloc(n, sizeof(ae_worker));
        for (int i = 0; i < n; i++) { ae_dq_init(&ae_workers[i].dq); ae_workers[i].id = i; ae_workers[i].rng = 0x9E3779B97F4A7C15ULL * (i + 1); }
        ae_nworkers = n;
        if (getenv("AETHER_SCHED_DEBUG")) { ae_sched_debug = 1; atexit(ae_sched_report); }
        ae_active = n;
        __atomic_store_n(&ae_sched_started, 1, __ATOMIC_RELEASE);
        for (int i = 0; i < n; i++) ae_thread_spawn(ae_worker_thread, &ae_workers[i]);
        const char* ts = getenv("AETHER_TIMESLICE_MS");
        if (ts && atoi(ts) > 0) ae_slice_ns = (int64_t)atoi(ts) * 1000000;
        ae_thread_spawn(ae_sysmon, NULL);
    }
    ae_unlock(&ae_sched_lock);
}

/* ------------------------------------------------------------------ preemption
   A fiber that runs longer than its time slice (10 ms, $AETHER_TIMESLICE_MS) without blocking is asked to
   yield: a monitor thread raises `ae_preempt_req`, and every loop iteration in compiled code checks it
   (AE_SAFEPOINT: one load of a global and a predicted-not-taken branch). The fiber whose slice is over
   yields to the back of the shared queue; others carry on. */
static void ae_sysmon(void* arg) {
    (void)arg;
    for (;;) {
        ae_sleep_ms(2);
        int64_t now = ae_mono_ns();
        int over = 0;
        for (int i = 0; i < ae_nworkers; i++) {
            int64_t t = ae_workers[i].slice_start;
            if (t && now - t > ae_slice_ns) { over = 1; break; }
        }
        if (over != ae_preempt_req) ae_preempt_req = over;
    }
}
static void ae_preempt_slow(void) {
    ae_worker* w = ae_self;
    if (!w || !w->current) return;                       /* main thread or an OS thread: not a fiber */
    int64_t t = w->slice_start;
    if (t && ae_mono_ns() - t > ae_slice_ns) ae_fiber_yield();
}

/* Finished fibers keep their stack for the next `spawn` (reserving and releasing 8 MiB of address space
   per fiber is the expensive part of creating one). The pool is bounded; on Linux a pooled stack's
   pages beyond the first 64 KiB are returned to the OS, so one deep recursion does not pin memory. */
#define AE_POOL_MAX 1024
static ae_fiber* ae_pool = NULL;
static int ae_pool_n = 0;
static ae_mutex ae_pool_lock;
static void ae_fiber_recycle(ae_fiber* f) {
#  if !defined(AE_FIBER_WIN)
    long page = sysconf(_SC_PAGESIZE);
    size_t keep = 64 * 1024 + (size_t)page;
    if (f->stack_size > keep)
        madvise(f->stack, f->stack_size - keep, MADV_DONTNEED);    /* low addresses: the deep end */
#  endif
    ae_lock(&ae_pool_lock);
    if (ae_pool_n < AE_POOL_MAX) {
        f->pool_next = ae_pool; ae_pool = f; ae_pool_n++;
        ae_unlock(&ae_pool_lock);
        return;
    }
    ae_unlock(&ae_pool_lock);
    ae_fiber_free(f); free(f);
}

/* create a fiber running fn(arg) and make it runnable */
static long ae_sched_steals_total(void) { return ae_stat_steals; }
static volatile long ae_fibers_spawned = 0;
static long ae_fibers_spawned_total(void) { return ae_fibers_spawned; }
static void ae_go(void (*fn)(void*), void* arg) {
    if (!ae_sched_started) ae_sched_start();
    ae_atomic_inc(&ae_fibers_spawned);
    ae_lock(&ae_pool_lock);
    ae_fiber* f = ae_pool;
    if (f) { ae_pool = f->pool_next; ae_pool_n--; }
    ae_unlock(&ae_pool_lock);
    if (f) {
        f->pool_next = NULL; f->frames = NULL; f->unlock_after = NULL; f->wake_at = 0;
    } else {
        f = (ae_fiber*)calloc(1, sizeof *f);
        if (!f || !ae_fiber_alloc(f)) ae_panic("out of memory for a fiber stack");
    }
    f->fn = fn; f->arg = arg;
    ae_atomic_inc(&ae_fibers_live);
    ae_enqueue(f);
}

static void ae_fiber_sleep_ms(double ms) {
    ae_fiber* f = ae_current_fiber();
    if (!f) { ae_sleep_ms(ms); return; }
    f->wake_at = ae_mono_ns() + (int64_t)(ms * 1e6);
    ae_lock(&ae_timer_lock);
    ae_timer_push(f);
    ae_park(&ae_timer_lock);
}
static void ae_fiber_yield(void) {
    ae_fiber* f = ae_current_fiber();
    if (!f) { ae_yield(); return; }
    ae_preempt_req = 0;                                   /* the monitor raises it again if still needed */
    f->state = 4; f->unlock_after = NULL;
    ae_switch_to_sched(f);
}
#endif  /* !AE_NO_FIBERS */

#if defined(AE_NO_FIBERS)
#  define AE_SAFEPOINT() AE_PROF_POINT()
static long ae_fibers_spawned_total(void) { return 0; }
static long ae_sched_steals_total(void) { return 0; }
#  define ae_fiber_sleep_ms ae_sleep_ms
#  define ae_fiber_yield ae_yield
static void ae_sched_quiesce(int64_t max_ms) { (void)max_ms; }
static void ae_sched_drain(void) {}
#else
/* wait (bounded) until every fiber has finished: used by leak accounting at exit */
static void ae_sched_quiesce(int64_t max_ms) {
    int64_t end = ae_mono_ns() + max_ms * 1000000LL;
    while (ae_fibers_live > 0 && ae_mono_ns() < end) ae_sleep_ms(1);
}
/* `main` has returned. As on the AVM, the program keeps running while some fiber can still make
   progress (runnable, running, or sleeping on a timer); fibers blocked for good on a channel or a socket
   are abandoned at exit. The timer lock gives a consistent snapshot: a timer's fiber is moved to the run
   queue (and unparked) while it is held. */
static void ae_sched_drain(void) {
    if (!ae_sched_started) return;
    for (;;) {
        ae_lock(&ae_timer_lock);
        long active = ae_fibers_live - ae_fibers_parked + (long)ae_ntimers;
        ae_unlock(&ae_timer_lock);
        if (active <= 0) return;
        ae_sleep_ms(1);
    }
}
#endif

static void ae_sched_init(void) {
#if !defined(AE_NO_FIBERS)
    ae_mutex_init(&ae_sched_lock); ae_mutex_init(&ae_pool_lock); ae_cond_init(&ae_sched_cv); ae_mutex_init(&ae_timer_lock);
#endif
}

/* ------------------------------------------------------------------ waiting for an event (fiber park or OS block) */
typedef struct ae_waiter {
    struct ae_waiter* next;
#if !defined(AE_NO_FIBERS)
    ae_fiber* fiber;
#endif
#if !defined(AE_NO_THREADS)
    ae_cond cv;
#endif
    void* slot;                   /* value exchanged with the peer */
    volatile int done;            /* 0 waiting, 1 completed, 2 woken by close */
} ae_waiter;

static void ae_waiter_init(ae_waiter* w, void* slot) {
    w->next = NULL; w->slot = slot; w->done = 0;
#if !defined(AE_NO_FIBERS)
    w->fiber = ae_current_fiber();
#endif
#if !defined(AE_NO_THREADS)
    if (
#  if !defined(AE_NO_FIBERS)
        !w->fiber
#  else
        1
#  endif
    ) ae_cond_init(&w->cv);
#endif
}
/* called with m held; returns with m released */
static void ae_waiter_wait(ae_waiter* w, ae_mutex* m) {
#if defined(AE_NO_THREADS)
    (void)w; ae_unlock(m); ae_panic("operation would block forever (this target has no threads)");
#else
#  if !defined(AE_NO_FIBERS)
    if (w->fiber) { ae_park(m); return; }
#  endif
    while (!w->done) ae_cond_wait(&w->cv, m);
    ae_unlock(m);
    ae_cond_destroy(&w->cv);
#endif
}
/* called with the waiter's lock held */
static void ae_waiter_wake(ae_waiter* w, int how) {
    w->done = how;
#if !defined(AE_NO_THREADS)
#  if !defined(AE_NO_FIBERS)
    if (w->fiber) { ae_wake(w->fiber); return; }
#  endif
    ae_cond_signal(&w->cv);
#endif
}

/* ------------------------------------------------------------------ channels (bounded MPMC) */
typedef struct {
    ae_mutex m; char* buf; size_t esz; int64_t cap, head, count; int closed;
    ae_waiter *recvq, *recvq_tail, *sendq, *sendq_tail;
} ae_chan;
static ae_chan* ae_chan_new(size_t esz, int64_t cap) {
    if (cap < 1) cap = 1;
    ae_chan* c = (ae_chan*)calloc(1, sizeof *c); ae_mutex_init(&c->m);
    c->buf = (char*)malloc(cap * esz); c->esz = esz; c->cap = cap; return c;
}
static void ae_q_push(ae_waiter** head, ae_waiter** tail, ae_waiter* w) { w->next = NULL; if (*tail) (*tail)->next = w; else *head = w; *tail = w; }
static ae_waiter* ae_q_pop(ae_waiter** head, ae_waiter** tail) { ae_waiter* w = *head; if (w) { *head = w->next; if (!*head) *tail = NULL; } return w; }
static void ae_chan_put(ae_chan* c, const void* v) { memcpy(c->buf + ((c->head + c->count) % c->cap) * c->esz, v, c->esz); c->count++; }
static void ae_chan_get(ae_chan* c, void* out) { memcpy(out, c->buf + c->head * c->esz, c->esz); c->head = (c->head + 1) % c->cap; c->count--; }
static void ae_chan_send(ae_chan* c, const void* v) {
    ae_lock(&c->m);
    if (c->closed) { ae_unlock(&c->m); ae_panic("send on closed channel"); }
    ae_waiter* r = ae_q_pop(&c->recvq, &c->recvq_tail);
    if (r) { memcpy(r->slot, v, c->esz); ae_waiter_wake(r, 1); ae_unlock(&c->m); return; }     /* direct hand-off */
    if (c->count < c->cap) { ae_chan_put(c, v); ae_unlock(&c->m); return; }
    ae_waiter w; ae_waiter_init(&w, (void*)v);
    ae_q_push(&c->sendq, &c->sendq_tail, &w);
    ae_waiter_wait(&w, &c->m);
    if (w.done == 2) ae_panic("send on closed channel");
}
static int ae_chan_take_locked(ae_chan* c, void* out) {
    if (!c->count) return 0;
    ae_chan_get(c, out);
    ae_waiter* s = ae_q_pop(&c->sendq, &c->sendq_tail);           /* a blocked sender fills the freed slot */
    if (s) { ae_chan_put(c, s->slot); ae_waiter_wake(s, 1); }
    return 1;
}
static int ae_chan_try_take(ae_chan* c, void* out) {               /* non-blocking (drain) */
    ae_lock(&c->m); int ok = ae_chan_take_locked(c, out); ae_unlock(&c->m); return ok;
}
static int ae_chan_recv(ae_chan* c, void* out) {                   /* blocking; 0 when closed and empty */
    ae_lock(&c->m);
    if (ae_chan_take_locked(c, out)) { ae_unlock(&c->m); return 1; }
    if (c->closed) { ae_unlock(&c->m); return 0; }
    ae_waiter w; ae_waiter_init(&w, out);
    ae_q_push(&c->recvq, &c->recvq_tail, &w);
    ae_waiter_wait(&w, &c->m);
    return w.done == 1;
}
static void ae_chan_close(ae_chan* c) {
    ae_lock(&c->m);
    c->closed = 1;
    ae_waiter* w;
    while ((w = ae_q_pop(&c->recvq, &c->recvq_tail))) ae_waiter_wake(w, 2);
    while ((w = ae_q_pop(&c->sendq, &c->sendq_tail))) ae_waiter_wake(w, 2);
    ae_unlock(&c->m);
}

/* Generated by tools/gen_unicase.py from Python 3.12.0 (Unicode 15.0.0). Do not edit. */
#ifndef AETHER_UNICASE_H
#define AETHER_UNICASE_H

static const uint32_t ae_uc_upper_cp[1525] = {
    0x61, 0x62, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x6B, 0x6C,
    0x6D, 0x6E, 0x6F, 0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
    0x79, 0x7A, 0xB5, 0xDF, 0xE0, 0xE1, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7,
    0xE8, 0xE9, 0xEA, 0xEB, 0xEC, 0xED, 0xEE, 0xEF, 0xF0, 0xF1, 0xF2, 0xF3,
    0xF4, 0xF5, 0xF6, 0xF8, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF, 0x101,
    0x103, 0x105, 0x107, 0x109, 0x10B, 0x10D, 0x10F, 0x111, 0x113, 0x115, 0x117, 0x119,
    0x11B, 0x11D, 0x11F, 0x121, 0x123, 0x125, 0x127, 0x129, 0x12B, 0x12D, 0x12F, 0x131,
    0x133, 0x135, 0x137, 0x13A, 0x13C, 0x13E, 0x140, 0x142, 0x144, 0x146, 0x148, 0x149,
    0x14B, 0x14D, 0x14F, 0x151, 0x153, 0x155, 0x157, 0x159, 0x15B, 0x15D, 0x15F, 0x161,
    0x163, 0x165, 0x167, 0x169, 0x16B, 0x16D, 0x16F, 0x171, 0x173, 0x175, 0x177, 0x17A,
    0x17C, 0x17E, 0x17F, 0x180, 0x183, 0x185, 0x188, 0x18C, 0x192, 0x195, 0x199, 0x19A,
    0x19E, 0x1A1, 0x1A3, 0x1A5, 0x1A8, 0x1AD, 0x1B0, 0x1B4, 0x1B6, 0x1B9, 0x1BD, 0x1BF,
    0x1C5, 0x1C6, 0x1C8, 0x1C9, 0x1CB, 0x1CC, 0x1CE, 0x1D0, 0x1D2, 0x1D4, 0x1D6, 0x1D8,
    0x1DA, 0x1DC, 0x1DD, 0x1DF, 0x1E1, 0x1E3, 0x1E5, 0x1E7, 0x1E9, 0x1EB, 0x1ED, 0x1EF,
    0x1F0, 0x1F2, 0x1F3, 0x1F5, 0x1F9, 0x1FB, 0x1FD, 0x1FF, 0x201, 0x203, 0x205, 0x207,
    0x209, 0x20B, 0x20D, 0x20F, 0x211, 0x213, 0x215, 0x217, 0x219, 0x21B, 0x21D, 0x21F,
    0x223, 0x225, 0x227, 0x229, 0x22B, 0x22D, 0x22F, 0x231, 0x233, 0x23C, 0x23F, 0x240,
    0x242, 0x247, 0x249, 0x24B, 0x24D, 0x24F, 0x250, 0x251, 0x252, 0x253, 0x254, 0x256,
    0x257, 0x259, 0x25B, 0x25C, 0x260, 0x261, 0x263, 0x265, 0x266, 0x268, 0x269, 0x26A,
    0x26B, 0x26C, 0x26F, 0x271, 0x272, 0x275, 0x27D, 0x280, 0x282, 0x283, 0x287, 0x288,
    0x289, 0x28A, 0x28B, 0x28C, 0x292, 0x29D, 0x29E, 0x345, 0x371, 0x373, 0x377, 0x37B,
    0x37C, 0x37D, 0x390, 0x3AC, 0x3AD, 0x3AE, 0x3AF, 0x3B0, 0x3B1, 0x3B2, 0x3B3, 0x3B4,
    0x3B5, 0x3B6, 0x3B7, 0x3B8, 0x3B9, 0x3BA, 0x3BB, 0x3BC, 0x3BD, 0x3BE, 0x3BF, 0x3C0,
    0x3C1, 0x3C2, 0x3C3, 0x3C4, 0x3C5, 0x3C6, 0x3C7, 0x3C8, 0x3C9, 0x3CA, 0x3CB, 0x3CC,
    0x3CD, 0x3CE, 0x3D0, 0x3D1, 0x3D5, 0x3D6, 0x3D7, 0x3D9, 0x3DB, 0x3DD, 0x3DF, 0x3E1,
    0x3E3, 0x3E5, 0x3E7, 0x3E9, 0x3EB, 0x3ED, 0x3EF, 0x3F0, 0x3F1, 0x3F2, 0x3F3, 0x3F5,
    0x3F8, 0x3FB, 0x430, 0x431, 0x432, 0x433, 0x434, 0x435, 0x436, 0x437, 0x438, 0x439,
    0x43A, 0x43B, 0x43C, 0x43D, 0x43E, 0x43F, 0x440, 0x441, 0x442, 0x443, 0x444, 0x445,
    0x446, 0x447, 0x448, 0x449, 0x44A, 0x44B, 0x44C, 0x44D, 0x44E, 0x44F, 0x450, 0x451,
    0x452, 0x453, 0x454, 0x455, 0x456, 0x457, 0x458, 0x459, 0x45A, 0x45B, 0x45C, 0x45D,
    0x45E, 0x45F, 0x461, 0x463, 0x465, 0x467, 0x469, 0x46B, 0x46D, 0x46F, 0x471, 0x473,
    0x475, 0x477, 0x479, 0x47B, 0x47D, 0x47F, 0x481, 0x48B, 0x48D, 0x48F, 0x491, 0x493,
    0x495, 0x497, 0x499, 0x49B, 0x49D, 0x49F, 0x4A1, 0x4A3, 0x4A5, 0x4A7, 0x4A9, 0x4AB,
    0x4AD, 0x4AF, 0x4B1, 0x4B3, 0x4B5, 0x4B7, 0x4B9, 0x4BB, 0x4BD, 0x4BF, 0x4C2, 0x4C4,
    0x4C6, 0x4C8, 0x4CA, 0x4CC, 0x4CE, 0x4CF, 0x4D1, 0x4D3, 0x4D5, 0x4D7, 0x4D9, 0x4DB,
    0x4DD, 0x4DF, 0x4E1, 0x4E3, 0x4E5, 0x4E7, 0x4E9, 0x4EB, 0x4ED, 0x4EF, 0x4F1, 0x4F3,
    0x4F5, 0x4F7, 0x4F9, 0x4FB, 0x4FD, 0x4FF, 0x501, 0x503, 0x505, 0x507, 0x509, 0x50B,
    0x50D, 0x50F, 0x511, 0x513, 0x515, 0x517, 0x519, 0x51B, 0x51D, 0x51F, 0x521, 0x523,
    0x525, 0x527, 0x529, 0x52B, 0x52D, 0x52F, 0x561, 0x562, 0x563, 0x564, 0x565, 0x566,
    0x567, 0x568, 0x569, 0x56A, 0x56B, 0x56C, 0x56D, 0x56E, 0x56F, 0x570, 0x571, 0x572,
    0x573, 0x574, 0x575, 0x576, 0x577, 0x578, 0x579, 0x57A, 0x57B, 0x57C, 0x57D, 0x57E,
    0x57F, 0x580, 0x581, 0x582, 0x583, 0x584, 0x585, 0x586, 0x587, 0x10D0, 0x10D1, 0x10D2,
    0x10D3, 0x10D4, 0x10D5, 0x10D6, 0x10D7, 0x10D8, 0x10D9, 0x10DA, 0x10DB, 0x10DC, 0x10DD, 0x10DE,
    0x10DF, 0x10E0, 0x10E1, 0x10E2, 0x10E3, 0x10E4, 0x10E5, 0x10E6, 0x10E7, 0x10E8, 0x10E9, 0x10EA,
    0x10EB, 0x10EC, 0x10ED, 0x10EE, 0x10EF, 0x10F0, 0x10F1, 0x10F2, 0x10F3, 0x10F4, 0x10F5, 0x10F6,
    0x10F7, 0x10F8, 0x10F9, 0x10FA, 0x10FD, 0x10FE, 0x10FF, 0x13F8, 0x13F9, 0x13FA, 0x13FB, 0x13FC,
    0x13FD, 0x1C80, 0x1C81, 0x1C82, 0x1C83, 0x1C84, 0x1C85, 0x1C86, 0x1C87, 0x1C88, 0x1D79, 0x1D7D,
    0x1D8E, 0x1E01, 0x1E03, 0x1E05, 0x1E07, 0x1E09, 0x1E0B, 0x1E0D, 0x1E0F, 0x1E11, 0x1E13, 0x1E15,
    0x1E17, 0x1E19, 0x1E1B, 0x1E1D, 0x1E1F, 0x1E21, 0x1E23, 0x1E25, 0x1E27, 0x1E29, 0x1E2B, 0x1E2D,
    0x1E2F, 0x1E31, 0x1E33, 0x1E35, 0x1E37, 0x1E39, 0x1E3B, 0x1E3D, 0x1E3F, 0x1E41, 0x1E43, 0x1E45,
    0x1E47, 0x1E49, 0x1E4B, 0x1E4D, 0x1E4F, 0x1E51, 0x1E53, 0x1E55, 0x1E57, 0x1E59, 0x1E5B, 0x1E5D,
    0x1E5F, 0x1E61, 0x1E63, 0x1E65, 0x1E67, 0x1E69, 0x1E6B, 0x1E6D, 0x1E6F, 0x1E71, 0x1E73, 0x1E75,
    0x1E77, 0x1E79, 0x1E7B, 0x1E7D, 0x1E7F, 0x1E81, 0x1E83, 0x1E85, 0x1E87, 0x1E89, 0x1E8B, 0x1E8D,
    0x1E8F, 0x1E91, 0x1E93, 0x1E95, 0x1E96, 0x1E97, 0x1E98, 0x1E99, 0x1E9A, 0x1E9B, 0x1EA1, 0x1EA3,
    0x1EA5, 0x1EA7, 0x1EA9, 0x1EAB, 0x1EAD, 0x1EAF, 0x1EB1, 0x1EB3, 0x1EB5, 0x1EB7, 0x1EB9, 0x1EBB,
    0x1EBD, 0x1EBF, 0x1EC1, 0x1EC3, 0x1EC5, 0x1EC7, 0x1EC9, 0x1ECB, 0x1ECD, 0x1ECF, 0x1ED1, 0x1ED3,
    0x1ED5, 0x1ED7, 0x1ED9, 0x1EDB, 0x1EDD, 0x1EDF, 0x1EE1, 0x1EE3, 0x1EE5, 0x1EE7, 0x1EE9, 0x1EEB,
    0x1EED, 0x1EEF, 0x1EF1, 0x1EF3, 0x1EF5, 0x1EF7, 0x1EF9, 0x1EFB, 0x1EFD, 0x1EFF, 0x1F00, 0x1F01,
    0x1F02, 0x1F03, 0x1F04, 0x1F05, 0x1F06, 0x1F07, 0x1F10, 0x1F11, 0x1F12, 0x1F13, 0x1F14, 0x1F15,
    0x1F20, 0x1F21, 0x1F22, 0x1F23, 0x1F24, 0x1F25, 0x1F26, 0x1F27, 0x1F30, 0x1F31, 0x1F32, 0x1F33,
    0x1F34, 0x1F35, 0x1F36, 0x1F37, 0x1F40, 0x1F41, 0x1F42, 0x1F43, 0x1F44, 0x1F45, 0x1F50, 0x1F51,
    0x1F52, 0x1F53, 0x1F54, 0x1F55, 0x1F56, 0x1F57, 0x1F60, 0x1F61, 0x1F62, 0x1F63, 0x1F64, 0x1F65,
    0x1F66, 0x1F67, 0x1F70, 0x1F71, 0x1F72, 0x1F73, 0x1F74, 0x1F75, 0x1F76, 0x1F77, 0x1F78, 0x1F79,
    0x1F7A, 0x1F7B, 0x1F7C, 0x1F7D, 0x1F80, 0x1F81, 0x1F82, 0x1F83, 0x1F84, 0x1F85, 0x1F86, 0x1F87,
    0x1F88, 0x1F89, 0x1F8A, 0x1F8B, 0x1F8C, 0x1F8D, 0x1F8E, 0x1F8F, 0x1F90, 0x1F91, 0x1F92, 0x1F93,
    0x1F94, 0x1F95, 0x1F96, 0x1F97, 0x1F98, 0x1F99, 0x1F9A, 0x1F9B, 0x1F9C, 0x1F9D, 0x1F9E, 0x1F9F,
    0x1FA0, 0x1FA1, 0x1FA2, 0x1FA3, 0x1FA4, 0x1FA5, 0x1FA6, 0x1FA7, 0x1FA8, 0x1FA9, 0x1FAA, 0x1FAB,
    0x1FAC, 0x1FAD, 0x1FAE, 0x1FAF, 0x1FB0, 0x1FB1, 0x1FB2, 0x1FB3, 0x1FB4, 0x1FB6, 0x1FB7, 0x1FBC,
    0x1FBE, 0x1FC2, 0x1FC3, 0x1FC4, 0x1FC6, 0x1FC7, 0x1FCC, 0x1FD0, 0x1FD1, 0x1FD2, 0x1FD3, 0x1FD6,
    0x1FD7, 0x1FE0, 0x1FE1, 0x1FE2, 0x1FE3, 0x1FE4, 0x1FE5, 0x1FE6, 0x1FE7, 0x1FF2, 0x1FF3, 0x1FF4,
    0x1FF6, 0x1FF7, 0x1FFC, 0x214E, 0x2170, 0x2171, 0x2172, 0x2173, 0x2174, 0x2175, 0x2176, 0x2177,
    0x2178, 0x2179, 0x217A, 0x217B, 0x217C, 0x217D, 0x217E, 0x217F, 0x2184, 0x24D0, 0x24D1, 0x24D2,
    0x24D3, 0x24D4, 0x24D5, 0x24D6, 0x24D7, 0x24D8, 0x24D9, 0x24DA, 0x24DB, 0x24DC, 0x24DD, 0x24DE,
    0x24DF, 0x24E0, 0x24E1, 0x24E2, 0x24E3, 0x24E4, 0x24E5, 0x24E6, 0x24E7, 0x24E8, 0x24E9, 0x2C30,
    0x2C31, 0x2C32, 0x2C33, 0x2C34, 0x2C35, 0x2C36, 0x2C37, 0x2C38, 0x2C39, 0x2C3A, 0x2C3B, 0x2C3C,
    0x2C3D, 0x2C3E, 0x2C3F, 0x2C40, 0x2C41, 0x2C42, 0x2C43, 0x2C44, 0x2C45, 0x2C46, 0x2C47, 0x2C48,
    0x2C49, 0x2C4A, 0x2C4B, 0x2C4C, 0x2C4D, 0x2C4E, 0x2C4F, 0x2C50, 0x2C51, 0x2C52, 0x2C53, 0x2C54,
    0x2C55, 0x2C56, 0x2C57, 0x2C58, 0x2C59, 0x2C5A, 0x2C5B, 0x2C5C, 0x2C5D, 0x2C5E, 0x2C5F, 0x2C61,
    0x2C65, 0x2C66, 0x2C68, 0x2C6A, 0x2C6C, 0x2C73, 0x2C76, 0x2C81, 0x2C83, 0x2C85, 0x2C87, 0x2C89,
    0x2C8B, 0x2C8D, 0x2C8F, 0x2C91, 0x2C93, 0x2C95, 0x2C97, 0x2C99, 0x2C9B, 0x2C9D, 0x2C9F, 0x2CA1,
    0x2CA3, 0x2CA5, 0x2CA7, 0x2CA9, 0x2CAB, 0x2CAD, 0x2CAF, 0x2CB1, 0x2CB3, 0x2CB5, 0x2CB7, 0x2CB9,
    0x2CBB, 0x2CBD, 0x2CBF, 0x2CC1, 0x2CC3, 0x2CC5, 0x2CC7, 0x2CC9, 0x2CCB, 0x2CCD, 0x2CCF, 0x2CD1,
    0x2CD3, 0x2CD5, 0x2CD7, 0x2CD9, 0x2CDB, 0x2CDD, 0x2CDF, 0x2CE1, 0x2CE3, 0x2CEC, 0x2CEE, 0x2CF3,
    0x2D00, 0x2D01, 0x2D02, 0x2D03, 0x2D04, 0x2D05, 0x2D06, 0x2D07, 0x2D08, 0x2D09, 0x2D0A, 0x2D0B,
    0x2D0C, 0x2D0D, 0x2D0E, 0x2D0F, 0x2D10, 0x2D11, 0x2D12, 0x2D13, 0x2D14, 0x2D15, 0x2D16, 0x2D17,
    0x2D18, 0x2D19, 0x2D1A, 0x2D1B, 0x2D1C, 0x2D1D, 0x2D1E, 0x2D1F, 0x2D20, 0x2D21, 0x2D22, 0x2D23,
    0x2D24, 0x2D25, 0x2D27, 0x2D2D, 0xA641, 0xA643, 0xA645, 0xA647, 0xA649, 0xA64B, 0xA64D, 0xA64F,
    0xA651, 0xA653, 0xA655, 0xA657, 0xA659, 0xA65B, 0xA65D, 0xA65F, 0xA661, 0xA663, 0xA665, 0xA667,
    0xA669, 0xA66B, 0xA66D, 0xA681, 0xA683, 0xA685, 0xA687, 0xA689, 0xA68B, 0xA68D, 0xA68F, 0xA691,
    0xA693, 0xA695, 0xA697, 0xA699, 0xA69B, 0xA723, 0xA725, 0xA727, 0xA729, 0xA72B, 0xA72D, 0xA72F,
    0xA733, 0xA735, 0xA737, 0xA739, 0xA73B, 0xA73D, 0xA73F, 0xA741, 0xA743, 0xA745, 0xA747, 0xA749,
    0xA74B, 0xA74D, 0xA74F, 0xA751, 0xA753, 0xA755, 0xA757, 0xA759, 0xA75B, 0xA75D, 0xA75F, 0xA761,
    0xA763, 0xA765, 0xA767, 0xA769, 0xA76B, 0xA76D, 0xA76F, 0xA77A, 0xA77C, 0xA77F, 0xA781, 0xA783,
    0xA785, 0xA787, 0xA78C, 0xA791, 0xA793, 0xA794, 0xA797, 0xA799, 0xA79B, 0xA79D, 0xA79F, 0xA7A1,
    0xA7A3, 0xA7A5, 0xA7A7, 0xA7A9, 0xA7B5, 0xA7B7, 0xA7B9, 0xA7BB, 0xA7BD, 0xA7BF, 0xA7C1, 0xA7C3,
    0xA7C8, 0xA7CA, 0xA7D1, 0xA7D7, 0xA7D9, 0xA7F6, 0xAB53, 0xAB70, 0xAB71, 0xAB72, 0xAB73, 0xAB74,
    0xAB75, 0xAB76, 0xAB77, 0xAB78, 0xAB79, 0xAB7A, 0xAB7B, 0xAB7C, 0xAB7D, 0xAB7E, 0xAB7F, 0xAB80,
    0xAB81, 0xAB82, 0xAB83, 0xAB84, 0xAB85, 0xAB86, 0xAB87, 0xAB88, 0xAB89, 0xAB8A, 0xAB8B, 0xAB8C,
    0xAB8D, 0xAB8E, 0xAB8F, 0xAB90, 0xAB91, 0xAB92, 0xAB93, 0xAB94, 0xAB95, 0xAB96, 0xAB97, 0xAB98,
    0xAB99, 0xAB9A, 0xAB9B, 0xAB9C, 0xAB9D, 0xAB9E, 0xAB9F, 0xABA0, 0xABA1, 0xABA2, 0xABA3, 0xABA4,
    0xABA5, 0xABA6, 0xABA7, 0xABA8, 0xABA9, 0xABAA, 0xABAB, 0xABAC, 0xABAD, 0xABAE, 0xABAF, 0xABB0,
    0xABB1, 0xABB2, 0xABB3, 0xABB4, 0xABB5, 0xABB6, 0xABB7, 0xABB8, 0xABB9, 0xABBA, 0xABBB, 0xABBC,
    0xABBD, 0xABBE, 0xABBF, 0xFB00, 0xFB01, 0xFB02, 0xFB03, 0xFB04, 0xFB05, 0xFB06, 0xFB13, 0xFB14,
    0xFB15, 0xFB16, 0xFB17, 0xFF41, 0xFF42, 0xFF43, 0xFF44, 0xFF45, 0xFF46, 0xFF47, 0xFF48, 0xFF49,
    0xFF4A, 0xFF4B, 0xFF4C, 0xFF4D, 0xFF4E, 0xFF4F, 0xFF50, 0xFF51, 0xFF52, 0xFF53, 0xFF54, 0xFF55,
    0xFF56, 0xFF57, 0xFF58, 0xFF59, 0xFF5A, 0x10428, 0x10429, 0x1042A, 0x1042B, 0x1042C, 0x1042D, 0x1042E,
    0x1042F, 0x10430, 0x10431, 0x10432, 0x10433, 0x10434, 0x10435, 0x10436, 0x10437, 0x10438, 0x10439, 0x1043A,
    0x1043B, 0x1043C, 0x1043D, 0x1043E, 0x1043F, 0x10440, 0x10441, 0x10442, 0x10443, 0x10444, 0x10445, 0x10446,
    0x10447, 0x10448, 0x10449, 0x1044A, 0x1044B, 0x1044C, 0x1044D, 0x1044E, 0x1044F, 0x104D8, 0x104D9, 0x104DA,
    0x104DB, 0x104DC, 0x104DD, 0x104DE, 0x104DF, 0x104E0, 0x104E1, 0x104E2, 0x104E3, 0x104E4, 0x104E5, 0x104E6,
    0x104E7, 0x104E8, 0x104E9, 0x104EA, 0x104EB, 0x104EC, 0x104ED, 0x104EE, 0x104EF, 0x104F0, 0x104F1, 0x104F2,
    0x104F3, 0x104F4, 0x104F5, 0x104F6, 0x104F7, 0x104F8, 0x104F9, 0x104FA, 0x104FB, 0x10597, 0x10598, 0x10599,
    0x1059A, 0x1059B, 0x1059C, 0x1059D, 0x1059E, 0x1059F, 0x105A0, 0x105A1, 0x105A3, 0x105A4, 0x105A5, 0x105A6,
    0x105A7, 0x105A8, 0x105A9, 0x105AA, 0x105AB, 0x105AC, 0x105AD, 0x105AE, 0x105AF, 0x105B0, 0x105B1, 0x105B3,
    0x105B4, 0x105B5, 0x105B6, 0x105B7, 0x105B8, 0x105B9, 0x105BB, 0x105BC, 0x10CC0, 0x10CC1, 0x10CC2, 0x10CC3,
    0x10CC4, 0x10CC5, 0x10CC6, 0x10CC7, 0x10CC8, 0x10CC9, 0x10CCA, 0x10CCB, 0x10CCC, 0x10CCD, 0x10CCE, 0x10CCF,
    0x10CD0, 0x10CD1, 0x10CD2, 0x10CD3, 0x10CD4, 0x10CD5, 0x10CD6, 0x10CD7, 0x10CD8, 0x10CD9, 0x10CDA, 0x10CDB,
    0x10CDC, 0x10CDD, 0x10CDE, 0x10CDF, 0x10CE0, 0x10CE1, 0x10CE2, 0x10CE3, 0x10CE4, 0x10CE5, 0x10CE6, 0x10CE7,
    0x10CE8, 0x10CE9, 0x10CEA, 0x10CEB, 0x10CEC, 0x10CED, 0x10CEE, 0x10CEF, 0x10CF0, 0x10CF1, 0x10CF2, 0x118C0,
    0x118C1, 0x118C2, 0x118C3, 0x118C4, 0x118C5, 0x118C6, 0x118C7, 0x118C8, 0x118C9, 0x118CA, 0x118CB, 0x118CC,
    0x118CD, 0x118CE, 0x118CF, 0x118D0, 0x118D1, 0x118D2, 0x118D3, 0x118D4, 0x118D5, 0x118D6, 0x118D7, 0x118D8,
    0x118D9, 0x118DA, 0x118DB, 0x118DC, 0x118DD, 0x118DE, 0x118DF, 0x16E60, 0x16E61, 0x16E62, 0x16E63, 0x16E64,
    0x16E65, 0x16E66, 0x16E67, 0x16E68, 0x16E69, 0x16E6A, 0x16E6B, 0x16E6C, 0x16E6D, 0x16E6E, 0x16E6F, 0x16E70,
    0x16E71, 0x16E72, 0x16E73, 0x16E74, 0x16E75, 0x16E76, 0x16E77, 0x16E78, 0x16E79, 0x16E7A, 0x16E7B, 0x16E7C,
    0x16E7D, 0x16E7E, 0x16E7F, 0x1E922, 0x1E923, 0x1E924, 0x1E925, 0x1E926, 0x1E927, 0x1E928, 0x1E929, 0x1E92A,
    0x1E92B, 0x1E92C, 0x1E92D, 0x1E92E, 0x1E92F, 0x1E930, 0x1E931, 0x1E932, 0x1E933, 0x1E934, 0x1E935, 0x1E936,
    0x1E937, 0x1E938, 0x1E939, 0x1E93A, 0x1E93B, 0x1E93C, 0x1E93D, 0x1E93E, 0x1E93F, 0x1E940, 0x1E941, 0x1E942,
    0x1E943,
};
static const char* const ae_uc_upper_to[1525] = {
    "\x41", "\x42", "\x43", "\x44", "\x45", "\x46", "\x47", "\x48",
    "\x49", "\x4a", "\x4b", "\x4c", "\x4d", "\x4e", "\x4f", "\x50",
    "\x51", "\x52", "\x53", "\x54", "\x55", "\x56", "\x57", "\x58",
    "\x59", "\x5a", "\xce\x9c", "\x53\x53", "\xc3\x80", "\xc3\x81", "\xc3\x82", "\xc3\x83",
    "\xc3\x84", "\xc3\x85", "\xc3\x86", "\xc3\x87", "\xc3\x88", "\xc3\x89", "\xc3\x8a", "\xc3\x8b",
    "\xc3\x8c", "\xc3\x8d", "\xc3\x8e", "\xc3\x8f", "\xc3\x90", "\xc3\x91", "\xc3\x92", "\xc3\x93",
    "\xc3\x94", "\xc3\x95", "\xc3\x96", "\xc3\x98", "\xc3\x99", "\xc3\x9a", "\xc3\x9b", "\xc3\x9c",
    "\xc3\x9d", "\xc3\x9e", "\xc5\xb8", "\xc4\x80", "\xc4\x82", "\xc4\x84", "\xc4\x86", "\xc4\x88",
    "\xc4\x8a", "\xc4\x8c", "\xc4\x8e", "\xc4\x90", "\xc4\x92", "\xc4\x94", "\xc4\x96", "\xc4\x98",
    "\xc4\x9a", "\xc4\x9c", "\xc4\x9e", "\xc4\xa0", "\xc4\xa2", "\xc4\xa4", "\xc4\xa6", "\xc4\xa8",
    "\xc4\xaa", "\xc4\xac", "\xc4\xae", "\x49", "\xc4\xb2", "\xc4\xb4", "\xc4\xb6", "\xc4\xb9",
    "\xc4\xbb", "\xc4\xbd", "\xc4\xbf", "\xc5\x81", "\xc5\x83", "\xc5\x85", "\xc5\x87", "\xca\xbc\x4e",
    "\xc5\x8a", "\xc5\x8c", "\xc5\x8e", "\xc5\x90", "\xc5\x92", "\xc5\x94", "\xc5\x96", "\xc5\x98",
    "\xc5\x9a", "\xc5\x9c", "\xc5\x9e", "\xc5\xa0", "\xc5\xa2", "\xc5\xa4", "\xc5\xa6", "\xc5\xa8",
    "\xc5\xaa", "\xc5\xac", "\xc5\xae", "\xc5\xb0", "\xc5\xb2", "\xc5\xb4", "\xc5\xb6", "\xc5\xb9",
    "\xc5\xbb", "\xc5\xbd", "\x53", "\xc9\x83", "\xc6\x82", "\xc6\x84", "\xc6\x87", "\xc6\x8b",
    "\xc6\x91", "\xc7\xb6", "\xc6\x98", "\xc8\xbd", "\xc8\xa0", "\xc6\xa0", "\xc6\xa2", "\xc6\xa4",
    "\xc6\xa7", "\xc6\xac", "\xc6\xaf", "\xc6\xb3", "\xc6\xb5", "\xc6\xb8", "\xc6\xbc", "\xc7\xb7",
    "\xc7\x84", "\xc7\x84", "\xc7\x87", "\xc7\x87", "\xc7\x8a", "\xc7\x8a", "\xc7\x8d", "\xc7\x8f",
    "\xc7\x91", "\xc7\x93", "\xc7\x95", "\xc7\x97", "\xc7\x99", "\xc7\x9b", "\xc6\x8e", "\xc7\x9e",
    "\xc7\xa0", "\xc7\xa2", "\xc7\xa4", "\xc7\xa6", "\xc7\xa8", "\xc7\xaa", "\xc7\xac", "\xc7\xae",
    "\x4a\xcc\x8c", "\xc7\xb1", "\xc7\xb1", "\xc7\xb4", "\xc7\xb8", "\xc7\xba", "\xc7\xbc", "\xc7\xbe",
    "\xc8\x80", "\xc8\x82", "\xc8\x84", "\xc8\x86", "\xc8\x88", "\xc8\x8a", "\xc8\x8c", "\xc8\x8e",
    "\xc8\x90", "\xc8\x92", "\xc8\x94", "\xc8\x96", "\xc8\x98", "\xc8\x9a", "\xc8\x9c", "\xc8\x9e",
    "\xc8\xa2", "\xc8\xa4", "\xc8\xa6", "\xc8\xa8", "\xc8\xaa", "\xc8\xac", "\xc8\xae", "\xc8\xb0",
    "\xc8\xb2", "\xc8\xbb", "\xe2\xb1\xbe", "\xe2\xb1\xbf", "\xc9\x81", "\xc9\x86", "\xc9\x88", "\xc9\x8a",
    "\xc9\x8c", "\xc9\x8e", "\xe2\xb1\xaf", "\xe2\xb1\xad", "\xe2\xb1\xb0", "\xc6\x81", "\xc6\x86", "\xc6\x89",
    "\xc6\x8a", "\xc6\x8f", "\xc6\x90", "\xea\x9e\xab", "\xc6\x93", "\xea\x9e\xac", "\xc6\x94", "\xea\x9e\x8d",
    "\xea\x9e\xaa", "\xc6\x97", "\xc6\x96", "\xea\x9e\xae", "\xe2\xb1\xa2", "\xea\x9e\xad", "\xc6\x9c", "\xe2\xb1\xae",
    "\xc6\x9d", "\xc6\x9f", "\xe2\xb1\xa4", "\xc6\xa6", "\xea\x9f\x85", "\xc6\xa9", "\xea\x9e\xb1", "\xc6\xae",
    "\xc9\x84", "\xc6\xb1", "\xc6\xb2", "\xc9\x85", "\xc6\xb7", "\xea\x9e\xb2", "\xea\x9e\xb0", "\xce\x99",
    "\xcd\xb0", "\xcd\xb2", "\xcd\xb6", "\xcf\xbd", "\xcf\xbe", "\xcf\xbf", "\xce\x99\xcc\x88\xcc\x81", "\xce\x86",
    "\xce\x88", "\xce\x89", "\xce\x8a", "\xce\xa5\xcc\x88\xcc\x81", "\xce\x91", "\xce\x92", "\xce\x93", "\xce\x94",
    "\xce\x95", "\xce\x96", "\xce\x97", "\xce\x98", "\xce\x99", "\xce\x9a", "\xce\x9b", "\xce\x9c",
    "\xce\x9d", "\xce\x9e", "\xce\x9f", "\xce\xa0", "\xce\xa1", "\xce\xa3", "\xce\xa3", "\xce\xa4",
    "\xce\xa5", "\xce\xa6", "\xce\xa7", "\xce\xa8", "\xce\xa9", "\xce\xaa", "\xce\xab", "\xce\x8c",
    "\xce\x8e", "\xce\x8f", "\xce\x92", "\xce\x98", "\xce\xa6", "\xce\xa0", "\xcf\x8f", "\xcf\x98",
    "\xcf\x9a", "\xcf\x9c", "\xcf\x9e", "\xcf\xa0", "\xcf\xa2", "\xcf\xa4", "\xcf\xa6", "\xcf\xa8",
    "\xcf\xaa", "\xcf\xac", "\xcf\xae", "\xce\x9a", "\xce\xa1", "\xcf\xb9", "\xcd\xbf", "\xce\x95",
    "\xcf\xb7", "\xcf\xba", "\xd0\x90", "\xd0\x91", "\xd0\x92", "\xd0\x93", "\xd0\x94", "\xd0\x95",
    "\xd0\x96", "\xd0\x97", "\xd0\x98", "\xd0\x99", "\xd0\x9a", "\xd0\x9b", "\xd0\x9c", "\xd0\x9d",
    "\xd0\x9e", "\xd0\x9f", "\xd0\xa0", "\xd0\xa1", "\xd0\xa2", "\xd0\xa3", "\xd0\xa4", "\xd0\xa5",
    "\xd0\xa6", "\xd0\xa7", "\xd0\xa8", "\xd0\xa9", "\xd0\xaa", "\xd0\xab", "\xd0\xac", "\xd0\xad",
    "\xd0\xae", "\xd0\xaf", "\xd0\x80", "\xd0\x81", "\xd0\x82", "\xd0\x83", "\xd0\x84", "\xd0\x85",
    "\xd0\x86", "\xd0\x87", "\xd0\x88", "\xd0\x89", "\xd0\x8a", "\xd0\x8b", "\xd0\x8c", "\xd0\x8d",
    "\xd0\x8e", "\xd0\x8f", "\xd1\xa0", "\xd1\xa2", "\xd1\xa4", "\xd1\xa6", "\xd1\xa8", "\xd1\xaa",
    "\xd1\xac", "\xd1\xae", "\xd1\xb0", "\xd1\xb2", "\xd1\xb4", "\xd1\xb6", "\xd1\xb8", "\xd1\xba",
    "\xd1\xbc", "\xd1\xbe", "\xd2\x80", "\xd2\x8a", "\xd2\x8c", "\xd2\x8e", "\xd2\x90", "\xd2\x92",
    "\xd2\x94", "\xd2\x96", "\xd2\x98", "\xd2\x9a", "\xd2\x9c", "\xd2\x9e", "\xd2\xa0", "\xd2\xa2",
    "\xd2\xa4", "\xd2\xa6", "\xd2\xa8", "\xd2\xaa", "\xd2\xac", "\xd2\xae", "\xd2\xb0", "\xd2\xb2",
    "\xd2\xb4", "\xd2\xb6", "\xd2\xb8", "\xd2\xba", "\xd2\xbc", "\xd2\xbe", "\xd3\x81", "\xd3\x83",
    "\xd3\x85", "\xd3\x87", "\xd3\x89", "\xd3\x8b", "\xd3\x8d", "\xd3\x80", "\xd3\x90", "\xd3\x92",
    "\xd3\x94", "\xd3\x96", "\xd3\x98", "\xd3\x9a", "\xd3\x9c", "\xd3\x9e", "\xd3\xa0", "\xd3\xa2",
    "\xd3\xa4", "\xd3\xa6", "\xd3\xa8", "\xd3\xaa", "\xd3\xac", "\xd3\xae", "\xd3\xb0", "\xd3\xb2",
    "\xd3\xb4", "\xd3\xb6", "\xd3\xb8", "\xd3\xba", "\xd3\xbc", "\xd3\xbe", "\xd4\x80", "\xd4\x82",
    "\xd4\x84", "\xd4\x86", "\xd4\x88", "\xd4\x8a", "\xd4\x8c", "\xd4\x8e", "\xd4\x90", "\xd4\x92",
    "\xd4\x94", "\xd4\x96", "\xd4\x98", "\xd4\x9a", "\xd4\x9c", "\xd4\x9e", "\xd4\xa0", "\xd4\xa2",
    "\xd4\xa4", "\xd4\xa6", "\xd4\xa8", "\xd4\xaa", "\xd4\xac", "\xd4\xae", "\xd4\xb1", "\xd4\xb2",
    "\xd4\xb3", "\xd4\xb4", "\xd4\xb5", "\xd4\xb6", "\xd4\xb7", "\xd4\xb8", "\xd4\xb9", "\xd4\xba",
    "\xd4\xbb", "\xd4\xbc", "\xd4\xbd", "\xd4\xbe", "\xd4\xbf", "\xd5\x80", "\xd5\x81", "\xd5\x82",
    "\xd5\x83", "\xd5\x84", "\xd5\x85", "\xd5\x86", "\xd5\x87", "\xd5\x88", "\xd5\x89", "\xd5\x8a",
    "\xd5\x8b", "\xd5\x8c", "\xd5\x8d", "\xd5\x8e", "\xd5\x8f", "\xd5\x90", "\xd5\x91", "\xd5\x92",
    "\xd5\x93", "\xd5\x94", "\xd5\x95", "\xd5\x96", "\xd4\xb5\xd5\x92", "\xe1\xb2\x90", "\xe1\xb2\x91", "\xe1\xb2\x92",
    "\xe1\xb2\x93", "\xe1\xb2\x94", "\xe1\xb2\x95", "\xe1\xb2\x96", "\xe1\xb2\x97", "\xe1\xb2\x98", "\xe1\xb2\x99", "\xe1\xb2\x9a",
    "\xe1\xb2\x9b", "\xe1\xb2\x9c", "\xe1\xb2\x9d", "\xe1\xb2\x9e", "\xe1\xb2\x9f", "\xe1\xb2\xa0", "\xe1\xb2\xa1", "\xe1\xb2\xa2",
    "\xe1\xb2\xa3", "\xe1\xb2\xa4", "\xe1\xb2\xa5", "\xe1\xb2\xa6", "\xe1\xb2\xa7", "\xe1\xb2\xa8", "\xe1\xb2\xa9", "\xe1\xb2\xaa",
    "\xe1\xb2\xab", "\xe1\xb2\xac", "\xe1\xb2\xad", "\xe1\xb2\xae", "\xe1\xb2\xaf", "\xe1\xb2\xb0", "\xe1\xb2\xb1", "\xe1\xb2\xb2",
    "\xe1\xb2\xb3", "\xe1\xb2\xb4", "\xe1\xb2\xb5", "\xe1\xb2\xb6", "\xe1\xb2\xb7", "\xe1\xb2\xb8", "\xe1\xb2\xb9", "\xe1\xb2\xba",
    "\xe1\xb2\xbd", "\xe1\xb2\xbe", "\xe1\xb2\xbf", "\xe1\x8f\xb0", "\xe1\x8f\xb1", "\xe1\x8f\xb2", "\xe1\x8f\xb3", "\xe1\x8f\xb4",
    "\xe1\x8f\xb5", "\xd0\x92", "\xd0\x94", "\xd0\x9e", "\xd0\xa1", "\xd0\xa2", "\xd0\xa2", "\xd0\xaa",
    "\xd1\xa2", "\xea\x99\x8a", "\xea\x9d\xbd", "\xe2\xb1\xa3", "\xea\x9f\x86", "\xe1\xb8\x80", "\xe1\xb8\x82", "\xe1\xb8\x84",
    "\xe1\xb8\x86", "\xe1\xb8\x88", "\xe1\xb8\x8a", "\xe1\xb8\x8c", "\xe1\xb8\x8e", "\xe1\xb8\x90", "\xe1\xb8\x92", "\xe1\xb8\x94",
    "\xe1\xb8\x96", "\xe1\xb8\x98", "\xe1\xb8\x9a", "\xe1\xb8\x9c", "\xe1\xb8\x9e", "\xe1\xb8\xa0", "\xe1\xb8\xa2", "\xe1\xb8\xa4",
    "\xe1\xb8\xa6", "\xe1\xb8\xa8", "\xe1\xb8\xaa", "\xe1\xb8\xac", "\xe1\xb8\xae", "\xe1\xb8\xb0", "\xe1\xb8\xb2", "\xe1\xb8\xb4",
    "\xe1\xb8\xb6", "\xe1\xb8\xb8", "\xe1\xb8\xba", "\xe1\xb8\xbc", "\xe1\xb8\xbe", "\xe1\xb9\x80", "\xe1\xb9\x82", "\xe1\xb9\x84",
    "\xe1\xb9\x86", "\xe1\xb9\x88", "\xe1\xb9\x8a", "\xe1\xb9\x8c", "\xe1\xb9\x8e", "\xe1\xb9\x90", "\xe1\xb9\x92", "\xe1\xb9\x94",
    "\xe1\xb9\x96", "\xe1\xb9\x98", "\xe1\xb9\x9a", "\xe1\xb9\x9c", "\xe1\xb9\x9e", "\xe1\xb9\xa0", "\xe1\xb9\xa2", "\xe1\xb9\xa4",
    "\xe1\xb9\xa6", "\xe1\xb9\xa8", "\xe1\xb9\xaa", "\xe1\xb9\xac", "\xe1\xb9\xae", "\xe1\xb9\xb0", "\xe1\xb9\xb2", "\xe1\xb9\xb4",
    "\xe1\xb9\xb6", "\xe1\xb9\xb8", "\xe1\xb9\xba", "\xe1\xb9\xbc", "\xe1\xb9\xbe", "\xe1\xba\x80", "\xe1\xba\x82", "\xe1\xba\x84",
    "\xe1\xba\x86", "\xe1\xba\x88", "\xe1\xba\x8a", "\xe1\xba\x8c", "\xe1\xba\x8e", "\xe1\xba\x90", "\xe1\xba\x92", "\xe1\xba\x94",
    "\x48\xcc\xb1", "\x54\xcc\x88", "\x57\xcc\x8a", "\x59\xcc\x8a", "\x41\xca\xbe", "\xe1\xb9\xa0", "\xe1\xba\xa0", "\xe1\xba\xa2",
    "\xe1\xba\xa4", "\xe1\xba\xa6", "\xe1\xba\xa8", "\xe1\xba\xaa", "\xe1\xba\xac", "\xe1\xba\xae", "\xe1\xba\xb0", "\xe1\xba\xb2",
    "\xe1\xba\xb4", "\xe1\xba\xb6", "\xe1\xba\xb8", "\xe1\xba\xba", "\xe1\xba\xbc", "\xe1\xba\xbe", "\xe1\xbb\x80", "\xe1\xbb\x82",
    "\xe1\xbb\x84", "\xe1\xbb\x86", "\xe1\xbb\x88", "\xe1\xbb\x8a", "\xe1\xbb\x8c", "\xe1\xbb\x8e", "\xe1\xbb\x90", "\xe1\xbb\x92",
    "\xe1\xbb\x94", "\xe1\xbb\x96", "\xe1\xbb\x98", "\xe1\xbb\x9a", "\xe1\xbb\x9c", "\xe1\xbb\x9e", "\xe1\xbb\xa0", "\xe1\xbb\xa2",
    "\xe1\xbb\xa4", "\xe1\xbb\xa6", "\xe1\xbb\xa8", "\xe1\xbb\xaa", "\xe1\xbb\xac", "\xe1\xbb\xae", "\xe1\xbb\xb0", "\xe1\xbb\xb2",
    "\xe1\xbb\xb4", "\xe1\xbb\xb6", "\xe1\xbb\xb8", "\xe1\xbb\xba", "\xe1\xbb\xbc", "\xe1\xbb\xbe", "\xe1\xbc\x88", "\xe1\xbc\x89",
    "\xe1\xbc\x8a", "\xe1\xbc\x8b", "\xe1\xbc\x8c", "\xe1\xbc\x8d", "\xe1\xbc\x8e", "\xe1\xbc\x8f", "\xe1\xbc\x98", "\xe1\xbc\x99",
    "\xe1\xbc\x9a", "\xe1\xbc\x9b", "\xe1\xbc\x9c", "\xe1\xbc\x9d", "\xe1\xbc\xa8", "\xe1\xbc\xa9", "\xe1\xbc\xaa", "\xe1\xbc\xab",
    "\xe1\xbc\xac", "\xe1\xbc\xad", "\xe1\xbc\xae", "\xe1\xbc\xaf", "\xe1\xbc\xb8", "\xe1\xbc\xb9", "\xe1\xbc\xba", "\xe1\xbc\xbb",
    "\xe1\xbc\xbc", "\xe1\xbc\xbd", "\xe1\xbc\xbe", "\xe1\xbc\xbf", "\xe1\xbd\x88", "\xe1\xbd\x89", "\xe1\xbd\x8a", "\xe1\xbd\x8b",
    "\xe1\xbd\x8c", "\xe1\xbd\x8d", "\xce\xa5\xcc\x93", "\xe1\xbd\x99", "\xce\xa5\xcc\x93\xcc\x80", "\xe1\xbd\x9b", "\xce\xa5\xcc\x93\xcc\x81", "\xe1\xbd\x9d",
    "\xce\xa5\xcc\x93\xcd\x82", "\xe1\xbd\x9f", "\xe1\xbd\xa8", "\xe1\xbd\xa9", "\xe1\xbd\xaa", "\xe1\xbd\xab", "\xe1\xbd\xac", "\xe1\xbd\xad",
    "\xe1\xbd\xae", "\xe1\xbd\xaf", "\xe1\xbe\xba", "\xe1\xbe\xbb", "\xe1\xbf\x88", "\xe1\xbf\x89", "\xe1\xbf\x8a", "\xe1\xbf\x8b",
    "\xe1\xbf\x9a", "\xe1\xbf\x9b", "\xe1\xbf\xb8", "\xe1\xbf\xb9", "\xe1\xbf\xaa", "\xe1\xbf\xab", "\xe1\xbf\xba", "\xe1\xbf\xbb",
    "\xe1\xbc\x88\xce\x99", "\xe1\xbc\x89\xce\x99", "\xe1\xbc\x8a\xce\x99", "\xe1\xbc\x8b\xce\x99", "\xe1\xbc\x8c\xce\x99", "\xe1\xbc\x8d\xce\x99", "\xe1\xbc\x8e\xce\x99", "\xe1\xbc\x8f\xce\x99",
    "\xe1\xbc\x88\xce\x99", "\xe1\xbc\x89\xce\x99", "\xe1\xbc\x8a\xce\x99", "\xe1\xbc\x8b\xce\x99", "\xe1\xbc\x8c\xce\x99", "\xe1\xbc\x8d\xce\x99", "\xe1\xbc\x8e\xce\x99", "\xe1\xbc\x8f\xce\x99",
    "\xe1\xbc\xa8\xce\x99", "\xe1\xbc\xa9\xce\x99", "\xe1\xbc\xaa\xce\x99", "\xe1\xbc\xab\xce\x99", "\xe1\xbc\xac\xce\x99", "\xe1\xbc\xad\xce\x99", "\xe1\xbc\xae\xce\x99", "\xe1\xbc\xaf\xce\x99",
    "\xe1\xbc\xa8\xce\x99", "\xe1\xbc\xa9\xce\x99", "\xe1\xbc\xaa\xce\x99", "\xe1\xbc\xab\xce\x99", "\xe1\xbc\xac\xce\x99", "\xe1\xbc\xad\xce\x99", "\xe1\xbc\xae\xce\x99", "\xe1\xbc\xaf\xce\x99",
    "\xe1\xbd\xa8\xce\x99", "\xe1\xbd\xa9\xce\x99", "\xe1\xbd\xaa\xce\x99", "\xe1\xbd\xab\xce\x99", "\xe1\xbd\xac\xce\x99", "\xe1\xbd\xad\xce\x99", "\xe1\xbd\xae\xce\x99", "\xe1\xbd\xaf\xce\x99",
    "\xe1\xbd\xa8\xce\x99", "\xe1\xbd\xa9\xce\x99", "\xe1\xbd\xaa\xce\x99", "\xe1\xbd\xab\xce\x99", "\xe1\xbd\xac\xce\x99", "\xe1\xbd\xad\xce\x99", "\xe1\xbd\xae\xce\x99", "\xe1\xbd\xaf\xce\x99",
    "\xe1\xbe\xb8", "\xe1\xbe\xb9", "\xe1\xbe\xba\xce\x99", "\xce\x91\xce\x99", "\xce\x86\xce\x99", "\xce\x91\xcd\x82", "\xce\x91\xcd\x82\xce\x99", "\xce\x91\xce\x99",
    "\xce\x99", "\xe1\xbf\x8a\xce\x99", "\xce\x97\xce\x99", "\xce\x89\xce\x99", "\xce\x97\xcd\x82", "\xce\x97\xcd\x82\xce\x99", "\xce\x97\xce\x99", "\xe1\xbf\x98",
    "\xe1\xbf\x99", "\xce\x99\xcc\x88\xcc\x80", "\xce\x99\xcc\x88\xcc\x81", "\xce\x99\xcd\x82", "\xce\x99\xcc\x88\xcd\x82", "\xe1\xbf\xa8", "\xe1\xbf\xa9", "\xce\xa5\xcc\x88\xcc\x80",
    "\xce\xa5\xcc\x88\xcc\x81", "\xce\xa1\xcc\x93", "\xe1\xbf\xac", "\xce\xa5\xcd\x82", "\xce\xa5\xcc\x88\xcd\x82", "\xe1\xbf\xba\xce\x99", "\xce\xa9\xce\x99", "\xce\x8f\xce\x99",
    "\xce\xa9\xcd\x82", "\xce\xa9\xcd\x82\xce\x99", "\xce\xa9\xce\x99", "\xe2\x84\xb2", "\xe2\x85\xa0", "\xe2\x85\xa1", "\xe2\x85\xa2", "\xe2\x85\xa3",
    "\xe2\x85\xa4", "\xe2\x85\xa5", "\xe2\x85\xa6", "\xe2\x85\xa7", "\xe2\x85\xa8", "\xe2\x85\xa9", "\xe2\x85\xaa", "\xe2\x85\xab",
    "\xe2\x85\xac", "\xe2\x85\xad", "\xe2\x85\xae", "\xe2\x85\xaf", "\xe2\x86\x83", "\xe2\x92\xb6", "\xe2\x92\xb7", "\xe2\x92\xb8",
    "\xe2\x92\xb9", "\xe2\x92\xba", "\xe2\x92\xbb", "\xe2\x92\xbc", "\xe2\x92\xbd", "\xe2\x92\xbe", "\xe2\x92\xbf", "\xe2\x93\x80",
    "\xe2\x93\x81", "\xe2\x93\x82", "\xe2\x93\x83", "\xe2\x93\x84", "\xe2\x93\x85", "\xe2\x93\x86", "\xe2\x93\x87", "\xe2\x93\x88",
    "\xe2\x93\x89", "\xe2\x93\x8a", "\xe2\x93\x8b", "\xe2\x93\x8c", "\xe2\x93\x8d", "\xe2\x93\x8e", "\xe2\x93\x8f", "\xe2\xb0\x80",
    "\xe2\xb0\x81", "\xe2\xb0\x82", "\xe2\xb0\x83", "\xe2\xb0\x84", "\xe2\xb0\x85", "\xe2\xb0\x86", "\xe2\xb0\x87", "\xe2\xb0\x88",
    "\xe2\xb0\x89", "\xe2\xb0\x8a", "\xe2\xb0\x8b", "\xe2\xb0\x8c", "\xe2\xb0\x8d", "\xe2\xb0\x8e", "\xe2\xb0\x8f", "\xe2\xb0\x90",
    "\xe2\xb0\x91", "\xe2\xb0\x92", "\xe2\xb0\x93", "\xe2\xb0\x94", "\xe2\xb0\x95", "\xe2\xb0\x96", "\xe2\xb0\x97", "\xe2\xb0\x98",
    "\xe2\xb0\x99", "\xe2\xb0\x9a", "\xe2\xb0\x9b", "\xe2\xb0\x9c", "\xe2\xb0\x9d", "\xe2\xb0\x9e", "\xe2\xb0\x9f", "\xe2\xb0\xa0",
    "\xe2\xb0\xa1", "\xe2\xb0\xa2", "\xe2\xb0\xa3", "\xe2\xb0\xa4", "\xe2\xb0\xa5", "\xe2\xb0\xa6", "\xe2\xb0\xa7", "\xe2\xb0\xa8",
    "\xe2\xb0\xa9", "\xe2\xb0\xaa", "\xe2\xb0\xab", "\xe2\xb0\xac", "\xe2\xb0\xad", "\xe2\xb0\xae", "\xe2\xb0\xaf", "\xe2\xb1\xa0",
    "\xc8\xba", "\xc8\xbe", "\xe2\xb1\xa7", "\xe2\xb1\xa9", "\xe2\xb1\xab", "\xe2\xb1\xb2", "\xe2\xb1\xb5", "\xe2\xb2\x80",
    "\xe2\xb2\x82", "\xe2\xb2\x84", "\xe2\xb2\x86", "\xe2\xb2\x88", "\xe2\xb2\x8a", "\xe2\xb2\x8c", "\xe2\xb2\x8e", "\xe2\xb2\x90",
    "\xe2\xb2\x92", "\xe2\xb2\x94", "\xe2\xb2\x96", "\xe2\xb2\x98", "\xe2\xb2\x9a", "\xe2\xb2\x9c", "\xe2\xb2\x9e", "\xe2\xb2\xa0",
    "\xe2\xb2\xa2", "\xe2\xb2\xa4", "\xe2\xb2\xa6", "\xe2\xb2\xa8", "\xe2\xb2\xaa", "\xe2\xb2\xac", "\xe2\xb2\xae", "\xe2\xb2\xb0",
    "\xe2\xb2\xb2", "\xe2\xb2\xb4", "\xe2\xb2\xb6", "\xe2\xb2\xb8", "\xe2\xb2\xba", "\xe2\xb2\xbc", "\xe2\xb2\xbe", "\xe2\xb3\x80",
    "\xe2\xb3\x82", "\xe2\xb3\x84", "\xe2\xb3\x86", "\xe2\xb3\x88", "\xe2\xb3\x8a", "\xe2\xb3\x8c", "\xe2\xb3\x8e", "\xe2\xb3\x90",
    "\xe2\xb3\x92", "\xe2\xb3\x94", "\xe2\xb3\x96", "\xe2\xb3\x98", "\xe2\xb3\x9a", "\xe2\xb3\x9c", "\xe2\xb3\x9e", "\xe2\xb3\xa0",
    "\xe2\xb3\xa2", "\xe2\xb3\xab", "\xe2\xb3\xad", "\xe2\xb3\xb2", "\xe1\x82\xa0", "\xe1\x82\xa1", "\xe1\x82\xa2", "\xe1\x82\xa3",
    "\xe1\x82\xa4", "\xe1\x82\xa5", "\xe1\x82\xa6", "\xe1\x82\xa7", "\xe1\x82\xa8", "\xe1\x82\xa9", "\xe1\x82\xaa", "\xe1\x82\xab",
    "\xe1\x82\xac", "\xe1\x82\xad", "\xe1\x82\xae", "\xe1\x82\xaf", "\xe1\x82\xb0", "\xe1\x82\xb1", "\xe1\x82\xb2", "\xe1\x82\xb3",
    "\xe1\x82\xb4", "\xe1\x82\xb5", "\xe1\x82\xb6", "\xe1\x82\xb7", "\xe1\x82\xb8", "\xe1\x82\xb9", "\xe1\x82\xba", "\xe1\x82\xbb",
    "\xe1\x82\xbc", "\xe1\x82\xbd", "\xe1\x82\xbe", "\xe1\x82\xbf", "\xe1\x83\x80", "\xe1\x83\x81", "\xe1\x83\x82", "\xe1\x83\x83",
    "\xe1\x83\x84", "\xe1\x83\x85", "\xe1\x83\x87", "\xe1\x83\x8d", "\xea\x99\x80", "\xea\x99\x82", "\xea\x99\x84", "\xea\x99\x86",
    "\xea\x99\x88", "\xea\x99\x8a", "\xea\x99\x8c", "\xea\x99\x8e", "\xea\x99\x90", "\xea\x99\x92", "\xea\x99\x94", "\xea\x99\x96",
    "\xea\x99\x98", "\xea\x99\x9a", "\xea\x99\x9c", "\xea\x99\x9e", "\xea\x99\xa0", "\xea\x99\xa2", "\xea\x99\xa4", "\xea\x99\xa6",
    "\xea\x99\xa8", "\xea\x99\xaa", "\xea\x99\xac", "\xea\x9a\x80", "\xea\x9a\x82", "\xea\x9a\x84", "\xea\x9a\x86", "\xea\x9a\x88",
    "\xea\x9a\x8a", "\xea\x9a\x8c", "\xea\x9a\x8e", "\xea\x9a\x90", "\xea\x9a\x92", "\xea\x9a\x94", "\xea\x9a\x96", "\xea\x9a\x98",
    "\xea\x9a\x9a", "\xea\x9c\xa2", "\xea\x9c\xa4", "\xea\x9c\xa6", "\xea\x9c\xa8", "\xea\x9c\xaa", "\xea\x9c\xac", "\xea\x9c\xae",
    "\xea\x9c\xb2", "\xea\x9c\xb4", "\xea\x9c\xb6", "\xea\x9c\xb8", "\xea\x9c\xba", "\xea\x9c\xbc", "\xea\x9c\xbe", "\xea\x9d\x80",
    "\xea\x9d\x82", "\xea\x9d\x84", "\xea\x9d\x86", "\xea\x9d\x88", "\xea\x9d\x8a", "\xea\x9d\x8c", "\xea\x9d\x8e", "\xea\x9d\x90",
    "\xea\x9d\x92", "\xea\x9d\x94", "\xea\x9d\x96", "\xea\x9d\x98", "\xea\x9d\x9a", "\xea\x9d\x9c", "\xea\x9d\x9e", "\xea\x9d\xa0",
    "\xea\x9d\xa2", "\xea\x9d\xa4", "\xea\x9d\xa6", "\xea\x9d\xa8", "\xea\x9d\xaa", "\xea\x9d\xac", "\xea\x9d\xae", "\xea\x9d\xb9",
    "\xea\x9d\xbb", "\xea\x9d\xbe", "\xea\x9e\x80", "\xea\x9e\x82", "\xea\x9e\x84", "\xea\x9e\x86", "\xea\x9e\x8b", "\xea\x9e\x90",
    "\xea\x9e\x92", "\xea\x9f\x84", "\xea\x9e\x96", "\xea\x9e\x98", "\xea\x9e\x9a", "\xea\x9e\x9c", "\xea\x9e\x9e", "\xea\x9e\xa0",
    "\xea\x9e\xa2", "\xea\x9e\xa4", "\xea\x9e\xa6", "\xea\x9e\xa8", "\xea\x9e\xb4", "\xea\x9e\xb6", "\xea\x9e\xb8", "\xea\x9e\xba",
    "\xea\x9e\xbc", "\xea\x9e\xbe", "\xea\x9f\x80", "\xea\x9f\x82", "\xea\x9f\x87", "\xea\x9f\x89", "\xea\x9f\x90", "\xea\x9f\x96",
    "\xea\x9f\x98", "\xea\x9f\xb5", "\xea\x9e\xb3", "\xe1\x8e\xa0", "\xe1\x8e\xa1", "\xe1\x8e\xa2", "\xe1\x8e\xa3", "\xe1\x8e\xa4",
    "\xe1\x8e\xa5", "\xe1\x8e\xa6", "\xe1\x8e\xa7", "\xe1\x8e\xa8", "\xe1\x8e\xa9", "\xe1\x8e\xaa", "\xe1\x8e\xab", "\xe1\x8e\xac",
    "\xe1\x8e\xad", "\xe1\x8e\xae", "\xe1\x8e\xaf", "\xe1\x8e\xb0", "\xe1\x8e\xb1", "\xe1\x8e\xb2", "\xe1\x8e\xb3", "\xe1\x8e\xb4",
    "\xe1\x8e\xb5", "\xe1\x8e\xb6", "\xe1\x8e\xb7", "\xe1\x8e\xb8", "\xe1\x8e\xb9", "\xe1\x8e\xba", "\xe1\x8e\xbb", "\xe1\x8e\xbc",
    "\xe1\x8e\xbd", "\xe1\x8e\xbe", "\xe1\x8e\xbf", "\xe1\x8f\x80", "\xe1\x8f\x81", "\xe1\x8f\x82", "\xe1\x8f\x83", "\xe1\x8f\x84",
    "\xe1\x8f\x85", "\xe1\x8f\x86", "\xe1\x8f\x87", "\xe1\x8f\x88", "\xe1\x8f\x89", "\xe1\x8f\x8a", "\xe1\x8f\x8b", "\xe1\x8f\x8c",
    "\xe1\x8f\x8d", "\xe1\x8f\x8e", "\xe1\x8f\x8f", "\xe1\x8f\x90", "\xe1\x8f\x91", "\xe1\x8f\x92", "\xe1\x8f\x93", "\xe1\x8f\x94",
    "\xe1\x8f\x95", "\xe1\x8f\x96", "\xe1\x8f\x97", "\xe1\x8f\x98", "\xe1\x8f\x99", "\xe1\x8f\x9a", "\xe1\x8f\x9b", "\xe1\x8f\x9c",
    "\xe1\x8f\x9d", "\xe1\x8f\x9e", "\xe1\x8f\x9f", "\xe1\x8f\xa0", "\xe1\x8f\xa1", "\xe1\x8f\xa2", "\xe1\x8f\xa3", "\xe1\x8f\xa4",
    "\xe1\x8f\xa5", "\xe1\x8f\xa6", "\xe1\x8f\xa7", "\xe1\x8f\xa8", "\xe1\x8f\xa9", "\xe1\x8f\xaa", "\xe1\x8f\xab", "\xe1\x8f\xac",
    "\xe1\x8f\xad", "\xe1\x8f\xae", "\xe1\x8f\xaf", "\x46\x46", "\x46\x49", "\x46\x4c", "\x46\x46\x49", "\x46\x46\x4c",
    "\x53\x54", "\x53\x54", "\xd5\x84\xd5\x86", "\xd5\x84\xd4\xb5", "\xd5\x84\xd4\xbb", "\xd5\x8e\xd5\x86", "\xd5\x84\xd4\xbd", "\xef\xbc\xa1",
    "\xef\xbc\xa2", "\xef\xbc\xa3", "\xef\xbc\xa4", "\xef\xbc\xa5", "\xef\xbc\xa6", "\xef\xbc\xa7", "\xef\xbc\xa8", "\xef\xbc\xa9",
    "\xef\xbc\xaa", "\xef\xbc\xab", "\xef\xbc\xac", "\xef\xbc\xad", "\xef\xbc\xae", "\xef\xbc\xaf", "\xef\xbc\xb0", "\xef\xbc\xb1",
    "\xef\xbc\xb2", "\xef\xbc\xb3", "\xef\xbc\xb4", "\xef\xbc\xb5", "\xef\xbc\xb6", "\xef\xbc\xb7", "\xef\xbc\xb8", "\xef\xbc\xb9",
    "\xef\xbc\xba", "\xf0\x90\x90\x80", "\xf0\x90\x90\x81", "\xf0\x90\x90\x82", "\xf0\x90\x90\x83", "\xf0\x90\x90\x84", "\xf0\x90\x90\x85", "\xf0\x90\x90\x86",
    "\xf0\x90\x90\x87", "\xf0\x90\x90\x88", "\xf0\x90\x90\x89", "\xf0\x90\x90\x8a", "\xf0\x90\x90\x8b", "\xf0\x90\x90\x8c", "\xf0\x90\x90\x8d", "\xf0\x90\x90\x8e",
    "\xf0\x90\x90\x8f", "\xf0\x90\x90\x90", "\xf0\x90\x90\x91", "\xf0\x90\x90\x92", "\xf0\x90\x90\x93", "\xf0\x90\x90\x94", "\xf0\x90\x90\x95", "\xf0\x90\x90\x96",
    "\xf0\x90\x90\x97", "\xf0\x90\x90\x98", "\xf0\x90\x90\x99", "\xf0\x90\x90\x9a", "\xf0\x90\x90\x9b", "\xf0\x90\x90\x9c", "\xf0\x90\x90\x9d", "\xf0\x90\x90\x9e",
    "\xf0\x90\x90\x9f", "\xf0\x90\x90\xa0", "\xf0\x90\x90\xa1", "\xf0\x90\x90\xa2", "\xf0\x90\x90\xa3", "\xf0\x90\x90\xa4", "\xf0\x90\x90\xa5", "\xf0\x90\x90\xa6",
    "\xf0\x90\x90\xa7", "\xf0\x90\x92\xb0", "\xf0\x90\x92\xb1", "\xf0\x90\x92\xb2", "\xf0\x90\x92\xb3", "\xf0\x90\x92\xb4", "\xf0\x90\x92\xb5", "\xf0\x90\x92\xb6",
    "\xf0\x90\x92\xb7", "\xf0\x90\x92\xb8", "\xf0\x90\x92\xb9", "\xf0\x90\x92\xba", "\xf0\x90\x92\xbb", "\xf0\x90\x92\xbc", "\xf0\x90\x92\xbd", "\xf0\x90\x92\xbe",
    "\xf0\x90\x92\xbf", "\xf0\x90\x93\x80", "\xf0\x90\x93\x81", "\xf0\x90\x93\x82", "\xf0\x90\x93\x83", "\xf0\x90\x93\x84", "\xf0\x90\x93\x85", "\xf0\x90\x93\x86",
    "\xf0\x90\x93\x87", "\xf0\x90\x93\x88", "\xf0\x90\x93\x89", "\xf0\x90\x93\x8a", "\xf0\x90\x93\x8b", "\xf0\x90\x93\x8c", "\xf0\x90\x93\x8d", "\xf0\x90\x93\x8e",
    "\xf0\x90\x93\x8f", "\xf0\x90\x93\x90", "\xf0\x90\x93\x91", "\xf0\x90\x93\x92", "\xf0\x90\x93\x93", "\xf0\x90\x95\xb0", "\xf0\x90\x95\xb1", "\xf0\x90\x95\xb2",
    "\xf0\x90\x95\xb3", "\xf0\x90\x95\xb4", "\xf0\x90\x95\xb5", "\xf0\x90\x95\xb6", "\xf0\x90\x95\xb7", "\xf0\x90\x95\xb8", "\xf0\x90\x95\xb9", "\xf0\x90\x95\xba",
    "\xf0\x90\x95\xbc", "\xf0\x90\x95\xbd", "\xf0\x90\x95\xbe", "\xf0\x90\x95\xbf", "\xf0\x90\x96\x80", "\xf0\x90\x96\x81", "\xf0\x90\x96\x82", "\xf0\x90\x96\x83",
    "\xf0\x90\x96\x84", "\xf0\x90\x96\x85", "\xf0\x90\x96\x86", "\xf0\x90\x96\x87", "\xf0\x90\x96\x88", "\xf0\x90\x96\x89", "\xf0\x90\x96\x8a", "\xf0\x90\x96\x8c",
    "\xf0\x90\x96\x8d", "\xf0\x90\x96\x8e", "\xf0\x90\x96\x8f", "\xf0\x90\x96\x90", "\xf0\x90\x96\x91", "\xf0\x90\x96\x92", "\xf0\x90\x96\x94", "\xf0\x90\x96\x95",
    "\xf0\x90\xb2\x80", "\xf0\x90\xb2\x81", "\xf0\x90\xb2\x82", "\xf0\x90\xb2\x83", "\xf0\x90\xb2\x84", "\xf0\x90\xb2\x85", "\xf0\x90\xb2\x86", "\xf0\x90\xb2\x87",
    "\xf0\x90\xb2\x88", "\xf0\x90\xb2\x89", "\xf0\x90\xb2\x8a", "\xf0\x90\xb2\x8b", "\xf0\x90\xb2\x8c", "\xf0\x90\xb2\x8d", "\xf0\x90\xb2\x8e", "\xf0\x90\xb2\x8f",
    "\xf0\x90\xb2\x90", "\xf0\x90\xb2\x91", "\xf0\x90\xb2\x92", "\xf0\x90\xb2\x93", "\xf0\x90\xb2\x94", "\xf0\x90\xb2\x95", "\xf0\x90\xb2\x96", "\xf0\x90\xb2\x97",
    "\xf0\x90\xb2\x98", "\xf0\x90\xb2\x99", "\xf0\x90\xb2\x9a", "\xf0\x90\xb2\x9b", "\xf0\x90\xb2\x9c", "\xf0\x90\xb2\x9d", "\xf0\x90\xb2\x9e", "\xf0\x90\xb2\x9f",
    "\xf0\x90\xb2\xa0", "\xf0\x90\xb2\xa1", "\xf0\x90\xb2\xa2", "\xf0\x90\xb2\xa3", "\xf0\x90\xb2\xa4", "\xf0\x90\xb2\xa5", "\xf0\x90\xb2\xa6", "\xf0\x90\xb2\xa7",
    "\xf0\x90\xb2\xa8", "\xf0\x90\xb2\xa9", "\xf0\x90\xb2\xaa", "\xf0\x90\xb2\xab", "\xf0\x90\xb2\xac", "\xf0\x90\xb2\xad", "\xf0\x90\xb2\xae", "\xf0\x90\xb2\xaf",
    "\xf0\x90\xb2\xb0", "\xf0\x90\xb2\xb1", "\xf0\x90\xb2\xb2", "\xf0\x91\xa2\xa0", "\xf0\x91\xa2\xa1", "\xf0\x91\xa2\xa2", "\xf0\x91\xa2\xa3", "\xf0\x91\xa2\xa4",
    "\xf0\x91\xa2\xa5", "\xf0\x91\xa2\xa6", "\xf0\x91\xa2\xa7", "\xf0\x91\xa2\xa8", "\xf0\x91\xa2\xa9", "\xf0\x91\xa2\xaa", "\xf0\x91\xa2\xab", "\xf0\x91\xa2\xac",
    "\xf0\x91\xa2\xad", "\xf0\x91\xa2\xae", "\xf0\x91\xa2\xaf", "\xf0\x91\xa2\xb0", "\xf0\x91\xa2\xb1", "\xf0\x91\xa2\xb2", "\xf0\x91\xa2\xb3", "\xf0\x91\xa2\xb4",
    "\xf0\x91\xa2\xb5", "\xf0\x91\xa2\xb6", "\xf0\x91\xa2\xb7", "\xf0\x91\xa2\xb8", "\xf0\x91\xa2\xb9", "\xf0\x91\xa2\xba", "\xf0\x91\xa2\xbb", "\xf0\x91\xa2\xbc",
    "\xf0\x91\xa2\xbd", "\xf0\x91\xa2\xbe", "\xf0\x91\xa2\xbf", "\xf0\x96\xb9\x80", "\xf0\x96\xb9\x81", "\xf0\x96\xb9\x82", "\xf0\x96\xb9\x83", "\xf0\x96\xb9\x84",
    "\xf0\x96\xb9\x85", "\xf0\x96\xb9\x86", "\xf0\x96\xb9\x87", "\xf0\x96\xb9\x88", "\xf0\x96\xb9\x89", "\xf0\x96\xb9\x8a", "\xf0\x96\xb9\x8b", "\xf0\x96\xb9\x8c",
    "\xf0\x96\xb9\x8d", "\xf0\x96\xb9\x8e", "\xf0\x96\xb9\x8f", "\xf0\x96\xb9\x90", "\xf0\x96\xb9\x91", "\xf0\x96\xb9\x92", "\xf0\x96\xb9\x93", "\xf0\x96\xb9\x94",
    "\xf0\x96\xb9\x95", "\xf0\x96\xb9\x96", "\xf0\x96\xb9\x97", "\xf0\x96\xb9\x98", "\xf0\x96\xb9\x99", "\xf0\x96\xb9\x9a", "\xf0\x96\xb9\x9b", "\xf0\x96\xb9\x9c",
    "\xf0\x96\xb9\x9d", "\xf0\x96\xb9\x9e", "\xf0\x96\xb9\x9f", "\xf0\x9e\xa4\x80", "\xf0\x9e\xa4\x81", "\xf0\x9e\xa4\x82", "\xf0\x9e\xa4\x83", "\xf0\x9e\xa4\x84",
    "\xf0\x9e\xa4\x85", "\xf0\x9e\xa4\x86", "\xf0\x9e\xa4\x87", "\xf0\x9e\xa4\x88", "\xf0\x9e\xa4\x89", "\xf0\x9e\xa4\x8a", "\xf0\x9e\xa4\x8b", "\xf0\x9e\xa4\x8c",
    "\xf0\x9e\xa4\x8d", "\xf0\x9e\xa4\x8e", "\xf0\x9e\xa4\x8f", "\xf0\x9e\xa4\x90", "\xf0\x9e\xa4\x91", "\xf0\x9e\xa4\x92", "\xf0\x9e\xa4\x93", "\xf0\x9e\xa4\x94",
    "\xf0\x9e\xa4\x95", "\xf0\x9e\xa4\x96", "\xf0\x9e\xa4\x97", "\xf0\x9e\xa4\x98", "\xf0\x9e\xa4\x99", "\xf0\x9e\xa4\x9a", "\xf0\x9e\xa4\x9b", "\xf0\x9e\xa4\x9c",
    "\xf0\x9e\xa4\x9d", "\xf0\x9e\xa4\x9e", "\xf0\x9e\xa4\x9f", "\xf0\x9e\xa4\xa0", "\xf0\x9e\xa4\xa1",
};

static const uint32_t ae_uc_lower_cp[1432] = {
    0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x4B, 0x4C,
    0x4D, 0x4E, 0x4F, 0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
    0x59, 0x5A, 0xC0, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9,
    0xCA, 0xCB, 0xCC, 0xCD, 0xCE, 0xCF, 0xD0, 0xD1, 0xD2, 0xD3, 0xD4, 0xD5,
    0xD6, 0xD8, 0xD9, 0xDA, 0xDB, 0xDC, 0xDD, 0xDE, 0x100, 0x102, 0x104, 0x106,
    0x108, 0x10A, 0x10C, 0x10E, 0x110, 0x112, 0x114, 0x116, 0x118, 0x11A, 0x11C, 0x11E,
    0x120, 0x122, 0x124, 0x126, 0x128, 0x12A, 0x12C, 0x12E, 0x130, 0x132, 0x134, 0x136,
    0x139, 0x13B, 0x13D, 0x13F, 0x141, 0x143, 0x145, 0x147, 0x14A, 0x14C, 0x14E, 0x150,
    0x152, 0x154, 0x156, 0x158, 0x15A, 0x15C, 0x15E, 0x160, 0x162, 0x164, 0x166, 0x168,
    0x16A, 0x16C, 0x16E, 0x170, 0x172, 0x174, 0x176, 0x178, 0x179, 0x17B, 0x17D, 0x181,
    0x182, 0x184, 0x186, 0x187, 0x189, 0x18A, 0x18B, 0x18E, 0x18F, 0x190, 0x191, 0x193,
    0x194, 0x196, 0x197, 0x198, 0x19C, 0x19D, 0x19F, 0x1A0, 0x1A2, 0x1A4, 0x1A6, 0x1A7,
    0x1A9, 0x1AC, 0x1AE, 0x1AF, 0x1B1, 0x1B2, 0x1B3, 0x1B5, 0x1B7, 0x1B8, 0x1BC, 0x1C4,
    0x1C5, 0x1C7, 0x1C8, 0x1CA, 0x1CB, 0x1CD, 0x1CF, 0x1D1, 0x1D3, 0x1D5, 0x1D7, 0x1D9,
    0x1DB, 0x1DE, 0x1E0, 0x1E2, 0x1E4, 0x1E6, 0x1E8, 0x1EA, 0x1EC, 0x1EE, 0x1F1, 0x1F2,
    0x1F4, 0x1F6, 0x1F7, 0x1F8, 0x1FA, 0x1FC, 0x1FE, 0x200, 0x202, 0x204, 0x206, 0x208,
    0x20A, 0x20C, 0x20E, 0x210, 0x212, 0x214, 0x216, 0x218, 0x21A, 0x21C, 0x21E, 0x220,
    0x222, 0x224, 0x226, 0x228, 0x22A, 0x22C, 0x22E, 0x230, 0x232, 0x23A, 0x23B, 0x23D,
    0x23E, 0x241, 0x243, 0x244, 0x245, 0x246, 0x248, 0x24A, 0x24C, 0x24E, 0x370, 0x372,
    0x376, 0x37F, 0x386, 0x388, 0x389, 0x38A, 0x38C, 0x38E, 0x38F, 0x391, 0x392, 0x393,
    0x394, 0x395, 0x396, 0x397, 0x398, 0x399, 0x39A, 0x39B, 0x39C, 0x39D, 0x39E, 0x39F,
    0x3A0, 0x3A1, 0x3A4, 0x3A5, 0x3A6, 0x3A7, 0x3A8, 0x3A9, 0x3AA, 0x3AB, 0x3CF, 0x3D8,
    0x3DA, 0x3DC, 0x3DE, 0x3E0, 0x3E2, 0x3E4, 0x3E6, 0x3E8, 0x3EA, 0x3EC, 0x3EE, 0x3F4,
    0x3F7, 0x3F9, 0x3FA, 0x3FD, 0x3FE, 0x3FF, 0x400, 0x401, 0x402, 0x403, 0x404, 0x405,
    0x406, 0x407, 0x408, 0x409, 0x40A, 0x40B, 0x40C, 0x40D, 0x40E, 0x40F, 0x410, 0x411,
    0x412, 0x413, 0x414, 0x415, 0x416, 0x417, 0x418, 0x419, 0x41A, 0x41B, 0x41C, 0x41D,
    0x41E, 0x41F, 0x420, 0x421, 0x422, 0x423, 0x424, 0x425, 0x426, 0x427, 0x428, 0x429,
    0x42A, 0x42B, 0x42C, 0x42D, 0x42E, 0x42F, 0x460, 0x462, 0x464, 0x466, 0x468, 0x46A,
    0x46C, 0x46E, 0x470, 0x472, 0x474, 0x476, 0x478, 0x47A, 0x47C, 0x47E, 0x480, 0x48A,
    0x48C, 0x48E, 0x490, 0x492, 0x494, 0x496, 0x498, 0x49A, 0x49C, 0x49E, 0x4A0, 0x4A2,
    0x4A4, 0x4A6, 0x4A8, 0x4AA, 0x4AC, 0x4AE, 0x4B0, 0x4B2, 0x4B4, 0x4B6, 0x4B8, 0x4BA,
    0x4BC, 0x4BE, 0x4C0, 0x4C1, 0x4C3, 0x4C5, 0x4C7, 0x4C9, 0x4CB, 0x4CD, 0x4D0, 0x4D2,
    0x4D4, 0x4D6, 0x4D8, 0x4DA, 0x4DC, 0x4DE, 0x4E0, 0x4E2, 0x4E4, 0x4E6, 0x4E8, 0x4EA,
    0x4EC, 0x4EE, 0x4F0, 0x4F2, 0x4F4, 0x4F6, 0x4F8, 0x4FA, 0x4FC, 0x4FE, 0x500, 0x502,
    0x504, 0x506, 0x508, 0x50A, 0x50C, 0x50E, 0x510, 0x512, 0x514, 0x516, 0x518, 0x51A,
    0x51C, 0x51E, 0x520, 0x522, 0x524, 0x526, 0x528, 0x52A, 0x52C, 0x52E, 0x531, 0x532,
    0x533, 0x534, 0x535, 0x536, 0x537, 0x538, 0x539, 0x53A, 0x53B, 0x53C, 0x53D, 0x53E,
    0x53F, 0x540, 0x541, 0x542, 0x543, 0x544, 0x545, 0x546, 0x547, 0x548, 0x549, 0x54A,
    0x54B, 0x54C, 0x54D, 0x54E, 0x54F, 0x550, 0x551, 0x552, 0x553, 0x554, 0x555, 0x556,
    0x10A0, 0x10A1, 0x10A2, 0x10A3, 0x10A4, 0x10A5, 0x10A6, 0x10A7, 0x10A8, 0x10A9, 0x10AA, 0x10AB,
    0x10AC, 0x10AD, 0x10AE, 0x10AF, 0x10B0, 0x10B1, 0x10B2, 0x10B3, 0x10B4, 0x10B5, 0x10B6, 0x10B7,
    0x10B8, 0x10B9, 0x10BA, 0x10BB, 0x10BC, 0x10BD, 0x10BE, 0x10BF, 0x10C0, 0x10C1, 0x10C2, 0x10C3,
    0x10C4, 0x10C5, 0x10C7, 0x10CD, 0x13A0, 0x13A1, 0x13A2, 0x13A3, 0x13A4, 0x13A5, 0x13A6, 0x13A7,
    0x13A8, 0x13A9, 0x13AA, 0x13AB, 0x13AC, 0x13AD, 0x13AE, 0x13AF, 0x13B0, 0x13B1, 0x13B2, 0x13B3,
    0x13B4, 0x13B5, 0x13B6, 0x13B7, 0x13B8, 0x13B9, 0x13BA, 0x13BB, 0x13BC, 0x13BD, 0x13BE, 0x13BF,
    0x13C0, 0x13C1, 0x13C2, 0x13C3, 0x13C4, 0x13C5, 0x13C6, 0x13C7, 0x13C8, 0x13C9, 0x13CA, 0x13CB,
    0x13CC, 0x13CD, 0x13CE, 0x13CF, 0x13D0, 0x13D1, 0x13D2, 0x13D3, 0x13D4, 0x13D5, 0x13D6, 0x13D7,
    0x13D8, 0x13D9, 0x13DA, 0x13DB, 0x13DC, 0x13DD, 0x13DE, 0x13DF, 0x13E0, 0x13E1, 0x13E2, 0x13E3,
    0x13E4, 0x13E5, 0x13E6, 0x13E7, 0x13E8, 0x13E9, 0x13EA, 0x13EB, 0x13EC, 0x13ED, 0x13EE, 0x13EF,
    0x13F0, 0x13F1, 0x13F2, 0x13F3, 0x13F4, 0x13F5, 0x1C90, 0x1C91, 0x1C92, 0x1C93, 0x1C94, 0x1C95,
    0x1C96, 0x1C97, 0x1C98, 0x1C99, 0x1C9A, 0x1C9B, 0x1C9C, 0x1C9D, 0x1C9E, 0x1C9F, 0x1CA0, 0x1CA1,
    0x1CA2, 0x1CA3, 0x1CA4, 0x1CA5, 0x1CA6, 0x1CA7, 0x1CA8, 0x1CA9, 0x1CAA, 0x1CAB, 0x1CAC, 0x1CAD,
    0x1CAE, 0x1CAF, 0x1CB0, 0x1CB1, 0x1CB2, 0x1CB3, 0x1CB4, 0x1CB5, 0x1CB6, 0x1CB7, 0x1CB8, 0x1CB9,
    0x1CBA, 0x1CBD, 0x1CBE, 0x1CBF, 0x1E00, 0x1E02, 0x1E04, 0x1E06, 0x1E08, 0x1E0A, 0x1E0C, 0x1E0E,
    0x1E10, 0x1E12, 0x1E14, 0x1E16, 0x1E18, 0x1E1A, 0x1E1C, 0x1E1E, 0x1E20, 0x1E22, 0x1E24, 0x1E26,
    0x1E28, 0x1E2A, 0x1E2C, 0x1E2E, 0x1E30, 0x1E32, 0x1E34, 0x1E36, 0x1E38, 0x1E3A, 0x1E3C, 0x1E3E,
    0x1E40, 0x1E42, 0x1E44, 0x1E46, 0x1E48, 0x1E4A, 0x1E4C, 0x1E4E, 0x1E50, 0x1E52, 0x1E54, 0x1E56,
    0x1E58, 0x1E5A, 0x1E5C, 0x1E5E, 0x1E60, 0x1E62, 0x1E64, 0x1E66, 0x1E68, 0x1E6A, 0x1E6C, 0x1E6E,
    0x1E70, 0x1E72, 0x1E74, 0x1E76, 0x1E78, 0x1E7A, 0x1E7C, 0x1E7E, 0x1E80, 0x1E82, 0x1E84, 0x1E86,
    0x1E88, 0x1E8A, 0x1E8C, 0x1E8E, 0x1E90, 0x1E92, 0x1E94, 0x1E9E, 0x1EA0, 0x1EA2, 0x1EA4, 0x1EA6,
    0x1EA8, 0x1EAA, 0x1EAC, 0x1EAE, 0x1EB0, 0x1EB2, 0x1EB4, 0x1EB6, 0x1EB8, 0x1EBA, 0x1EBC, 0x1EBE,
    0x1EC0, 0x1EC2, 0x1EC4, 0x1EC6, 0x1EC8, 0x1ECA, 0x1ECC, 0x1ECE, 0x1ED0, 0x1ED2, 0x1ED4, 0x1ED6,
    0x1ED8, 0x1EDA, 0x1EDC, 0x1EDE, 0x1EE0, 0x1EE2, 0x1EE4, 0x1EE6, 0x1EE8, 0x1EEA, 0x1EEC, 0x1EEE,
    0x1EF0, 0x1EF2, 0x1EF4, 0x1EF6, 0x1EF8, 0x1EFA, 0x1EFC, 0x1EFE, 0x1F08, 0x1F09, 0x1F0A, 0x1F0B,
    0x1F0C, 0x1F0D, 0x1F0E, 0x1F0F, 0x1F18, 0x1F19, 0x1F1A, 0x1F1B, 0x1F1C, 0x1F1D, 0x1F28, 0x1F29,
    0x1F2A, 0x1F2B, 0x1F2C, 0x1F2D, 0x1F2E, 0x1F2F, 0x1F38, 0x1F39, 0x1F3A, 0x1F3B, 0x1F3C, 0x1F3D,
    0x1F3E, 0x1F3F, 0x1F48, 0x1F49, 0x1F4A, 0x1F4B, 0x1F4C, 0x1F4D, 0x1F59, 0x1F5B, 0x1F5D, 0x1F5F,
    0x1F68, 0x1F69, 0x1F6A, 0x1F6B, 0x1F6C, 0x1F6D, 0x1F6E, 0x1F6F, 0x1F88, 0x1F89, 0x1F8A, 0x1F8B,
    0x1F8C, 0x1F8D, 0x1F8E, 0x1F8F, 0x1F98, 0x1F99, 0x1F9A, 0x1F9B, 0x1F9C, 0x1F9D, 0x1F9E, 0x1F9F,
    0x1FA8, 0x1FA9, 0x1FAA, 0x1FAB, 0x1FAC, 0x1FAD, 0x1FAE, 0x1FAF, 0x1FB8, 0x1FB9, 0x1FBA, 0x1FBB,
    0x1FBC, 0x1FC8, 0x1FC9, 0x1FCA, 0x1FCB, 0x1FCC, 0x1FD8, 0x1FD9, 0x1FDA, 0x1FDB, 0x1FE8, 0x1FE9,
    0x1FEA, 0x1FEB, 0x1FEC, 0x1FF8, 0x1FF9, 0x1FFA, 0x1FFB, 0x1FFC, 0x2126, 0x212A, 0x212B, 0x2132,
    0x2160, 0x2161, 0x2162, 0x2163, 0x2164, 0x2165, 0x2166, 0x2167, 0x2168, 0x2169, 0x216A, 0x216B,
    0x216C, 0x216D, 0x216E, 0x216F, 0x2183, 0x24B6, 0x24B7, 0x24B8, 0x24B9, 0x24BA, 0x24BB, 0x24BC,
    0x24BD, 0x24BE, 0x24BF, 0x24C0, 0x24C1, 0x24C2, 0x24C3, 0x24C4, 0x24C5, 0x24C6, 0x24C7, 0x24C8,
    0x24C9, 0x24CA, 0x24CB, 0x24CC, 0x24CD, 0x24CE, 0x24CF, 0x2C00, 0x2C01, 0x2C02, 0x2C03, 0x2C04,
    0x2C05, 0x2C06, 0x2C07, 0x2C08, 0x2C09, 0x2C0A, 0x2C0B, 0x2C0C, 0x2C0D, 0x2C0E, 0x2C0F, 0x2C10,
    0x2C11, 0x2C12, 0x2C13, 0x2C14, 0x2C15, 0x2C16, 0x2C17, 0x2C18, 0x2C19, 0x2C1A, 0x2C1B, 0x2C1C,
    0x2C1D, 0x2C1E, 0x2C1F, 0x2C20, 0x2C21, 0x2C22, 0x2C23, 0x2C24, 0x2C25, 0x2C26, 0x2C27, 0x2C28,
    0x2C29, 0x2C2A, 0x2C2B, 0x2C2C, 0x2C2D, 0x2C2E, 0x2C2F, 0x2C60, 0x2C62, 0x2C63, 0x2C64, 0x2C67,
    0x2C69, 0x2C6B, 0x2C6D, 0x2C6E, 0x2C6F, 0x2C70, 0x2C72, 0x2C75, 0x2C7E, 0x2C7F, 0x2C80, 0x2C82,
    0x2C84, 0x2C86, 0x2C88, 0x2C8A, 0x2C8C, 0x2C8E, 0x2C90, 0x2C92, 0x2C94, 0x2C96, 0x2C98, 0x2C9A,
    0x2C9C, 0x2C9E, 0x2CA0, 0x2CA2, 0x2CA4, 0x2CA6, 0x2CA8, 0x2CAA, 0x2CAC, 0x2CAE, 0x2CB0, 0x2CB2,
    0x2CB4, 0x2CB6, 0x2CB8, 0x2CBA, 0x2CBC, 0x2CBE, 0x2CC0, 0x2CC2, 0x2CC4, 0x2CC6, 0x2CC8, 0x2CCA,
    0x2CCC, 0x2CCE, 0x2CD0, 0x2CD2, 0x2CD4, 0x2CD6, 0x2CD8, 0x2CDA, 0x2CDC, 0x2CDE, 0x2CE0, 0x2CE2,
    0x2CEB, 0x2CED, 0x2CF2, 0xA640, 0xA642, 0xA644, 0xA646, 0xA648, 0xA64A, 0xA64C, 0xA64E, 0xA650,
    0xA652, 0xA654, 0xA656, 0xA658, 0xA65A, 0xA65C, 0xA65E, 0xA660, 0xA662, 0xA664, 0xA666, 0xA668,
    0xA66A, 0xA66C, 0xA680, 0xA682, 0xA684, 0xA686, 0xA688, 0xA68A, 0xA68C, 0xA68E, 0xA690, 0xA692,
    0xA694, 0xA696, 0xA698, 0xA69A, 0xA722, 0xA724, 0xA726, 0xA728, 0xA72A, 0xA72C, 0xA72E, 0xA732,
    0xA734, 0xA736, 0xA738, 0xA73A, 0xA73C, 0xA73E, 0xA740, 0xA742, 0xA744, 0xA746, 0xA748, 0xA74A,
    0xA74C, 0xA74E, 0xA750, 0xA752, 0xA754, 0xA756, 0xA758, 0xA75A, 0xA75C, 0xA75E, 0xA760, 0xA762,
    0xA764, 0xA766, 0xA768, 0xA76A, 0xA76C, 0xA76E, 0xA779, 0xA77B, 0xA77D, 0xA77E, 0xA780, 0xA782,
    0xA784, 0xA786, 0xA78B, 0xA78D, 0xA790, 0xA792, 0xA796, 0xA798, 0xA79A, 0xA79C, 0xA79E, 0xA7A0,
    0xA7A2, 0xA7A4, 0xA7A6, 0xA7A8, 0xA7AA, 0xA7AB, 0xA7AC, 0xA7AD, 0xA7AE, 0xA7B0, 0xA7B1, 0xA7B2,
    0xA7B3, 0xA7B4, 0xA7B6, 0xA7B8, 0xA7BA, 0xA7BC, 0xA7BE, 0xA7C0, 0xA7C2, 0xA7C4, 0xA7C5, 0xA7C6,
    0xA7C7, 0xA7C9, 0xA7D0, 0xA7D6, 0xA7D8, 0xA7F5, 0xFF21, 0xFF22, 0xFF23, 0xFF24, 0xFF25, 0xFF26,
    0xFF27, 0xFF28, 0xFF29, 0xFF2A, 0xFF2B, 0xFF2C, 0xFF2D, 0xFF2E, 0xFF2F, 0xFF30, 0xFF31, 0xFF32,
    0xFF33, 0xFF34, 0xFF35, 0xFF36, 0xFF37, 0xFF38, 0xFF39, 0xFF3A, 0x10400, 0x10401, 0x10402, 0x10403,
    0x10404, 0x10405, 0x10406, 0x10407, 0x10408, 0x10409, 0x1040A, 0x1040B, 0x1040C, 0x1040D, 0x1040E, 0x1040F,
    0x10410, 0x10411, 0x10412, 0x10413, 0x10414, 0x10415, 0x10416, 0x10417, 0x10418, 0x10419, 0x1041A, 0x1041B,
    0x1041C, 0x1041D, 0x1041E, 0x1041F, 0x10420, 0x10421, 0x10422, 0x10423, 0x10424, 0x10425, 0x10426, 0x10427,
    0x104B0, 0x104B1, 0x104B2, 0x104B3, 0x104B4, 0x104B5, 0x104B6, 0x104B7, 0x104B8, 0x104B9, 0x104BA, 0x104BB,
    0x104BC, 0x104BD, 0x104BE, 0x104BF, 0x104C0, 0x104C1, 0x104C2, 0x104C3, 0x104C4, 0x104C5, 0x104C6, 0x104C7,
    0x104C8, 0x104C9, 0x104CA, 0x104CB, 0x104CC, 0x104CD, 0x104CE, 0x104CF, 0x104D0, 0x104D1, 0x104D2, 0x104D3,
    0x10570, 0x10571, 0x10572, 0x10573, 0x10574, 0x10575, 0x10576, 0x10577, 0x10578, 0x10579, 0x1057A, 0x1057C,
    0x1057D, 0x1057E, 0x1057F, 0x10580, 0x10581, 0x10582, 0x10583, 0x10584, 0x10585, 0x10586, 0x10587, 0x10588,
    0x10589, 0x1058A, 0x1058C, 0x1058D, 0x1058E, 0x1058F, 0x10590, 0x10591, 0x10592, 0x10594, 0x10595, 0x10C80,
    0x10C81, 0x10C82, 0x10C83, 0x10C84, 0x10C85, 0x10C86, 0x10C87, 0x10C88, 0x10C89, 0x10C8A, 0x10C8B, 0x10C8C,
    0x10C8D, 0x10C8E, 0x10C8F, 0x10C90, 0x10C91, 0x10C92, 0x10C93, 0x10C94, 0x10C95, 0x10C96, 0x10C97, 0x10C98,
    0x10C99, 0x10C9A, 0x10C9B, 0x10C9C, 0x10C9D, 0x10C9E, 0x10C9F, 0x10CA0, 0x10CA1, 0x10CA2, 0x10CA3, 0x10CA4,
    0x10CA5, 0x10CA6, 0x10CA7, 0x10CA8, 0x10CA9, 0x10CAA, 0x10CAB, 0x10CAC, 0x10CAD, 0x10CAE, 0x10CAF, 0x10CB0,
    0x10CB1, 0x10CB2, 0x118A0, 0x118A1, 0x118A2, 0x118A3, 0x118A4, 0x118A5, 0x118A6, 0x118A7, 0x118A8, 0x118A9,
    0x118AA, 0x118AB, 0x118AC, 0x118AD, 0x118AE, 0x118AF, 0x118B0, 0x118B1, 0x118B2, 0x118B3, 0x118B4, 0x118B5,
    0x118B6, 0x118B7, 0x118B8, 0x118B9, 0x118BA, 0x118BB, 0x118BC, 0x118BD, 0x118BE, 0x118BF, 0x16E40, 0x16E41,
    0x16E42, 0x16E43, 0x16E44, 0x16E45, 0x16E46, 0x16E47, 0x16E48, 0x16E49, 0x16E4A, 0x16E4B, 0x16E4C, 0x16E4D,
    0x16E4E, 0x16E4F, 0x16E50, 0x16E51, 0x16E52, 0x16E53, 0x16E54, 0x16E55, 0x16E56, 0x16E57, 0x16E58, 0x16E59,
    0x16E5A, 0x16E5B, 0x16E5C, 0x16E5D, 0x16E5E, 0x16E5F, 0x1E900, 0x1E901, 0x1E902, 0x1E903, 0x1E904, 0x1E905,
    0x1E906, 0x1E907, 0x1E908, 0x1E909, 0x1E90A, 0x1E90B, 0x1E90C, 0x1E90D, 0x1E90E, 0x1E90F, 0x1E910, 0x1E911,
    0x1E912, 0x1E913, 0x1E914, 0x1E915, 0x1E916, 0x1E917, 0x1E918, 0x1E919, 0x1E91A, 0x1E91B, 0x1E91C, 0x1E91D,
    0x1E91E, 0x1E91F, 0x1E920, 0x1E921,
};
static const char* const ae_uc_lower_to[1432] = {
    "\x61", "\x62", "\x63", "\x64", "\x65", "\x66", "\x67", "\x68",
    "\x69", "\x6a", "\x6b", "\x6c", "\x6d", "\x6e", "\x6f", "\x70",
    "\x71", "\x72", "\x73", "\x74", "\x75", "\x76", "\x77", "\x78",
    "\x79", "\x7a", "\xc3\xa0", "\xc3\xa1", "\xc3\xa2", "\xc3\xa3", "\xc3\xa4", "\xc3\xa5",
    "\xc3\xa6", "\xc3\xa7", "\xc3\xa8", "\xc3\xa9", "\xc3\xaa", "\xc3\xab", "\xc3\xac", "\xc3\xad",
    "\xc3\xae", "\xc3\xaf", "\xc3\xb0", "\xc3\xb1", "\xc3\xb2", "\xc3\xb3", "\xc3\xb4", "\xc3\xb5",
    "\xc3\xb6", "\xc3\xb8", "\xc3\xb9", "\xc3\xba", "\xc3\xbb", "\xc3\xbc", "\xc3\xbd", "\xc3\xbe",
    "\xc4\x81", "\xc4\x83", "\xc4\x85", "\xc4\x87", "\xc4\x89", "\xc4\x8b", "\xc4\x8d", "\xc4\x8f",
    "\xc4\x91", "\xc4\x93", "\xc4\x95", "\xc4\x97", "\xc4\x99", "\xc4\x9b", "\xc4\x9d", "\xc4\x9f",
    "\xc4\xa1", "\xc4\xa3", "\xc4\xa5", "\xc4\xa7", "\xc4\xa9", "\xc4\xab", "\xc4\xad", "\xc4\xaf",
    "\x69\xcc\x87", "\xc4\xb3", "\xc4\xb5", "\xc4\xb7", "\xc4\xba", "\xc4\xbc", "\xc4\xbe", "\xc5\x80",
    "\xc5\x82", "\xc5\x84", "\xc5\x86", "\xc5\x88", "\xc5\x8b", "\xc5\x8d", "\xc5\x8f", "\xc5\x91",
    "\xc5\x93", "\xc5\x95", "\xc5\x97", "\xc5\x99", "\xc5\x9b", "\xc5\x9d", "\xc5\x9f", "\xc5\xa1",
    "\xc5\xa3", "\xc5\xa5", "\xc5\xa7", "\xc5\xa9", "\xc5\xab", "\xc5\xad", "\xc5\xaf", "\xc5\xb1",
    "\xc5\xb3", "\xc5\xb5", "\xc5\xb7", "\xc3\xbf", "\xc5\xba", "\xc5\xbc", "\xc5\xbe", "\xc9\x93",
    "\xc6\x83", "\xc6\x85", "\xc9\x94", "\xc6\x88", "\xc9\x96", "\xc9\x97", "\xc6\x8c", "\xc7\x9d",
    "\xc9\x99", "\xc9\x9b", "\xc6\x92", "\xc9\xa0", "\xc9\xa3", "\xc9\xa9", "\xc9\xa8", "\xc6\x99",
    "\xc9\xaf", "\xc9\xb2", "\xc9\xb5", "\xc6\xa1", "\xc6\xa3", "\xc6\xa5", "\xca\x80", "\xc6\xa8",
    "\xca\x83", "\xc6\xad", "\xca\x88", "\xc6\xb0", "\xca\x8a", "\xca\x8b", "\xc6\xb4", "\xc6\xb6",
    "\xca\x92", "\xc6\xb9", "\xc6\xbd", "\xc7\x86", "\xc7\x86", "\xc7\x89", "\xc7\x89", "\xc7\x8c",
    "\xc7\x8c", "\xc7\x8e", "\xc7\x90", "\xc7\x92", "\xc7\x94", "\xc7\x96", "\xc7\x98", "\xc7\x9a",
    "\xc7\x9c", "\xc7\x9f", "\xc7\xa1", "\xc7\xa3", "\xc7\xa5", "\xc7\xa7", "\xc7\xa9", "\xc7\xab",
    "\xc7\xad", "\xc7\xaf", "\xc7\xb3", "\xc7\xb3", "\xc7\xb5", "\xc6\x95", "\xc6\xbf", "\xc7\xb9",
    "\xc7\xbb", "\xc7\xbd", "\xc7\xbf", "\xc8\x81", "\xc8\x83", "\xc8\x85", "\xc8\x87", "\xc8\x89",
    "\xc8\x8b", "\xc8\x8d", "\xc8\x8f", "\xc8\x91", "\xc8\x93", "\xc8\x95", "\xc8\x97", "\xc8\x99",
    "\xc8\x9b", "\xc8\x9d", "\xc8\x9f", "\xc6\x9e", "\xc8\xa3", "\xc8\xa5", "\xc8\xa7", "\xc8\xa9",
    "\xc8\xab", "\xc8\xad", "\xc8\xaf", "\xc8\xb1", "\xc8\xb3", "\xe2\xb1\xa5", "\xc8\xbc", "\xc6\x9a",
    "\xe2\xb1\xa6", "\xc9\x82", "\xc6\x80", "\xca\x89", "\xca\x8c", "\xc9\x87", "\xc9\x89", "\xc9\x8b",
    "\xc9\x8d", "\xc9\x8f", "\xcd\xb1", "\xcd\xb3", "\xcd\xb7", "\xcf\xb3", "\xce\xac", "\xce\xad",
    "\xce\xae", "\xce\xaf", "\xcf\x8c", "\xcf\x8d", "\xcf\x8e", "\xce\xb1", "\xce\xb2", "\xce\xb3",
    "\xce\xb4", "\xce\xb5", "\xce\xb6", "\xce\xb7", "\xce\xb8", "\xce\xb9", "\xce\xba", "\xce\xbb",
    "\xce\xbc", "\xce\xbd", "\xce\xbe", "\xce\xbf", "\xcf\x80", "\xcf\x81", "\xcf\x84", "\xcf\x85",
    "\xcf\x86", "\xcf\x87", "\xcf\x88", "\xcf\x89", "\xcf\x8a", "\xcf\x8b", "\xcf\x97", "\xcf\x99",
    "\xcf\x9b", "\xcf\x9d", "\xcf\x9f", "\xcf\xa1", "\xcf\xa3", "\xcf\xa5", "\xcf\xa7", "\xcf\xa9",
    "\xcf\xab", "\xcf\xad", "\xcf\xaf", "\xce\xb8", "\xcf\xb8", "\xcf\xb2", "\xcf\xbb", "\xcd\xbb",
    "\xcd\xbc", "\xcd\xbd", "\xd1\x90", "\xd1\x91", "\xd1\x92", "\xd1\x93", "\xd1\x94", "\xd1\x95",
    "\xd1\x96", "\xd1\x97", "\xd1\x98", "\xd1\x99", "\xd1\x9a", "\xd1\x9b", "\xd1\x9c", "\xd1\x9d",
    "\xd1\x9e", "\xd1\x9f", "\xd0\xb0", "\xd0\xb1", "\xd0\xb2", "\xd0\xb3", "\xd0\xb4", "\xd0\xb5",
    "\xd0\xb6", "\xd0\xb7", "\xd0\xb8", "\xd0\xb9", "\xd0\xba", "\xd0\xbb", "\xd0\xbc", "\xd0\xbd",
    "\xd0\xbe", "\xd0\xbf", "\xd1\x80", "\xd1\x81", "\xd1\x82", "\xd1\x83", "\xd1\x84", "\xd1\x85",
    "\xd1\x86", "\xd1\x87", "\xd1\x88", "\xd1\x89", "\xd1\x8a", "\xd1\x8b", "\xd1\x8c", "\xd1\x8d",
    "\xd1\x8e", "\xd1\x8f", "\xd1\xa1", "\xd1\xa3", "\xd1\xa5", "\xd1\xa7", "\xd1\xa9", "\xd1\xab",
    "\xd1\xad", "\xd1\xaf", "\xd1\xb1", "\xd1\xb3", "\xd1\xb5", "\xd1\xb7", "\xd1\xb9", "\xd1\xbb",
    "\xd1\xbd", "\xd1\xbf", "\xd2\x81", "\xd2\x8b", "\xd2\x8d", "\xd2\x8f", "\xd2\x91", "\xd2\x93",
    "\xd2\x95", "\xd2\x97", "\xd2\x99", "\xd2\x9b", "\xd2\x9d", "\xd2\x9f", "\xd2\xa1", "\xd2\xa3",
    "\xd2\xa5", "\xd2\xa7", "\xd2\xa9", "\xd2\xab", "\xd2\xad", "\xd2\xaf", "\xd2\xb1", "\xd2\xb3",
    "\xd2\xb5", "\xd2\xb7", "\xd2\xb9", "\xd2\xbb", "\xd2\xbd", "\xd2\xbf", "\xd3\x8f", "\xd3\x82",
    "\xd3\x84", "\xd3\x86", "\xd3\x88", "\xd3\x8a", "\xd3\x8c", "\xd3\x8e", "\xd3\x91", "\xd3\x93",
    "\xd3\x95", "\xd3\x97", "\xd3\x99", "\xd3\x9b", "\xd3\x9d", "\xd3\x9f", "\xd3\xa1", "\xd3\xa3",
    "\xd3\xa5", "\xd3\xa7", "\xd3\xa9", "\xd3\xab", "\xd3\xad", "\xd3\xaf", "\xd3\xb1", "\xd3\xb3",
    "\xd3\xb5", "\xd3\xb7", "\xd3\xb9", "\xd3\xbb", "\xd3\xbd", "\xd3\xbf", "\xd4\x81", "\xd4\x83",
    "\xd4\x85", "\xd4\x87", "\xd4\x89", "\xd4\x8b", "\xd4\x8d", "\xd4\x8f", "\xd4\x91", "\xd4\x93",
    "\xd4\x95", "\xd4\x97", "\xd4\x99", "\xd4\x9b", "\xd4\x9d", "\xd4\x9f", "\xd4\xa1", "\xd4\xa3",
    "\xd4\xa5", "\xd4\xa7", "\xd4\xa9", "\xd4\xab", "\xd4\xad", "\xd4\xaf", "\xd5\xa1", "\xd5\xa2",
    "\xd5\xa3", "\xd5\xa4", "\xd5\xa5", "\xd5\xa6", "\xd5\xa7", "\xd5\xa8", "\xd5\xa9", "\xd5\xaa",
    "\xd5\xab", "\xd5\xac", "\xd5\xad", "\xd5\xae", "\xd5\xaf", "\xd5\xb0", "\xd5\xb1", "\xd5\xb2",
    "\xd5\xb3", "\xd5\xb4", "\xd5\xb5", "\xd5\xb6", "\xd5\xb7", "\xd5\xb8", "\xd5\xb9", "\xd5\xba",
    "\xd5\xbb", "\xd5\xbc", "\xd5\xbd", "\xd5\xbe", "\xd5\xbf", "\xd6\x80", "\xd6\x81", "\xd6\x82",
    "\xd6\x83", "\xd6\x84", "\xd6\x85", "\xd6\x86", "\xe2\xb4\x80", "\xe2\xb4\x81", "\xe2\xb4\x82", "\xe2\xb4\x83",
    "\xe2\xb4\x84", "\xe2\xb4\x85", "\xe2\xb4\x86", "\xe2\xb4\x87", "\xe2\xb4\x88", "\xe2\xb4\x89", "\xe2\xb4\x8a", "\xe2\xb4\x8b",
    "\xe2\xb4\x8c", "\xe2\xb4\x8d", "\xe2\xb4\x8e", "\xe2\xb4\x8f", "\xe2\xb4\x90", "\xe2\xb4\x91", "\xe2\xb4\x92", "\xe2\xb4\x93",
    "\xe2\xb4\x94", "\xe2\xb4\x95", "\xe2\xb4\x96", "\xe2\xb4\x97", "\xe2\xb4\x98", "\xe2\xb4\x99", "\xe2\xb4\x9a", "\xe2\xb4\x9b",
    "\xe2\xb4\x9c", "\xe2\xb4\x9d", "\xe2\xb4\x9e", "\xe2\xb4\x9f", "\xe2\xb4\xa0", "\xe2\xb4\xa1", "\xe2\xb4\xa2", "\xe2\xb4\xa3",
    "\xe2\xb4\xa4", "\xe2\xb4\xa5", "\xe2\xb4\xa7", "\xe2\xb4\xad", "\xea\xad\xb0", "\xea\xad\xb1", "\xea\xad\xb2", "\xea\xad\xb3",
    "\xea\xad\xb4", "\xea\xad\xb5", "\xea\xad\xb6", "\xea\xad\xb7", "\xea\xad\xb8", "\xea\xad\xb9", "\xea\xad\xba", "\xea\xad\xbb",
    "\xea\xad\xbc", "\xea\xad\xbd", "\xea\xad\xbe", "\xea\xad\xbf", "\xea\xae\x80", "\xea\xae\x81", "\xea\xae\x82", "\xea\xae\x83",
    "\xea\xae\x84", "\xea\xae\x85", "\xea\xae\x86", "\xea\xae\x87", "\xea\xae\x88", "\xea\xae\x89", "\xea\xae\x8a", "\xea\xae\x8b",
    "\xea\xae\x8c", "\xea\xae\x8d", "\xea\xae\x8e", "\xea\xae\x8f", "\xea\xae\x90", "\xea\xae\x91", "\xea\xae\x92", "\xea\xae\x93",
    "\xea\xae\x94", "\xea\xae\x95", "\xea\xae\x96", "\xea\xae\x97", "\xea\xae\x98", "\xea\xae\x99", "\xea\xae\x9a", "\xea\xae\x9b",
    "\xea\xae\x9c", "\xea\xae\x9d", "\xea\xae\x9e", "\xea\xae\x9f", "\xea\xae\xa0", "\xea\xae\xa1", "\xea\xae\xa2", "\xea\xae\xa3",
    "\xea\xae\xa4", "\xea\xae\xa5", "\xea\xae\xa6", "\xea\xae\xa7", "\xea\xae\xa8", "\xea\xae\xa9", "\xea\xae\xaa", "\xea\xae\xab",
    "\xea\xae\xac", "\xea\xae\xad", "\xea\xae\xae", "\xea\xae\xaf", "\xea\xae\xb0", "\xea\xae\xb1", "\xea\xae\xb2", "\xea\xae\xb3",
    "\xea\xae\xb4", "\xea\xae\xb5", "\xea\xae\xb6", "\xea\xae\xb7", "\xea\xae\xb8", "\xea\xae\xb9", "\xea\xae\xba", "\xea\xae\xbb",
    "\xea\xae\xbc", "\xea\xae\xbd", "\xea\xae\xbe", "\xea\xae\xbf", "\xe1\x8f\xb8", "\xe1\x8f\xb9", "\xe1\x8f\xba", "\xe1\x8f\xbb",
    "\xe1\x8f\xbc", "\xe1\x8f\xbd", "\xe1\x83\x90", "\xe1\x83\x91", "\xe1\x83\x92", "\xe1\x83\x93", "\xe1\x83\x94", "\xe1\x83\x95",
    "\xe1\x83\x96", "\xe1\x83\x97", "\xe1\x83\x98", "\xe1\x83\x99", "\xe1\x83\x9a", "\xe1\x83\x9b", "\xe1\x83\x9c", "\xe1\x83\x9d",
    "\xe1\x83\x9e", "\xe1\x83\x9f", "\xe1\x83\xa0", "\xe1\x83\xa1", "\xe1\x83\xa2", "\xe1\x83\xa3", "\xe1\x83\xa4", "\xe1\x83\xa5",
    "\xe1\x83\xa6", "\xe1\x83\xa7", "\xe1\x83\xa8", "\xe1\x83\xa9", "\xe1\x83\xaa", "\xe1\x83\xab", "\xe1\x83\xac", "\xe1\x83\xad",
    "\xe1\x83\xae", "\xe1\x83\xaf", "\xe1\x83\xb0", "\xe1\x83\xb1", "\xe1\x83\xb2", "\xe1\x83\xb3", "\xe1\x83\xb4", "\xe1\x83\xb5",
    "\xe1\x83\xb6", "\xe1\x83\xb7", "\xe1\x83\xb8", "\xe1\x83\xb9", "\xe1\x83\xba", "\xe1\x83\xbd", "\xe1\x83\xbe", "\xe1\x83\xbf",
    "\xe1\xb8\x81", "\xe1\xb8\x83", "\xe1\xb8\x85", "\xe1\xb8\x87", "\xe1\xb8\x89", "\xe1\xb8\x8b", "\xe1\xb8\x8d", "\xe1\xb8\x8f",
    "\xe1\xb8\x91", "\xe1\xb8\x93", "\xe1\xb8\x95", "\xe1\xb8\x97", "\xe1\xb8\x99", "\xe1\xb8\x9b", "\xe1\xb8\x9d", "\xe1\xb8\x9f",
    "\xe1\xb8\xa1", "\xe1\xb8\xa3", "\xe1\xb8\xa5", "\xe1\xb8\xa7", "\xe1\xb8\xa9", "\xe1\xb8\xab", "\xe1\xb8\xad", "\xe1\xb8\xaf",
    "\xe1\xb8\xb1", "\xe1\xb8\xb3", "\xe1\xb8\xb5", "\xe1\xb8\xb7", "\xe1\xb8\xb9", "\xe1\xb8\xbb", "\xe1\xb8\xbd", "\xe1\xb8\xbf",
    "\xe1\xb9\x81", "\xe1\xb9\x83", "\xe1\xb9\x85", "\xe1\xb9\x87", "\xe1\xb9\x89", "\xe1\xb9\x8b", "\xe1\xb9\x8d", "\xe1\xb9\x8f",
    "\xe1\xb9\x91", "\xe1\xb9\x93", "\xe1\xb9\x95", "\xe1\xb9\x97", "\xe1\xb9\x99", "\xe1\xb9\x9b", "\xe1\xb9\x9d", "\xe1\xb9\x9f",
    "\xe1\xb9\xa1", "\xe1\xb9\xa3", "\xe1\xb9\xa5", "\xe1\xb9\xa7", "\xe1\xb9\xa9", "\xe1\xb9\xab", "\xe1\xb9\xad", "\xe1\xb9\xaf",
    "\xe1\xb9\xb1", "\xe1\xb9\xb3", "\xe1\xb9\xb5", "\xe1\xb9\xb7", "\xe1\xb9\xb9", "\xe1\xb9\xbb", "\xe1\xb9\xbd", "\xe1\xb9\xbf",
    "\xe1\xba\x81", "\xe1\xba\x83", "\xe1\xba\x85", "\xe1\xba\x87", "\xe1\xba\x89", "\xe1\xba\x8b", "\xe1\xba\x8d", "\xe1\xba\x8f",
    "\xe1\xba\x91", "\xe1\xba\x93", "\xe1\xba\x95", "\xc3\x9f", "\xe1\xba\xa1", "\xe1\xba\xa3", "\xe1\xba\xa5", "\xe1\xba\xa7",
    "\xe1\xba\xa9", "\xe1\xba\xab", "\xe1\xba\xad", "\xe1\xba\xaf", "\xe1\xba\xb1", "\xe1\xba\xb3", "\xe1\xba\xb5", "\xe1\xba\xb7",
    "\xe1\xba\xb9", "\xe1\xba\xbb", "\xe1\xba\xbd", "\xe1\xba\xbf", "\xe1\xbb\x81", "\xe1\xbb\x83", "\xe1\xbb\x85", "\xe1\xbb\x87",
    "\xe1\xbb\x89", "\xe1\xbb\x8b", "\xe1\xbb\x8d", "\xe1\xbb\x8f", "\xe1\xbb\x91", "\xe1\xbb\x93", "\xe1\xbb\x95", "\xe1\xbb\x97",
    "\xe1\xbb\x99", "\xe1\xbb\x9b", "\xe1\xbb\x9d", "\xe1\xbb\x9f", "\xe1\xbb\xa1", "\xe1\xbb\xa3", "\xe1\xbb\xa5", "\xe1\xbb\xa7",
    "\xe1\xbb\xa9", "\xe1\xbb\xab", "\xe1\xbb\xad", "\xe1\xbb\xaf", "\xe1\xbb\xb1", "\xe1\xbb\xb3", "\xe1\xbb\xb5", "\xe1\xbb\xb7",
    "\xe1\xbb\xb9", "\xe1\xbb\xbb", "\xe1\xbb\xbd", "\xe1\xbb\xbf", "\xe1\xbc\x80", "\xe1\xbc\x81", "\xe1\xbc\x82", "\xe1\xbc\x83",
    "\xe1\xbc\x84", "\xe1\xbc\x85", "\xe1\xbc\x86", "\xe1\xbc\x87", "\xe1\xbc\x90", "\xe1\xbc\x91", "\xe1\xbc\x92", "\xe1\xbc\x93",
    "\xe1\xbc\x94", "\xe1\xbc\x95", "\xe1\xbc\xa0", "\xe1\xbc\xa1", "\xe1\xbc\xa2", "\xe1\xbc\xa3", "\xe1\xbc\xa4", "\xe1\xbc\xa5",
    "\xe1\xbc\xa6", "\xe1\xbc\xa7", "\xe1\xbc\xb0", "\xe1\xbc\xb1", "\xe1\xbc\xb2", "\xe1\xbc\xb3", "\xe1\xbc\xb4", "\xe1\xbc\xb5",
    "\xe1\xbc\xb6", "\xe1\xbc\xb7", "\xe1\xbd\x80", "\xe1\xbd\x81", "\xe1\xbd\x82", "\xe1\xbd\x83", "\xe1\xbd\x84", "\xe1\xbd\x85",
    "\xe1\xbd\x91", "\xe1\xbd\x93", "\xe1\xbd\x95", "\xe1\xbd\x97", "\xe1\xbd\xa0", "\xe1\xbd\xa1", "\xe1\xbd\xa2", "\xe1\xbd\xa3",
    "\xe1\xbd\xa4", "\xe1\xbd\xa5", "\xe1\xbd\xa6", "\xe1\xbd\xa7", "\xe1\xbe\x80", "\xe1\xbe\x81", "\xe1\xbe\x82", "\xe1\xbe\x83",
    "\xe1\xbe\x84", "\xe1\xbe\x85", "\xe1\xbe\x86", "\xe1\xbe\x87", "\xe1\xbe\x90", "\xe1\xbe\x91", "\xe1\xbe\x92", "\xe1\xbe\x93",
    "\xe1\xbe\x94", "\xe1\xbe\x95", "\xe1\xbe\x96", "\xe1\xbe\x97", "\xe1\xbe\xa0", "\xe1\xbe\xa1", "\xe1\xbe\xa2", "\xe1\xbe\xa3",
    "\xe1\xbe\xa4", "\xe1\xbe\xa5", "\xe1\xbe\xa6", "\xe1\xbe\xa7", "\xe1\xbe\xb0", "\xe1\xbe\xb1", "\xe1\xbd\xb0", "\xe1\xbd\xb1",
    "\xe1\xbe\xb3", "\xe1\xbd\xb2", "\xe1\xbd\xb3", "\xe1\xbd\xb4", "\xe1\xbd\xb5", "\xe1\xbf\x83", "\xe1\xbf\x90", "\xe1\xbf\x91",
    "\xe1\xbd\xb6", "\xe1\xbd\xb7", "\xe1\xbf\xa0", "\xe1\xbf\xa1", "\xe1\xbd\xba", "\xe1\xbd\xbb", "\xe1\xbf\xa5", "\xe1\xbd\xb8",
    "\xe1\xbd\xb9", "\xe1\xbd\xbc", "\xe1\xbd\xbd", "\xe1\xbf\xb3", "\xcf\x89", "\x6b", "\xc3\xa5", "\xe2\x85\x8e",
    "\xe2\x85\xb0", "\xe2\x85\xb1", "\xe2\x85\xb2", "\xe2\x85\xb3", "\xe2\x85\xb4", "\xe2\x85\xb5", "\xe2\x85\xb6", "\xe2\x85\xb7",
    "\xe2\x85\xb8", "\xe2\x85\xb9", "\xe2\x85\xba", "\xe2\x85\xbb", "\xe2\x85\xbc", "\xe2\x85\xbd", "\xe2\x85\xbe", "\xe2\x85\xbf",
    "\xe2\x86\x84", "\xe2\x93\x90", "\xe2\x93\x91", "\xe2\x93\x92", "\xe2\x93\x93", "\xe2\x93\x94", "\xe2\x93\x95", "\xe2\x93\x96",
    "\xe2\x93\x97", "\xe2\x93\x98", "\xe2\x93\x99", "\xe2\x93\x9a", "\xe2\x93\x9b", "\xe2\x93\x9c", "\xe2\x93\x9d", "\xe2\x93\x9e",
    "\xe2\x93\x9f", "\xe2\x93\xa0", "\xe2\x93\xa1", "\xe2\x93\xa2", "\xe2\x93\xa3", "\xe2\x93\xa4", "\xe2\x93\xa5", "\xe2\x93\xa6",
    "\xe2\x93\xa7", "\xe2\x93\xa8", "\xe2\x93\xa9", "\xe2\xb0\xb0", "\xe2\xb0\xb1", "\xe2\xb0\xb2", "\xe2\xb0\xb3", "\xe2\xb0\xb4",
    "\xe2\xb0\xb5", "\xe2\xb0\xb6", "\xe2\xb0\xb7", "\xe2\xb0\xb8", "\xe2\xb0\xb9", "\xe2\xb0\xba", "\xe2\xb0\xbb", "\xe2\xb0\xbc",
    "\xe2\xb0\xbd", "\xe2\xb0\xbe", "\xe2\xb0\xbf", "\xe2\xb1\x80", "\xe2\xb1\x81", "\xe2\xb1\x82", "\xe2\xb1\x83", "\xe2\xb1\x84",
    "\xe2\xb1\x85", "\xe2\xb1\x86", "\xe2\xb1\x87", "\xe2\xb1\x88", "\xe2\xb1\x89", "\xe2\xb1\x8a", "\xe2\xb1\x8b", "\xe2\xb1\x8c",
    "\xe2\xb1\x8d", "\xe2\xb1\x8e", "\xe2\xb1\x8f", "\xe2\xb1\x90", "\xe2\xb1\x91", "\xe2\xb1\x92", "\xe2\xb1\x93", "\xe2\xb1\x94",
    "\xe2\xb1\x95", "\xe2\xb1\x96", "\xe2\xb1\x97", "\xe2\xb1\x98", "\xe2\xb1\x99", "\xe2\xb1\x9a", "\xe2\xb1\x9b", "\xe2\xb1\x9c",
    "\xe2\xb1\x9d", "\xe2\xb1\x9e", "\xe2\xb1\x9f", "\xe2\xb1\xa1", "\xc9\xab", "\xe1\xb5\xbd", "\xc9\xbd", "\xe2\xb1\xa8",
    "\xe2\xb1\xaa", "\xe2\xb1\xac", "\xc9\x91", "\xc9\xb1", "\xc9\x90", "\xc9\x92", "\xe2\xb1\xb3", "\xe2\xb1\xb6",
    "\xc8\xbf", "\xc9\x80", "\xe2\xb2\x81", "\xe2\xb2\x83", "\xe2\xb2\x85", "\xe2\xb2\x87", "\xe2\xb2\x89", "\xe2\xb2\x8b",
    "\xe2\xb2\x8d", "\xe2\xb2\x8f", "\xe2\xb2\x91", "\xe2\xb2\x93", "\xe2\xb2\x95", "\xe2\xb2\x97", "\xe2\xb2\x99", "\xe2\xb2\x9b",
    "\xe2\xb2\x9d", "\xe2\xb2\x9f", "\xe2\xb2\xa1", "\xe2\xb2\xa3", "\xe2\xb2\xa5", "\xe2\xb2\xa7", "\xe2\xb2\xa9", "\xe2\xb2\xab",
    "\xe2\xb2\xad", "\xe2\xb2\xaf", "\xe2\xb2\xb1", "\xe2\xb2\xb3", "\xe2\xb2\xb5", "\xe2\xb2\xb7", "\xe2\xb2\xb9", "\xe2\xb2\xbb",
    "\xe2\xb2\xbd", "\xe2\xb2\xbf", "\xe2\xb3\x81", "\xe2\xb3\x83", "\xe2\xb3\x85", "\xe2\xb3\x87", "\xe2\xb3\x89", "\xe2\xb3\x8b",
    "\xe2\xb3\x8d", "\xe2\xb3\x8f", "\xe2\xb3\x91", "\xe2\xb3\x93", "\xe2\xb3\x95", "\xe2\xb3\x97", "\xe2\xb3\x99", "\xe2\xb3\x9b",
    "\xe2\xb3\x9d", "\xe2\xb3\x9f", "\xe2\xb3\xa1", "\xe2\xb3\xa3", "\xe2\xb3\xac", "\xe2\xb3\xae", "\xe2\xb3\xb3", "\xea\x99\x81",
    "\xea\x99\x83", "\xea\x99\x85", "\xea\x99\x87", "\xea\x99\x89", "\xea\x99\x8b", "\xea\x99\x8d", "\xea\x99\x8f", "\xea\x99\x91",
    "\xea\x99\x93", "\xea\x99\x95", "\xea\x99\x97", "\xea\x99\x99", "\xea\x99\x9b", "\xea\x99\x9d", "\xea\x99\x9f", "\xea\x99\xa1",
    "\xea\x99\xa3", "\xea\x99\xa5", "\xea\x99\xa7", "\xea\x99\xa9", "\xea\x99\xab", "\xea\x99\xad", "\xea\x9a\x81", "\xea\x9a\x83",
    "\xea\x9a\x85", "\xea\x9a\x87", "\xea\x9a\x89", "\xea\x9a\x8b", "\xea\x9a\x8d", "\xea\x9a\x8f", "\xea\x9a\x91", "\xea\x9a\x93",
    "\xea\x9a\x95", "\xea\x9a\x97", "\xea\x9a\x99", "\xea\x9a\x9b", "\xea\x9c\xa3", "\xea\x9c\xa5", "\xea\x9c\xa7", "\xea\x9c\xa9",
    "\xea\x9c\xab", "\xea\x9c\xad", "\xea\x9c\xaf", "\xea\x9c\xb3", "\xea\x9c\xb5", "\xea\x9c\xb7", "\xea\x9c\xb9", "\xea\x9c\xbb",
    "\xea\x9c\xbd", "\xea\x9c\xbf", "\xea\x9d\x81", "\xea\x9d\x83", "\xea\x9d\x85", "\xea\x9d\x87", "\xea\x9d\x89", "\xea\x9d\x8b",
    "\xea\x9d\x8d", "\xea\x9d\x8f", "\xea\x9d\x91", "\xea\x9d\x93", "\xea\x9d\x95", "\xea\x9d\x97", "\xea\x9d\x99", "\xea\x9d\x9b",
    "\xea\x9d\x9d", "\xea\x9d\x9f", "\xea\x9d\xa1", "\xea\x9d\xa3", "\xea\x9d\xa5", "\xea\x9d\xa7", "\xea\x9d\xa9", "\xea\x9d\xab",
    "\xea\x9d\xad", "\xea\x9d\xaf", "\xea\x9d\xba", "\xea\x9d\xbc", "\xe1\xb5\xb9", "\xea\x9d\xbf", "\xea\x9e\x81", "\xea\x9e\x83",
    "\xea\x9e\x85", "\xea\x9e\x87", "\xea\x9e\x8c", "\xc9\xa5", "\xea\x9e\x91", "\xea\x9e\x93", "\xea\x9e\x97", "\xea\x9e\x99",
    "\xea\x9e\x9b", "\xea\x9e\x9d", "\xea\x9e\x9f", "\xea\x9e\xa1", "\xea\x9e\xa3", "\xea\x9e\xa5", "\xea\x9e\xa7", "\xea\x9e\xa9",
    "\xc9\xa6", "\xc9\x9c", "\xc9\xa1", "\xc9\xac", "\xc9\xaa", "\xca\x9e", "\xca\x87", "\xca\x9d",
    "\xea\xad\x93", "\xea\x9e\xb5", "\xea\x9e\xb7", "\xea\x9e\xb9", "\xea\x9e\xbb", "\xea\x9e\xbd", "\xea\x9e\xbf", "\xea\x9f\x81",
    "\xea\x9f\x83", "\xea\x9e\x94", "\xca\x82", "\xe1\xb6\x8e", "\xea\x9f\x88", "\xea\x9f\x8a", "\xea\x9f\x91", "\xea\x9f\x97",
    "\xea\x9f\x99", "\xea\x9f\xb6", "\xef\xbd\x81", "\xef\xbd\x82", "\xef\xbd\x83", "\xef\xbd\x84", "\xef\xbd\x85", "\xef\xbd\x86",
    "\xef\xbd\x87", "\xef\xbd\x88", "\xef\xbd\x89", "\xef\xbd\x8a", "\xef\xbd\x8b", "\xef\xbd\x8c", "\xef\xbd\x8d", "\xef\xbd\x8e",
    "\xef\xbd\x8f", "\xef\xbd\x90", "\xef\xbd\x91", "\xef\xbd\x92", "\xef\xbd\x93", "\xef\xbd\x94", "\xef\xbd\x95", "\xef\xbd\x96",
    "\xef\xbd\x97", "\xef\xbd\x98", "\xef\xbd\x99", "\xef\xbd\x9a", "\xf0\x90\x90\xa8", "\xf0\x90\x90\xa9", "\xf0\x90\x90\xaa", "\xf0\x90\x90\xab",
    "\xf0\x90\x90\xac", "\xf0\x90\x90\xad", "\xf0\x90\x90\xae", "\xf0\x90\x90\xaf", "\xf0\x90\x90\xb0", "\xf0\x90\x90\xb1", "\xf0\x90\x90\xb2", "\xf0\x90\x90\xb3",
    "\xf0\x90\x90\xb4", "\xf0\x90\x90\xb5", "\xf0\x90\x90\xb6", "\xf0\x90\x90\xb7", "\xf0\x90\x90\xb8", "\xf0\x90\x90\xb9", "\xf0\x90\x90\xba", "\xf0\x90\x90\xbb",
    "\xf0\x90\x90\xbc", "\xf0\x90\x90\xbd", "\xf0\x90\x90\xbe", "\xf0\x90\x90\xbf", "\xf0\x90\x91\x80", "\xf0\x90\x91\x81", "\xf0\x90\x91\x82", "\xf0\x90\x91\x83",
    "\xf0\x90\x91\x84", "\xf0\x90\x91\x85", "\xf0\x90\x91\x86", "\xf0\x90\x91\x87", "\xf0\x90\x91\x88", "\xf0\x90\x91\x89", "\xf0\x90\x91\x8a", "\xf0\x90\x91\x8b",
    "\xf0\x90\x91\x8c", "\xf0\x90\x91\x8d", "\xf0\x90\x91\x8e", "\xf0\x90\x91\x8f", "\xf0\x90\x93\x98", "\xf0\x90\x93\x99", "\xf0\x90\x93\x9a", "\xf0\x90\x93\x9b",
    "\xf0\x90\x93\x9c", "\xf0\x90\x93\x9d", "\xf0\x90\x93\x9e", "\xf0\x90\x93\x9f", "\xf0\x90\x93\xa0", "\xf0\x90\x93\xa1", "\xf0\x90\x93\xa2", "\xf0\x90\x93\xa3",
    "\xf0\x90\x93\xa4", "\xf0\x90\x93\xa5", "\xf0\x90\x93\xa6", "\xf0\x90\x93\xa7", "\xf0\x90\x93\xa8", "\xf0\x90\x93\xa9", "\xf0\x90\x93\xaa", "\xf0\x90\x93\xab",
    "\xf0\x90\x93\xac", "\xf0\x90\x93\xad", "\xf0\x90\x93\xae", "\xf0\x90\x93\xaf", "\xf0\x90\x93\xb0", "\xf0\x90\x93\xb1", "\xf0\x90\x93\xb2", "\xf0\x90\x93\xb3",
    "\xf0\x90\x93\xb4", "\xf0\x90\x93\xb5", "\xf0\x90\x93\xb6", "\xf0\x90\x93\xb7", "\xf0\x90\x93\xb8", "\xf0\x90\x93\xb9", "\xf0\x90\x93\xba", "\xf0\x90\x93\xbb",
    "\xf0\x90\x96\x97", "\xf0\x90\x96\x98", "\xf0\x90\x96\x99", "\xf0\x90\x96\x9a", "\xf0\x90\x96\x9b", "\xf0\x90\x96\x9c", "\xf0\x90\x96\x9d", "\xf0\x90\x96\x9e",
    "\xf0\x90\x96\x9f", "\xf0\x90\x96\xa0", "\xf0\x90\x96\xa1", "\xf0\x90\x96\xa3", "\xf0\x90\x96\xa4", "\xf0\x90\x96\xa5", "\xf0\x90\x96\xa6", "\xf0\x90\x96\xa7",
    "\xf0\x90\x96\xa8", "\xf0\x90\x96\xa9", "\xf0\x90\x96\xaa", "\xf0\x90\x96\xab", "\xf0\x90\x96\xac", "\xf0\x90\x96\xad", "\xf0\x90\x96\xae", "\xf0\x90\x96\xaf",
    "\xf0\x90\x96\xb0", "\xf0\x90\x96\xb1", "\xf0\x90\x96\xb3", "\xf0\x90\x96\xb4", "\xf0\x90\x96\xb5", "\xf0\x90\x96\xb6", "\xf0\x90\x96\xb7", "\xf0\x90\x96\xb8",
    "\xf0\x90\x96\xb9", "\xf0\x90\x96\xbb", "\xf0\x90\x96\xbc", "\xf0\x90\xb3\x80", "\xf0\x90\xb3\x81", "\xf0\x90\xb3\x82", "\xf0\x90\xb3\x83", "\xf0\x90\xb3\x84",
    "\xf0\x90\xb3\x85", "\xf0\x90\xb3\x86", "\xf0\x90\xb3\x87", "\xf0\x90\xb3\x88", "\xf0\x90\xb3\x89", "\xf0\x90\xb3\x8a", "\xf0\x90\xb3\x8b", "\xf0\x90\xb3\x8c",
    "\xf0\x90\xb3\x8d", "\xf0\x90\xb3\x8e", "\xf0\x90\xb3\x8f", "\xf0\x90\xb3\x90", "\xf0\x90\xb3\x91", "\xf0\x90\xb3\x92", "\xf0\x90\xb3\x93", "\xf0\x90\xb3\x94",
    "\xf0\x90\xb3\x95", "\xf0\x90\xb3\x96", "\xf0\x90\xb3\x97", "\xf0\x90\xb3\x98", "\xf0\x90\xb3\x99", "\xf0\x90\xb3\x9a", "\xf0\x90\xb3\x9b", "\xf0\x90\xb3\x9c",
    "\xf0\x90\xb3\x9d", "\xf0\x90\xb3\x9e", "\xf0\x90\xb3\x9f", "\xf0\x90\xb3\xa0", "\xf0\x90\xb3\xa1", "\xf0\x90\xb3\xa2", "\xf0\x90\xb3\xa3", "\xf0\x90\xb3\xa4",
    "\xf0\x90\xb3\xa5", "\xf0\x90\xb3\xa6", "\xf0\x90\xb3\xa7", "\xf0\x90\xb3\xa8", "\xf0\x90\xb3\xa9", "\xf0\x90\xb3\xaa", "\xf0\x90\xb3\xab", "\xf0\x90\xb3\xac",
    "\xf0\x90\xb3\xad", "\xf0\x90\xb3\xae", "\xf0\x90\xb3\xaf", "\xf0\x90\xb3\xb0", "\xf0\x90\xb3\xb1", "\xf0\x90\xb3\xb2", "\xf0\x91\xa3\x80", "\xf0\x91\xa3\x81",
    "\xf0\x91\xa3\x82", "\xf0\x91\xa3\x83", "\xf0\x91\xa3\x84", "\xf0\x91\xa3\x85", "\xf0\x91\xa3\x86", "\xf0\x91\xa3\x87", "\xf0\x91\xa3\x88", "\xf0\x91\xa3\x89",
    "\xf0\x91\xa3\x8a", "\xf0\x91\xa3\x8b", "\xf0\x91\xa3\x8c", "\xf0\x91\xa3\x8d", "\xf0\x91\xa3\x8e", "\xf0\x91\xa3\x8f", "\xf0\x91\xa3\x90", "\xf0\x91\xa3\x91",
    "\xf0\x91\xa3\x92", "\xf0\x91\xa3\x93", "\xf0\x91\xa3\x94", "\xf0\x91\xa3\x95", "\xf0\x91\xa3\x96", "\xf0\x91\xa3\x97", "\xf0\x91\xa3\x98", "\xf0\x91\xa3\x99",
    "\xf0\x91\xa3\x9a", "\xf0\x91\xa3\x9b", "\xf0\x91\xa3\x9c", "\xf0\x91\xa3\x9d", "\xf0\x91\xa3\x9e", "\xf0\x91\xa3\x9f", "\xf0\x96\xb9\xa0", "\xf0\x96\xb9\xa1",
    "\xf0\x96\xb9\xa2", "\xf0\x96\xb9\xa3", "\xf0\x96\xb9\xa4", "\xf0\x96\xb9\xa5", "\xf0\x96\xb9\xa6", "\xf0\x96\xb9\xa7", "\xf0\x96\xb9\xa8", "\xf0\x96\xb9\xa9",
    "\xf0\x96\xb9\xaa", "\xf0\x96\xb9\xab", "\xf0\x96\xb9\xac", "\xf0\x96\xb9\xad", "\xf0\x96\xb9\xae", "\xf0\x96\xb9\xaf", "\xf0\x96\xb9\xb0", "\xf0\x96\xb9\xb1",
    "\xf0\x96\xb9\xb2", "\xf0\x96\xb9\xb3", "\xf0\x96\xb9\xb4", "\xf0\x96\xb9\xb5", "\xf0\x96\xb9\xb6", "\xf0\x96\xb9\xb7", "\xf0\x96\xb9\xb8", "\xf0\x96\xb9\xb9",
    "\xf0\x96\xb9\xba", "\xf0\x96\xb9\xbb", "\xf0\x96\xb9\xbc", "\xf0\x96\xb9\xbd", "\xf0\x96\xb9\xbe", "\xf0\x96\xb9\xbf", "\xf0\x9e\xa4\xa2", "\xf0\x9e\xa4\xa3",
    "\xf0\x9e\xa4\xa4", "\xf0\x9e\xa4\xa5", "\xf0\x9e\xa4\xa6", "\xf0\x9e\xa4\xa7", "\xf0\x9e\xa4\xa8", "\xf0\x9e\xa4\xa9", "\xf0\x9e\xa4\xaa", "\xf0\x9e\xa4\xab",
    "\xf0\x9e\xa4\xac", "\xf0\x9e\xa4\xad", "\xf0\x9e\xa4\xae", "\xf0\x9e\xa4\xaf", "\xf0\x9e\xa4\xb0", "\xf0\x9e\xa4\xb1", "\xf0\x9e\xa4\xb2", "\xf0\x9e\xa4\xb3",
    "\xf0\x9e\xa4\xb4", "\xf0\x9e\xa4\xb5", "\xf0\x9e\xa4\xb6", "\xf0\x9e\xa4\xb7", "\xf0\x9e\xa4\xb8", "\xf0\x9e\xa4\xb9", "\xf0\x9e\xa4\xba", "\xf0\x9e\xa4\xbb",
    "\xf0\x9e\xa4\xbc", "\xf0\x9e\xa4\xbd", "\xf0\x9e\xa4\xbe", "\xf0\x9e\xa4\xbf", "\xf0\x9e\xa5\x80", "\xf0\x9e\xa5\x81", "\xf0\x9e\xa5\x82", "\xf0\x9e\xa5\x83",
};

static const uint32_t ae_uc_ignorable[437][2] = {
    {0x27, 0x27}, {0x2E, 0x2E}, {0x3A, 0x3A}, {0x5E, 0x5E}, {0x60, 0x60}, {0xA8, 0xA8},
    {0xAD, 0xAD}, {0xAF, 0xAF}, {0xB4, 0xB4}, {0xB7, 0xB8}, {0x2B0, 0x36F}, {0x374, 0x375},
    {0x37A, 0x37A}, {0x384, 0x385}, {0x387, 0x387}, {0x483, 0x489}, {0x559, 0x559}, {0x55F, 0x55F},
    {0x591, 0x5BD}, {0x5BF, 0x5BF}, {0x5C1, 0x5C2}, {0x5C4, 0x5C5}, {0x5C7, 0x5C7}, {0x5F4, 0x5F4},
    {0x600, 0x605}, {0x610, 0x61A}, {0x61C, 0x61C}, {0x640, 0x640}, {0x64B, 0x65F}, {0x670, 0x670},
    {0x6D6, 0x6DD}, {0x6DF, 0x6E8}, {0x6EA, 0x6ED}, {0x70F, 0x70F}, {0x711, 0x711}, {0x730, 0x74A},
    {0x7A6, 0x7B0}, {0x7EB, 0x7F5}, {0x7FA, 0x7FA}, {0x7FD, 0x7FD}, {0x816, 0x82D}, {0x859, 0x85B},
    {0x888, 0x888}, {0x890, 0x891}, {0x898, 0x89F}, {0x8C9, 0x902}, {0x93A, 0x93A}, {0x93C, 0x93C},
    {0x941, 0x948}, {0x94D, 0x94D}, {0x951, 0x957}, {0x962, 0x963}, {0x971, 0x971}, {0x981, 0x981},
    {0x9BC, 0x9BC}, {0x9C1, 0x9C4}, {0x9CD, 0x9CD}, {0x9E2, 0x9E3}, {0x9FE, 0x9FE}, {0xA01, 0xA02},
    {0xA3C, 0xA3C}, {0xA41, 0xA42}, {0xA47, 0xA48}, {0xA4B, 0xA4D}, {0xA51, 0xA51}, {0xA70, 0xA71},
    {0xA75, 0xA75}, {0xA81, 0xA82}, {0xABC, 0xABC}, {0xAC1, 0xAC5}, {0xAC7, 0xAC8}, {0xACD, 0xACD},
    {0xAE2, 0xAE3}, {0xAFA, 0xAFF}, {0xB01, 0xB01}, {0xB3C, 0xB3C}, {0xB3F, 0xB3F}, {0xB41, 0xB44},
    {0xB4D, 0xB4D}, {0xB55, 0xB56}, {0xB62, 0xB63}, {0xB82, 0xB82}, {0xBC0, 0xBC0}, {0xBCD, 0xBCD},
    {0xC00, 0xC00}, {0xC04, 0xC04}, {0xC3C, 0xC3C}, {0xC3E, 0xC40}, {0xC46, 0xC48}, {0xC4A, 0xC4D},
    {0xC55, 0xC56}, {0xC62, 0xC63}, {0xC81, 0xC81}, {0xCBC, 0xCBC}, {0xCBF, 0xCBF}, {0xCC6, 0xCC6},
    {0xCCC, 0xCCD}, {0xCE2, 0xCE3}, {0xD00, 0xD01}, {0xD3B, 0xD3C}, {0xD41, 0xD44}, {0xD4D, 0xD4D},
    {0xD62, 0xD63}, {0xD81, 0xD81}, {0xDCA, 0xDCA}, {0xDD2, 0xDD4}, {0xDD6, 0xDD6}, {0xE31, 0xE31},
    {0xE34, 0xE3A}, {0xE46, 0xE4E}, {0xEB1, 0xEB1}, {0xEB4, 0xEBC}, {0xEC6, 0xEC6}, {0xEC8, 0xECE},
    {0xF18, 0xF19}, {0xF35, 0xF35}, {0xF37, 0xF37}, {0xF39, 0xF39}, {0xF71, 0xF7E}, {0xF80, 0xF84},
    {0xF86, 0xF87}, {0xF8D, 0xF97}, {0xF99, 0xFBC}, {0xFC6, 0xFC6}, {0x102D, 0x1030}, {0x1032, 0x1037},
    {0x1039, 0x103A}, {0x103D, 0x103E}, {0x1058, 0x1059}, {0x105E, 0x1060}, {0x1071, 0x1074}, {0x1082, 0x1082},
    {0x1085, 0x1086}, {0x108D, 0x108D}, {0x109D, 0x109D}, {0x10FC, 0x10FC}, {0x135D, 0x135F}, {0x1712, 0x1714},
    {0x1732, 0x1733}, {0x1752, 0x1753}, {0x1772, 0x1773}, {0x17B4, 0x17B5}, {0x17B7, 0x17BD}, {0x17C6, 0x17C6},
    {0x17C9, 0x17D3}, {0x17D7, 0x17D7}, {0x17DD, 0x17DD}, {0x180B, 0x180F}, {0x1843, 0x1843}, {0x1885, 0x1886},
    {0x18A9, 0x18A9}, {0x1920, 0x1922}, {0x1927, 0x1928}, {0x1932, 0x1932}, {0x1939, 0x193B}, {0x1A17, 0x1A18},
    {0x1A1B, 0x1A1B}, {0x1A56, 0x1A56}, {0x1A58, 0x1A5E}, {0x1A60, 0x1A60}, {0x1A62, 0x1A62}, {0x1A65, 0x1A6C},
    {0x1A73, 0x1A7C}, {0x1A7F, 0x1A7F}, {0x1AA7, 0x1AA7}, {0x1AB0, 0x1ACE}, {0x1B00, 0x1B03}, {0x1B34, 0x1B34},
    {0x1B36, 0x1B3A}, {0x1B3C, 0x1B3C}, {0x1B42, 0x1B42}, {0x1B6B, 0x1B73}, {0x1B80, 0x1B81}, {0x1BA2, 0x1BA5},
    {0x1BA8, 0x1BA9}, {0x1BAB, 0x1BAD}, {0x1BE6, 0x1BE6}, {0x1BE8, 0x1BE9}, {0x1BED, 0x1BED}, {0x1BEF, 0x1BF1},
    {0x1C2C, 0x1C33}, {0x1C36, 0x1C37}, {0x1C78, 0x1C7D}, {0x1CD0, 0x1CD2}, {0x1CD4, 0x1CE0}, {0x1CE2, 0x1CE8},
    {0x1CED, 0x1CED}, {0x1CF4, 0x1CF4}, {0x1CF8, 0x1CF9}, {0x1D2C, 0x1D6A}, {0x1D78, 0x1D78}, {0x1D9B, 0x1DFF},
    {0x1FBD, 0x1FBD}, {0x1FBF, 0x1FC1}, {0x1FCD, 0x1FCF}, {0x1FDD, 0x1FDF}, {0x1FED, 0x1FEF}, {0x1FFD, 0x1FFE},
    {0x200B, 0x200F}, {0x2018, 0x2019}, {0x2024, 0x2024}, {0x2027, 0x2027}, {0x202A, 0x202E}, {0x2060, 0x2064},
    {0x2066, 0x206F}, {0x2071, 0x2071}, {0x207F, 0x207F}, {0x2090, 0x209C}, {0x20D0, 0x20F0}, {0x2C7C, 0x2C7D},
    {0x2CEF, 0x2CF1}, {0x2D6F, 0x2D6F}, {0x2D7F, 0x2D7F}, {0x2DE0, 0x2DFF}, {0x2E2F, 0x2E2F}, {0x3005, 0x3005},
    {0x302A, 0x302D}, {0x3031, 0x3035}, {0x303B, 0x303B}, {0x3099, 0x309E}, {0x30FC, 0x30FE}, {0xA015, 0xA015},
    {0xA4F8, 0xA4FD}, {0xA60C, 0xA60C}, {0xA66F, 0xA672}, {0xA674, 0xA67D}, {0xA67F, 0xA67F}, {0xA69C, 0xA69F},
    {0xA6F0, 0xA6F1}, {0xA700, 0xA721}, {0xA770, 0xA770}, {0xA788, 0xA78A}, {0xA7F2, 0xA7F4}, {0xA7F8, 0xA7F9},
    {0xA802, 0xA802}, {0xA806, 0xA806}, {0xA80B, 0xA80B}, {0xA825, 0xA826}, {0xA82C, 0xA82C}, {0xA8C4, 0xA8C5},
    {0xA8E0, 0xA8F1}, {0xA8FF, 0xA8FF}, {0xA926, 0xA92D}, {0xA947, 0xA951}, {0xA980, 0xA982}, {0xA9B3, 0xA9B3},
    {0xA9B6, 0xA9B9}, {0xA9BC, 0xA9BD}, {0xA9CF, 0xA9CF}, {0xA9E5, 0xA9E6}, {0xAA29, 0xAA2E}, {0xAA31, 0xAA32},
    {0xAA35, 0xAA36}, {0xAA43, 0xAA43}, {0xAA4C, 0xAA4C}, {0xAA70, 0xAA70}, {0xAA7C, 0xAA7C}, {0xAAB0, 0xAAB0},
    {0xAAB2, 0xAAB4}, {0xAAB7, 0xAAB8}, {0xAABE, 0xAABF}, {0xAAC1, 0xAAC1}, {0xAADD, 0xAADD}, {0xAAEC, 0xAAED},
    {0xAAF3, 0xAAF4}, {0xAAF6, 0xAAF6}, {0xAB5B, 0xAB5F}, {0xAB69, 0xAB6B}, {0xABE5, 0xABE5}, {0xABE8, 0xABE8},
    {0xABED, 0xABED}, {0xFB1E, 0xFB1E}, {0xFBB2, 0xFBC2}, {0xFE00, 0xFE0F}, {0xFE13, 0xFE13}, {0xFE20, 0xFE2F},
    {0xFE52, 0xFE52}, {0xFE55, 0xFE55}, {0xFEFF, 0xFEFF}, {0xFF07, 0xFF07}, {0xFF0E, 0xFF0E}, {0xFF1A, 0xFF1A},
    {0xFF3E, 0xFF3E}, {0xFF40, 0xFF40}, {0xFF70, 0xFF70}, {0xFF9E, 0xFF9F}, {0xFFE3, 0xFFE3}, {0xFFF9, 0xFFFB},
    {0x101FD, 0x101FD}, {0x102E0, 0x102E0}, {0x10376, 0x1037A}, {0x10780, 0x10785}, {0x10787, 0x107B0}, {0x107B2, 0x107BA},
    {0x10A01, 0x10A03}, {0x10A05, 0x10A06}, {0x10A0C, 0x10A0F}, {0x10A38, 0x10A3A}, {0x10A3F, 0x10A3F}, {0x10AE5, 0x10AE6},
    {0x10D24, 0x10D27}, {0x10EAB, 0x10EAC}, {0x10EFD, 0x10EFF}, {0x10F46, 0x10F50}, {0x10F82, 0x10F85}, {0x11001, 0x11001},
    {0x11038, 0x11046}, {0x11070, 0x11070}, {0x11073, 0x11074}, {0x1107F, 0x11081}, {0x110B3, 0x110B6}, {0x110B9, 0x110BA},
    {0x110BD, 0x110BD}, {0x110C2, 0x110C2}, {0x110CD, 0x110CD}, {0x11100, 0x11102}, {0x11127, 0x1112B}, {0x1112D, 0x11134},
    {0x11173, 0x11173}, {0x11180, 0x11181}, {0x111B6, 0x111BE}, {0x111C9, 0x111CC}, {0x111CF, 0x111CF}, {0x1122F, 0x11231},
    {0x11234, 0x11234}, {0x11236, 0x11237}, {0x1123E, 0x1123E}, {0x11241, 0x11241}, {0x112DF, 0x112DF}, {0x112E3, 0x112EA},
    {0x11300, 0x11301}, {0x1133B, 0x1133C}, {0x11340, 0x11340}, {0x11366, 0x1136C}, {0x11370, 0x11374}, {0x11438, 0x1143F},
    {0x11442, 0x11444}, {0x11446, 0x11446}, {0x1145E, 0x1145E}, {0x114B3, 0x114B8}, {0x114BA, 0x114BA}, {0x114BF, 0x114C0},
    {0x114C2, 0x114C3}, {0x115B2, 0x115B5}, {0x115BC, 0x115BD}, {0x115BF, 0x115C0}, {0x115DC, 0x115DD}, {0x11633, 0x1163A},
    {0x1163D, 0x1163D}, {0x1163F, 0x11640}, {0x116AB, 0x116AB}, {0x116AD, 0x116AD}, {0x116B0, 0x116B5}, {0x116B7, 0x116B7},
    {0x1171D, 0x1171F}, {0x11722, 0x11725}, {0x11727, 0x1172B}, {0x1182F, 0x11837}, {0x11839, 0x1183A}, {0x1193B, 0x1193C},
    {0x1193E, 0x1193E}, {0x11943, 0x11943}, {0x119D4, 0x119D7}, {0x119DA, 0x119DB}, {0x119E0, 0x119E0}, {0x11A01, 0x11A0A},
    {0x11A33, 0x11A38}, {0x11A3B, 0x11A3E}, {0x11A47, 0x11A47}, {0x11A51, 0x11A56}, {0x11A59, 0x11A5B}, {0x11A8A, 0x11A96},
    {0x11A98, 0x11A99}, {0x11C30, 0x11C36}, {0x11C38, 0x11C3D}, {0x11C3F, 0x11C3F}, {0x11C92, 0x11CA7}, {0x11CAA, 0x11CB0},
    {0x11CB2, 0x11CB3}, {0x11CB5, 0x11CB6}, {0x11D31, 0x11D36}, {0x11D3A, 0x11D3A}, {0x11D3C, 0x11D3D}, {0x11D3F, 0x11D45},
    {0x11D47, 0x11D47}, {0x11D90, 0x11D91}, {0x11D95, 0x11D95}, {0x11D97, 0x11D97}, {0x11EF3, 0x11EF4}, {0x11F00, 0x11F01},
    {0x11F36, 0x11F3A}, {0x11F40, 0x11F40}, {0x11F42, 0x11F42}, {0x13430, 0x13440}, {0x13447, 0x13455}, {0x16AF0, 0x16AF4},
    {0x16B30, 0x16B36}, {0x16B40, 0x16B43}, {0x16F4F, 0x16F4F}, {0x16F8F, 0x16F9F}, {0x16FE0, 0x16FE1}, {0x16FE3, 0x16FE4},
    {0x1AFF0, 0x1AFF3}, {0x1AFF5, 0x1AFFB}, {0x1AFFD, 0x1AFFE}, {0x1BC9D, 0x1BC9E}, {0x1BCA0, 0x1BCA3}, {0x1CF00, 0x1CF2D},
    {0x1CF30, 0x1CF46}, {0x1D167, 0x1D169}, {0x1D173, 0x1D182}, {0x1D185, 0x1D18B}, {0x1D1AA, 0x1D1AD}, {0x1D242, 0x1D244},
    {0x1DA00, 0x1DA36}, {0x1DA3B, 0x1DA6C}, {0x1DA75, 0x1DA75}, {0x1DA84, 0x1DA84}, {0x1DA9B, 0x1DA9F}, {0x1DAA1, 0x1DAAF},
    {0x1E000, 0x1E006}, {0x1E008, 0x1E018}, {0x1E01B, 0x1E021}, {0x1E023, 0x1E024}, {0x1E026, 0x1E02A}, {0x1E030, 0x1E06D},
    {0x1E08F, 0x1E08F}, {0x1E130, 0x1E13D}, {0x1E2AE, 0x1E2AE}, {0x1E2EC, 0x1E2EF}, {0x1E4EB, 0x1E4EF}, {0x1E8D0, 0x1E8D6},
    {0x1E944, 0x1E94B}, {0x1F3FB, 0x1F3FF}, {0xE0001, 0xE0001}, {0xE0020, 0xE007F}, {0xE0100, 0xE01EF},
};

static const uint32_t ae_uc_cased[150][2] = {
    {0x41, 0x5A}, {0x61, 0x7A}, {0xAA, 0xAA}, {0xB5, 0xB5}, {0xBA, 0xBA}, {0xC0, 0xD6},
    {0xD8, 0xF6}, {0xF8, 0x1BA}, {0x1BC, 0x1BF}, {0x1C4, 0x293}, {0x295, 0x2AF}, {0x370, 0x373},
    {0x376, 0x377}, {0x37B, 0x37D}, {0x37F, 0x37F}, {0x386, 0x386}, {0x388, 0x38A}, {0x38C, 0x38C},
    {0x38E, 0x3A1}, {0x3A3, 0x3F5}, {0x3F7, 0x481}, {0x48A, 0x52F}, {0x531, 0x556}, {0x560, 0x588},
    {0x10A0, 0x10C5}, {0x10C7, 0x10C7}, {0x10CD, 0x10CD}, {0x10D0, 0x10FA}, {0x10FD, 0x10FF}, {0x13A0, 0x13F5},
    {0x13F8, 0x13FD}, {0x1C80, 0x1C88}, {0x1C90, 0x1CBA}, {0x1CBD, 0x1CBF}, {0x1D00, 0x1D2B}, {0x1D6B, 0x1D77},
    {0x1D79, 0x1D9A}, {0x1E00, 0x1F15}, {0x1F18, 0x1F1D}, {0x1F20, 0x1F45}, {0x1F48, 0x1F4D}, {0x1F50, 0x1F57},
    {0x1F59, 0x1F59}, {0x1F5B, 0x1F5B}, {0x1F5D, 0x1F5D}, {0x1F5F, 0x1F7D}, {0x1F80, 0x1FB4}, {0x1FB6, 0x1FBC},
    {0x1FBE, 0x1FBE}, {0x1FC2, 0x1FC4}, {0x1FC6, 0x1FCC}, {0x1FD0, 0x1FD3}, {0x1FD6, 0x1FDB}, {0x1FE0, 0x1FEC},
    {0x1FF2, 0x1FF4}, {0x1FF6, 0x1FFC}, {0x2102, 0x2102}, {0x2107, 0x2107}, {0x210A, 0x2113}, {0x2115, 0x2115},
    {0x2119, 0x211D}, {0x2124, 0x2124}, {0x2126, 0x2126}, {0x2128, 0x2128}, {0x212A, 0x212D}, {0x212F, 0x2134},
    {0x2139, 0x2139}, {0x213C, 0x213F}, {0x2145, 0x2149}, {0x214E, 0x214E}, {0x2160, 0x217F}, {0x2183, 0x2184},
    {0x24B6, 0x24E9}, {0x2C00, 0x2C7B}, {0x2C7E, 0x2CE4}, {0x2CEB, 0x2CEE}, {0x2CF2, 0x2CF3}, {0x2D00, 0x2D25},
    {0x2D27, 0x2D27}, {0x2D2D, 0x2D2D}, {0xA640, 0xA66D}, {0xA680, 0xA69B}, {0xA722, 0xA76F}, {0xA771, 0xA787},
    {0xA78B, 0xA78E}, {0xA790, 0xA7CA}, {0xA7D0, 0xA7D1}, {0xA7D3, 0xA7D3}, {0xA7D5, 0xA7D9}, {0xA7F5, 0xA7F6},
    {0xA7FA, 0xA7FA}, {0xAB30, 0xAB5A}, {0xAB60, 0xAB68}, {0xAB70, 0xABBF}, {0xFB00, 0xFB06}, {0xFB13, 0xFB17},
    {0xFF21, 0xFF3A}, {0xFF41, 0xFF5A}, {0x10400, 0x1044F}, {0x104B0, 0x104D3}, {0x104D8, 0x104FB}, {0x10570, 0x1057A},
    {0x1057C, 0x1058A}, {0x1058C, 0x10592}, {0x10594, 0x10595}, {0x10597, 0x105A1}, {0x105A3, 0x105B1}, {0x105B3, 0x105B9},
    {0x105BB, 0x105BC}, {0x10C80, 0x10CB2}, {0x10CC0, 0x10CF2}, {0x118A0, 0x118DF}, {0x16E40, 0x16E7F}, {0x1D400, 0x1D454},
    {0x1D456, 0x1D49C}, {0x1D49E, 0x1D49F}, {0x1D4A2, 0x1D4A2}, {0x1D4A5, 0x1D4A6}, {0x1D4A9, 0x1D4AC}, {0x1D4AE, 0x1D4B9},
    {0x1D4BB, 0x1D4BB}, {0x1D4BD, 0x1D4C3}, {0x1D4C5, 0x1D505}, {0x1D507, 0x1D50A}, {0x1D50D, 0x1D514}, {0x1D516, 0x1D51C},
    {0x1D51E, 0x1D539}, {0x1D53B, 0x1D53E}, {0x1D540, 0x1D544}, {0x1D546, 0x1D546}, {0x1D54A, 0x1D550}, {0x1D552, 0x1D6A5},
    {0x1D6A8, 0x1D6C0}, {0x1D6C2, 0x1D6DA}, {0x1D6DC, 0x1D6FA}, {0x1D6FC, 0x1D714}, {0x1D716, 0x1D734}, {0x1D736, 0x1D74E},
    {0x1D750, 0x1D76E}, {0x1D770, 0x1D788}, {0x1D78A, 0x1D7A8}, {0x1D7AA, 0x1D7C2}, {0x1D7C4, 0x1D7CB}, {0x1DF00, 0x1DF09},
    {0x1DF0B, 0x1DF1E}, {0x1DF25, 0x1DF2A}, {0x1E900, 0x1E943}, {0x1F130, 0x1F149}, {0x1F150, 0x1F169}, {0x1F170, 0x1F189},
};

#endif

/* ==========================================================================
 * Aether native value runtime (included after aether_rt.h)
 *
 * Scalars the checker can type statically (Int, Float, Bool, dec128) stay
 * unboxed in C locals. Every other value is an `ae_val`: a 16-byte tagged
 * word whose heap payload (Str, List, Map, Tuple, struct/enum, Result,
 * closure, cell, boxed dec) carries an atomic reference count.
 *
 * Value semantics follow the AVM's Perceus model: copies share the object
 * (rc++), and a mutation of an object whose rc > 1 copies it first, so the
 * mutation is never observed through another binding. Objects are freed as
 * soon as their last reference is dropped; there is no garbage collector.
 *
 * Printing, equality, ordering, hashing and every method implemented here
 * follow aether/values.py and aether/builtins.py exactly, so a native binary
 * prints what `ae run` prints.
 * ========================================================================== */
#include <errno.h>
#include <time.h>
#include <ctype.h>

typedef enum {
    AE_NULL = 0, AE_BOOL, AE_INT, AE_FLOAT, AE_DEC, AE_STR, AE_LIST, AE_MAP, AE_TUPLE, AE_STRUCT,
    AE_RESULT, AE_CLOSURE, AE_CELL, AE_RANGE, AE_CHAN, AE_TASK, AE_CBLOB, AE_PTR, AE_TYPE, AE_TENSOR, AE_PYOBJ, AE_SOCK
} ae_tag;

typedef struct ae_obj { volatile long rc; uint32_t kind; uint32_t flags; } ae_obj;
#define AE_IMMORTAL 1u

typedef struct ae_val { uint32_t tag; uint32_t aux; union { int64_t i; double f; bool b; ae_obj* o; void* p; } u; } ae_val;

static const ae_val AE_NULLV = {AE_NULL, 0, {0}};

/* ------------------------------------------------------------------ object layouts */
typedef struct { ae_obj h; ae_dec d; } ae_decbox;
typedef struct { ae_obj h; int64_t len; int64_t cps; uint64_t hash; char data[]; } ae_strobj;
typedef struct { ae_obj h; int64_t len, cap; ae_val* items; } ae_listobj;
typedef struct { ae_obj h; int64_t n; ae_val items[]; } ae_tupleobj;
typedef struct { ae_val k, v; uint64_t hash; int live; } ae_mapent;
typedef struct { ae_obj h; int64_t count, nent, capent; ae_mapent* ent; int64_t* idx; int64_t idxcap; } ae_mapobj;
typedef struct ae_type { const char* name; int nfields; const char* const* fields; const char* enum_name; int positional; } ae_type;
typedef struct { ae_obj h; const ae_type* t; ae_val f[]; } ae_structobj;
typedef struct { ae_obj h; bool ok; ae_val v; } ae_resultobj;
typedef struct ae_closure { ae_obj h; ae_val (*fn)(struct ae_closure* self, int argc, ae_val* argv); const char* name; int nfree; ae_val free[]; } ae_closure;
typedef struct { ae_obj h; ae_val v; } ae_cellobj;
typedef struct { ae_obj h; int64_t start, stop, step; } ae_rangeobj;
typedef struct { ae_obj h; ae_chan* ch; } ae_chanobj;
typedef struct { ae_obj h; ae_thread th; ae_val result; volatile int done; ae_str panic; ae_mutex m; ae_waiter* waiters; } ae_taskobj;
typedef struct { ae_obj h; size_t n; const char* tname; char data[]; } ae_cblobobj;     /* a C struct value (import c) */

/* ------------------------------------------------------------------ heap telemetry (`rc_stats()`)
   The AVM's counters, kept per OS thread and summed on demand. A program that never calls rc_stats()
   leaves `ae_rc_counting` off, so the hot paths pay one predicted branch; Perceus reuses are always
   counted (they are rare and cheap). */
enum { AE_RC_ALLOCS, AE_RC_FREES, AE_RC_REUSES, AE_RC_COPIES, AE_RC_IN_PLACE, AE_RC_DUPS, AE_RC_DROPS,
       AE_RC_REGION_ALLOCS, AE_RC_REGION_FREES, AE_RC_N };
static const char* const ae_rc_names[AE_RC_N] = {"allocs", "frees", "reuses", "copies", "in_place", "dups",
                                                  "drops", "region_allocs", "region_frees"};
typedef struct ae_rcstats { int64_t c[AE_RC_N]; struct ae_rcstats* next; } ae_rcstats;
static int ae_rc_counting = 0;
static ae_rcstats* volatile ae_rc_blocks = NULL;
static _Thread_local ae_rcstats* ae_rc_tls = NULL;
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static ae_rcstats* ae_rcs(void) {                    /* this thread's block (fibers may migrate) */
    ae_rcstats* b = ae_rc_tls;
    if (!b) {
        b = (ae_rcstats*)calloc(1, sizeof *b);
        if (!b) return NULL;
        ae_rcstats* head;
        do { head = ae_rc_blocks; b->next = head; }
        while (!__atomic_compare_exchange_n(&ae_rc_blocks, &head, b, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE));
        ae_rc_tls = b;
    }
    return b;
}
static inline void ae_rc_count(int which) {
    if (__builtin_expect(ae_rc_counting, 0) || which == AE_RC_REUSES) { ae_rcstats* b = ae_rcs(); if (b) b->c[which]++; }
}
static int64_t ae_rc_total(int which) {
    int64_t n = 0;
    for (ae_rcstats* b = ae_rc_blocks; b; b = b->next) n += b->c[which];
    return n;
}

/* ------------------------------------------------------------------ allocation and reference counts */
static void ae_free_obj(ae_obj* o);
#ifdef AE_TRACK_LIVE
static volatile long ae_live_objects = 0;
#  ifdef _WIN32
#    define AE_LIVE_ADD(d) InterlockedExchangeAdd(&ae_live_objects, (d))
#  else
#    define AE_LIVE_ADD(d) __atomic_add_fetch(&ae_live_objects, (d), __ATOMIC_RELAXED)
#  endif
#else
#  define AE_LIVE_ADD(d) ((void)0)
#endif
static inline void* ae_new_obj(size_t sz, ae_tag kind) {
    ae_obj* o = (ae_obj*)malloc(sz);
    if (!o) ae_panic("out of memory");
    o->rc = 1; o->kind = kind; o->flags = 0;
    AE_LIVE_ADD(1);
    ae_rc_count(AE_RC_ALLOCS);
    return o;
}
static inline int ae_is_heap(uint32_t tag) { return (tag >= AE_DEC && tag <= AE_CBLOB) || tag == AE_TENSOR || tag == AE_PYOBJ || tag == AE_SOCK; }
#ifdef _WIN32
static inline void ae_rc_inc(ae_obj* o) { InterlockedIncrement(&o->rc); }
static inline long ae_rc_dec(ae_obj* o) { return InterlockedDecrement(&o->rc); }
#else
static inline void ae_rc_inc(ae_obj* o) { __atomic_add_fetch(&o->rc, 1, __ATOMIC_RELAXED); }
static inline long ae_rc_dec(ae_obj* o) { return __atomic_sub_fetch(&o->rc, 1, __ATOMIC_ACQ_REL); }
#endif
static inline ae_val ae_dup(ae_val v) {
    if (ae_is_heap(v.tag) && !(v.u.o->flags & AE_IMMORTAL)) { ae_rc_inc(v.u.o); ae_rc_count(AE_RC_DUPS); }
    return v;
}
static inline void ae_drop(ae_val v) {
    if (ae_is_heap(v.tag) && !(v.u.o->flags & AE_IMMORTAL)) {
        ae_rc_count(AE_RC_DROPS);
        if (ae_rc_dec(v.u.o) == 0) ae_free_obj(v.u.o);
    }
}
/* the value of a local at its last use: ownership moves out, the variable is left empty (Perceus) */
static inline ae_val ae_take(ae_val* slot) { ae_val v = *slot; slot->tag = AE_NULL; slot->aux = 0; slot->u.i = 0; return v; }
static inline int ae_unique(ae_val v) { return !ae_is_heap(v.tag) || v.u.o->rc == 1; }
/* assign with drop of the previous value: `x = v` where x owns its value */
#define AE_SET(lv, val) do { ae_val __nv = (val); ae_val __ov = (lv); (lv) = __nv; ae_drop(__ov); } while (0)

/* ------------------------------------------------------------------ constructors */
static inline ae_val ae_int(int64_t i) { ae_val v; v.tag = AE_INT; v.aux = 0; v.u.i = i; return v; }
static inline ae_val ae_float(double f) { ae_val v; v.tag = AE_FLOAT; v.aux = 0; v.u.f = f; return v; }
static inline ae_val ae_bool(bool b) { ae_val v; v.tag = AE_BOOL; v.aux = 0; v.u.i = 0; v.u.b = b; return v; }
static inline ae_val ae_obj_val(void* o, ae_tag tag) { ae_val v; v.tag = tag; v.aux = 0; v.u.o = (ae_obj*)o; return v; }
static inline ae_val ae_ptr(void* p) { ae_val v; v.tag = AE_PTR; v.aux = 0; v.u.p = p; return v; }
static ae_val ae_decv(ae_dec d) { ae_decbox* b = (ae_decbox*)ae_new_obj(sizeof *b, AE_DEC); b->d = d; return ae_obj_val(b, AE_DEC); }

static const char* ae_tag_name(ae_val v);
static ae_str ae_cstr(ae_val v);
static void ae_type_panic(const char* what, ae_val v) {
    char b[256]; snprintf(b, sizeof b, "%s, got %s", what, ae_tag_name(v)); ae_panic(ae_strn(b, strlen(b)));
}
/* unboxing (checked: values from untyped code may hold anything) */
static inline int64_t ae_as_int(ae_val v) { if (v.tag == AE_INT) return v.u.i; if (v.tag == AE_BOOL) return v.u.b; ae_type_panic("expected Int", v); return 0; }
static inline double ae_as_float(ae_val v) { if (v.tag == AE_FLOAT) return v.u.f; if (v.tag == AE_INT) return (double)v.u.i; ae_type_panic("expected Float", v); return 0; }
static inline bool ae_as_bool(ae_val v) { if (v.tag == AE_BOOL) return v.u.b; ae_type_panic("condition must be Bool", v); return 0; }
static inline ae_dec ae_as_dec(ae_val v) {
    if (v.tag == AE_DEC) return ((ae_decbox*)v.u.o)->d;
    if (v.tag == AE_INT) return ae_dec_int(v.u.i);
    ae_type_panic("expected dec128", v); return ae_dec_from_i64(0);
}
/* unboxing that consumes the boxed reference */
static inline int64_t ae_take_int(ae_val v) { int64_t r = ae_as_int(v); return r; }
static inline double ae_take_float(ae_val v) { double r = ae_as_float(v); return r; }
static inline bool ae_take_bool(ae_val v) { bool r = ae_as_bool(v); return r; }
static inline ae_dec ae_take_dec(ae_val v) { ae_dec r = ae_as_dec(v); ae_drop(v); return r; }

/* ------------------------------------------------------------------ strings */
static ae_strobj* ae_str_alloc(int64_t n) {
    ae_strobj* s = (ae_strobj*)ae_new_obj(sizeof(ae_strobj) + n + 1, AE_STR);
    s->len = n; s->cps = -1; s->hash = 0; s->data[n] = 0; return s;
}
static ae_val ae_strv_n(const char* p, int64_t n) { ae_strobj* s = ae_str_alloc(n); memcpy(s->data, p, n); return ae_obj_val(s, AE_STR); }
static ae_val ae_strv(const char* p) { return ae_strv_n(p ? p : "", p ? (int64_t)strlen(p) : 0); }
static ae_val ae_str_lit(const char* p, int64_t n) {          /* immortal literal */
    ae_val v = ae_strv_n(p, n); v.u.o->flags |= AE_IMMORTAL; AE_LIVE_ADD(-1); return v;
}
static inline ae_strobj* AS_STR(ae_val v) { return (ae_strobj*)v.u.o; }
static inline const char* ae_sdata(ae_val v) { if (v.tag != AE_STR) ae_type_panic("expected Str", v); return AS_STR(v)->data; }
static inline int64_t ae_slen(ae_val v) { if (v.tag != AE_STR) ae_type_panic("expected Str", v); return AS_STR(v)->len; }
static ae_str ae_cstr(ae_val v) { return v.tag == AE_STR ? AS_STR(v)->data : NULL; }
static int64_t ae_utf8_count(const char* p, int64_t n) { int64_t c = 0; for (int64_t i = 0; i < n; i++) if (((unsigned char)p[i] & 0xC0) != 0x80) c++; return c; }
static int64_t ae_str_cps(ae_val v) { ae_strobj* s = AS_STR(v); if (s->cps < 0) s->cps = ae_utf8_count(s->data, s->len); return s->cps; }
/* byte offset of code point i */
static int64_t ae_cp_offset(const char* p, int64_t n, int64_t cp) {
    int64_t c = 0; for (int64_t i = 0; i < n; i++) { if (((unsigned char)p[i] & 0xC0) != 0x80) { if (c == cp) return i; c++; } } return n;
}
static int ae_cp_len(unsigned char b) { return b < 0x80 ? 1 : b < 0xE0 ? 2 : b < 0xF0 ? 3 : 4; }

/* growable byte buffer */
typedef struct { char* p; int64_t n, cap; } ae_buf;
/* tensors (aether_tensor.h): the generic operations below dispatch to these */
static void ae_tensor_free(ae_obj* o);
static const char* ae_tensor_type_name(ae_val v);
static int ae_tensor_equals(ae_val a, ae_val b);
static void ae_tensor_repr_into(ae_buf* b, ae_val v);
static ae_val ae_tensor_binop(int op, ae_val a, ae_val b);
static ae_val ae_tensor_neg(ae_val v);
static int64_t ae_tensor_len(ae_val v);
static ae_val ae_tensor_index(ae_val v, ae_val k);
static ae_val ae_tensor_index_n(ae_val v, int n, ae_val* ks);
static void ae_tensor_set(ae_val v, const int64_t* idx, int n, ae_val x);
static ae_val ae_tensor_iter_item(ae_val v, int64_t i);
static int64_t ae_tensor_iter_len(ae_val v);
static ae_val ae_tensor_copy_any(ae_val v);
/* Python objects (aether_py.h) */
static void ae_pyobj_release(ae_obj* o);
static const char* ae_py_type_name(ae_val v);
static void ae_py_repr_into(ae_buf* b, ae_val v);
static ae_val ae_py_call_value(ae_val f, int argc, ae_val* argv);
static ae_val ae_py_binop(const char* op, ae_val a, ae_val b);
static bool ae_py_truth(ae_val v);
/* sockets (aether_net.h) */
static void ae_sock_free(ae_obj* o);
static void ae_sock_repr_into(ae_buf* b, ae_val v);
static const char* ae_sock_type_name(ae_val v);
static void ae_buf_put(ae_buf* b, const char* s, int64_t n) {
    if (b->n + n + 1 > b->cap) { int64_t c = b->cap ? b->cap : 64; while (c < b->n + n + 1) c *= 2; b->p = (char*)realloc(b->p, c); b->cap = c; }
    memcpy(b->p + b->n, s, n); b->n += n; b->p[b->n] = 0;
}
static void ae_buf_puts(ae_buf* b, const char* s) { ae_buf_put(b, s, (int64_t)strlen(s)); }
static ae_val ae_buf_take(ae_buf* b) { ae_val v = ae_strv_n(b->p ? b->p : "", b->n); free(b->p); b->p = NULL; b->n = b->cap = 0; return v; }

static ae_val ae_str_concat(ae_val a, ae_val b) {
    int64_t la = ae_slen(a), lb = ae_slen(b);
    ae_strobj* s = ae_str_alloc(la + lb); memcpy(s->data, AS_STR(a)->data, la); memcpy(s->data + la, AS_STR(b)->data, lb);
    return ae_obj_val(s, AE_STR);
}
static uint64_t ae_hash_bytes(const char* p, int64_t n) { uint64_t h = 1469598103934665603ULL; for (int64_t i = 0; i < n; i++) { h ^= (unsigned char)p[i]; h *= 1099511628211ULL; } return h ? h : 1; }

/* ------------------------------------------------------------------ lists */
static inline ae_listobj* AS_LIST(ae_val v) { return (ae_listobj*)v.u.o; }
static ae_val ae_list_newv(int64_t cap) {
    ae_listobj* l = (ae_listobj*)ae_new_obj(sizeof *l, AE_LIST); l->len = 0; l->cap = cap < 4 ? 4 : cap;
    l->items = (ae_val*)malloc(sizeof(ae_val) * l->cap); return ae_obj_val(l, AE_LIST);
}
static void ae_list_reserve(ae_listobj* l, int64_t n) {
    if (n > l->cap) { int64_t c = l->cap * 2; if (c < n) c = n; l->items = (ae_val*)realloc(l->items, sizeof(ae_val) * c); l->cap = c; }
}
static void ae_list_append(ae_val lst, ae_val owned) { ae_listobj* l = AS_LIST(lst); ae_list_reserve(l, l->len + 1); l->items[l->len++] = owned; }
static inline ae_listobj* ae_list_of(ae_val v) { if (v.tag != AE_LIST) ae_type_panic("expected List", v); return AS_LIST(v); }
/* copy-on-write: make *slot uniquely owned before mutating it */
static ae_val ae_list_shallow_copy(ae_val v) {
    ae_listobj* l = ae_list_of(v); ae_val c = ae_list_newv(l->len);
    for (int64_t i = 0; i < l->len; i++) AS_LIST(c)->items[i] = ae_dup(l->items[i]);
    AS_LIST(c)->len = l->len; return c;
}
static ae_val ae_tuple_newv(int64_t n) {
    ae_tupleobj* t = (ae_tupleobj*)ae_new_obj(sizeof *t + sizeof(ae_val) * n, AE_TUPLE); t->n = n;
    for (int64_t i = 0; i < n; i++) t->items[i] = AE_NULLV;
    return ae_obj_val(t, AE_TUPLE);
}
static inline ae_tupleobj* AS_TUPLE(ae_val v) { return (ae_tupleobj*)v.u.o; }
static ae_val ae_tuple2(ae_val a, ae_val b) { ae_val t = ae_tuple_newv(2); AS_TUPLE(t)->items[0] = a; AS_TUPLE(t)->items[1] = b; return t; }

/* ------------------------------------------------------------------ structs, enums, results, cells, closures */
static ae_val ae_struct_newv(const ae_type* t) {
    ae_structobj* s = (ae_structobj*)ae_new_obj(sizeof *s + sizeof(ae_val) * t->nfields, AE_STRUCT); s->t = t;
    for (int i = 0; i < t->nfields; i++) s->f[i] = AE_NULLV;
    return ae_obj_val(s, AE_STRUCT);
}
static inline ae_structobj* AS_STRUCT(ae_val v) { return (ae_structobj*)v.u.o; }
static ae_val ae_struct_shallow_copy(ae_val v) {
    ae_structobj* s = AS_STRUCT(v); ae_val c = ae_struct_newv(s->t);
    for (int i = 0; i < s->t->nfields; i++) AS_STRUCT(c)->f[i] = ae_dup(s->f[i]);
    return c;
}
/* Perceus reuse: constructing a `t` while consuming a dead local that holds a uniquely owned `t`
   overwrites that object in place instead of freeing it and allocating (the caller fills the fields) */
static ae_val ae_struct_reuse(ae_val tok, const ae_type* t) {
    /* incremental builds give each unit its own copy of a type descriptor: compare names (unique per program) */
    if (tok.tag == AE_STRUCT && (AS_STRUCT(tok)->t == t || !strcmp(AS_STRUCT(tok)->t->name, t->name))
            && AS_STRUCT(tok)->t->nfields == t->nfields && !(tok.u.o->flags & AE_IMMORTAL)
            && __atomic_load_n(&tok.u.o->rc, __ATOMIC_ACQUIRE) == 1) {
        ae_structobj* s = AS_STRUCT(tok);
        for (int i = 0; i < t->nfields; i++) { ae_drop(s->f[i]); s->f[i] = AE_NULLV; }
        ae_rc_count(AE_RC_REUSES);
        return tok;
    }
    ae_drop(tok);
    return ae_struct_newv(t);
}
static ae_val ae_result(bool ok, ae_val owned) { ae_resultobj* r = (ae_resultobj*)ae_new_obj(sizeof *r, AE_RESULT); r->ok = ok; r->v = owned; return ae_obj_val(r, AE_RESULT); }
static inline ae_resultobj* AS_RESULT(ae_val v) { return (ae_resultobj*)v.u.o; }
static ae_val ae_cell(ae_val owned) { ae_cellobj* c = (ae_cellobj*)ae_new_obj(sizeof *c, AE_CELL); c->v = owned; return ae_obj_val(c, AE_CELL); }
static inline ae_val* ae_cell_slot(ae_val c) { return &((ae_cellobj*)c.u.o)->v; }
static ae_val ae_closure_new(ae_val (*fn)(ae_closure*, int, ae_val*), const char* name, int nfree) {
    ae_closure* c = (ae_closure*)ae_new_obj(sizeof *c + sizeof(ae_val) * nfree, AE_CLOSURE);
    c->fn = fn; c->name = name; c->nfree = nfree; for (int i = 0; i < nfree; i++) c->free[i] = AE_NULLV;
    return ae_obj_val(c, AE_CLOSURE);
}
static ae_val ae_rangev(int64_t a, int64_t b, int64_t s) {
    if (s == 0) ae_panic("range() step cannot be zero");
    ae_rangeobj* r = (ae_rangeobj*)ae_new_obj(sizeof *r, AE_RANGE); r->start = a; r->stop = b; r->step = s; return ae_obj_val(r, AE_RANGE);
}
static inline ae_rangeobj* AS_RANGE(ae_val v) { return (ae_rangeobj*)v.u.o; }
static int64_t ae_range_len(ae_rangeobj* r) {
    if (r->step > 0) return r->stop > r->start ? (r->stop - r->start + r->step - 1) / r->step : 0;
    return r->start > r->stop ? (r->start - r->stop - r->step - 1) / (-r->step) : 0;
}
static const ae_type AE_ERROR_TYPE = {"Error", 1, (const char* const[]){"message"}, NULL, 0};
static ae_val ae_error(ae_val msg) { ae_val e = ae_struct_newv(&AE_ERROR_TYPE); AS_STRUCT(e)->f[0] = msg; return e; }

/* calling any function value with boxed arguments (owned) */
static ae_val ae_call(ae_val f, int argc, ae_val* argv) {
    if (f.tag == AE_PYOBJ) {                       /* a Python callable: arguments are owned, like a closure's */
        ae_val r = ae_py_call_value(f, argc, argv);
        for (int i = 0; i < argc; i++) ae_drop(argv[i]);
        return r;
    }
    if (f.tag != AE_CLOSURE) ae_type_panic("value is not callable", f);
    ae_closure* c = (ae_closure*)f.u.o;
    return c->fn(c, argc, argv);
}

/* ------------------------------------------------------------------ maps (insertion ordered) */
static uint64_t ae_hash(ae_val v);
static bool ae_eq(ae_val a, ae_val b);
static inline ae_mapobj* AS_MAP(ae_val v) { return (ae_mapobj*)v.u.o; }
static ae_val ae_map_newv(void) {
    ae_mapobj* m = (ae_mapobj*)ae_new_obj(sizeof *m, AE_MAP);
    m->count = m->nent = 0; m->capent = 8; m->ent = (ae_mapent*)malloc(sizeof(ae_mapent) * 8);
    m->idxcap = 16; m->idx = (int64_t*)malloc(sizeof(int64_t) * 16); for (int i = 0; i < 16; i++) m->idx[i] = -1;
    return ae_obj_val(m, AE_MAP);
}
static void ae_map_reindex(ae_mapobj* m, int64_t cap) {
    /* compact live entries, rebuild the index */
    int64_t o = 0;
    for (int64_t i = 0; i < m->nent; i++) if (m->ent[i].live) m->ent[o++] = m->ent[i];
    m->nent = o;
    free(m->idx); m->idxcap = cap; m->idx = (int64_t*)malloc(sizeof(int64_t) * cap);
    for (int64_t i = 0; i < cap; i++) m->idx[i] = -1;
    for (int64_t i = 0; i < m->nent; i++) {
        uint64_t p = m->ent[i].hash & (cap - 1);
        while (m->idx[p] != -1) p = (p + 1) & (cap - 1);
        m->idx[p] = i;
    }
}
static int64_t ae_map_find(ae_mapobj* m, ae_val k, uint64_t h) {
    uint64_t p = h & (m->idxcap - 1);
    for (;;) {
        int64_t e = m->idx[p];
        if (e == -1) return -1;
        if (e >= 0 && m->ent[e].live && m->ent[e].hash == h && ae_eq(m->ent[e].k, k)) return e;
        p = (p + 1) & (m->idxcap - 1);
    }
}
static ae_val* ae_map_lookup(ae_val mv, ae_val k) {
    ae_mapobj* m = AS_MAP(mv); int64_t e = ae_map_find(m, k, ae_hash(k)); return e < 0 ? NULL : &m->ent[e].v;
}
/* takes ownership of k and v */
static void ae_map_put(ae_val mv, ae_val k, ae_val v) {
    ae_mapobj* m = AS_MAP(mv); uint64_t h = ae_hash(k); int64_t e = ae_map_find(m, k, h);
    if (e >= 0) { ae_drop(m->ent[e].v); m->ent[e].v = v; ae_drop(k); return; }
    if (m->nent + 1 > m->capent) { m->capent *= 2; m->ent = (ae_mapent*)realloc(m->ent, sizeof(ae_mapent) * m->capent); }
    if ((m->nent + 1) * 2 > m->idxcap) {
        int64_t cap = m->idxcap; while ((m->count + 1) * 2 > cap / 2 * 2 && cap < (m->count + 1) * 4) cap *= 2;
        if (cap < 16) cap = 16;
        ae_map_reindex(m, cap);
        if (m->nent + 1 > m->capent) { m->capent = m->nent + 8; m->ent = (ae_mapent*)realloc(m->ent, sizeof(ae_mapent) * m->capent); }
    }
    int64_t i = m->nent++; m->ent[i].k = k; m->ent[i].v = v; m->ent[i].hash = h; m->ent[i].live = 1; m->count++;
    uint64_t p = h & (m->idxcap - 1); while (m->idx[p] != -1) p = (p + 1) & (m->idxcap - 1); m->idx[p] = i;
}
static int ae_map_del(ae_val mv, ae_val k, ae_val* out) {
    ae_mapobj* m = AS_MAP(mv); uint64_t h = ae_hash(k); int64_t e = ae_map_find(m, k, h);
    if (e < 0) return 0;
    m->ent[e].live = 0; m->count--; ae_drop(m->ent[e].k);
    if (out) *out = m->ent[e].v; else ae_drop(m->ent[e].v);
    ae_map_reindex(m, m->idxcap);
    return 1;
}
static ae_val ae_map_shallow_copy(ae_val mv) {
    ae_mapobj* m = AS_MAP(mv); ae_val c = ae_map_newv();
    for (int64_t i = 0; i < m->nent; i++) if (m->ent[i].live) ae_map_put(c, ae_dup(m->ent[i].k), ae_dup(m->ent[i].v));
    return c;
}

/* ------------------------------------------------------------------ freeing */
static void ae_free_obj(ae_obj* o) {
    ae_rc_count(AE_RC_FREES);
    switch (o->kind) {
    case AE_STR: case AE_DEC: case AE_RANGE: case AE_CBLOB: break;
    case AE_TENSOR: ae_tensor_free(o); break;
    case AE_PYOBJ: ae_pyobj_release(o); break;
    case AE_SOCK: ae_sock_free(o); break;
    case AE_LIST: { ae_listobj* l = (ae_listobj*)o; for (int64_t i = 0; i < l->len; i++) ae_drop(l->items[i]); free(l->items); break; }
    case AE_TUPLE: { ae_tupleobj* t = (ae_tupleobj*)o; for (int64_t i = 0; i < t->n; i++) ae_drop(t->items[i]); break; }
    case AE_MAP: { ae_mapobj* m = (ae_mapobj*)o; for (int64_t i = 0; i < m->nent; i++) if (m->ent[i].live) { ae_drop(m->ent[i].k); ae_drop(m->ent[i].v); } free(m->ent); free(m->idx); break; }
    case AE_STRUCT: { ae_structobj* s = (ae_structobj*)o; for (int i = 0; i < s->t->nfields; i++) ae_drop(s->f[i]); break; }
    case AE_RESULT: ae_drop(((ae_resultobj*)o)->v); break;
    case AE_CELL: ae_drop(((ae_cellobj*)o)->v); break;
    case AE_CLOSURE: { ae_closure* c = (ae_closure*)o; for (int i = 0; i < c->nfree; i++) ae_drop(c->free[i]); break; }
    case AE_CHAN: { ae_chan* c = ((ae_chanobj*)o)->ch; ae_val x; while (ae_chan_try_take(c, &x)) ae_drop(x); free(c->buf); free(c); break; }
    case AE_TASK: { ae_taskobj* t = (ae_taskobj*)o;
        if (t->h.flags & 2) {
#ifdef _WIN32
            CloseHandle(t->th);
#else
            pthread_detach(t->th);
#endif
        }
        ae_drop(t->result); break; }
    default: break;
    }
    if (o->flags & AE_IMMORTAL) return;
    AE_LIVE_ADD(-1);
    free(o);
}

/* ------------------------------------------------------------------ type names, equality, hashing, ordering */
static const char* ae_tag_name(ae_val v) {
    switch (v.tag) {
    case AE_NULL: return "Null"; case AE_BOOL: return "Bool"; case AE_INT: return "Int"; case AE_FLOAT: return "Float";
    case AE_DEC: return "dec128"; case AE_STR: return "Str"; case AE_LIST: return "List"; case AE_MAP: return "Map";
    case AE_TUPLE: return "Tuple"; case AE_STRUCT: return AS_STRUCT(v)->t->name; case AE_RESULT: return "Result";
    case AE_CLOSURE: return "Fn"; case AE_RANGE: return "Range"; case AE_CHAN: return "Chan"; case AE_TASK: return "Task";
    case AE_PTR: return "Ptr"; case AE_CBLOB: return ((ae_cblobobj*)v.u.o)->tname;
    case AE_TENSOR: return ae_tensor_type_name(v); case AE_PYOBJ: return ae_py_type_name(v);
    case AE_SOCK: return ae_sock_type_name(v); default: return "Value";
    }
}
static ae_val ae_type_of(ae_val v) { return ae_strv(ae_tag_name(v)); }

static bool ae_eq(ae_val a, ae_val b) {
    if (a.tag == AE_TENSOR || b.tag == AE_TENSOR) return ae_tensor_equals(a, b);
    if (a.tag == AE_PYOBJ || b.tag == AE_PYOBJ) return ae_py_truth(ae_py_binop("==", a, b));
    if (a.tag == AE_BOOL || b.tag == AE_BOOL) return a.tag == b.tag && a.u.b == b.u.b;
    if ((a.tag == AE_INT || a.tag == AE_FLOAT) && (b.tag == AE_INT || b.tag == AE_FLOAT)) {
        if (a.tag == AE_INT && b.tag == AE_INT) return a.u.i == b.u.i;
        return ae_as_float(a) == ae_as_float(b);
    }
    if (a.tag == AE_DEC || b.tag == AE_DEC) {
        if (!((a.tag == AE_DEC || a.tag == AE_INT) && (b.tag == AE_DEC || b.tag == AE_INT))) return false;
        return ae_dec_cmp(ae_as_dec(a), ae_as_dec(b)) == 0;
    }
    if (a.tag != b.tag) return false;
    switch (a.tag) {
    case AE_NULL: return true;
    case AE_STR: return AS_STR(a)->len == AS_STR(b)->len && memcmp(AS_STR(a)->data, AS_STR(b)->data, AS_STR(a)->len) == 0;
    case AE_LIST: { ae_listobj *x = AS_LIST(a), *y = AS_LIST(b); if (x->len != y->len) return false;
        for (int64_t i = 0; i < x->len; i++) if (!ae_eq(x->items[i], y->items[i])) return false; return true; }
    case AE_TUPLE: { ae_tupleobj *x = AS_TUPLE(a), *y = AS_TUPLE(b); if (x->n != y->n) return false;
        for (int64_t i = 0; i < x->n; i++) if (!ae_eq(x->items[i], y->items[i])) return false; return true; }
    case AE_MAP: { ae_mapobj *x = AS_MAP(a), *y = AS_MAP(b); if (x->count != y->count) return false;
        for (int64_t i = 0; i < x->nent; i++) if (x->ent[i].live) { ae_val* o = ae_map_lookup(b, x->ent[i].k); if (!o || !ae_eq(*o, x->ent[i].v)) return false; }
        return true; }
    case AE_STRUCT: { ae_structobj *x = AS_STRUCT(a), *y = AS_STRUCT(b); if (x->t != y->t && strcmp(x->t->name, y->t->name)) return false;
        for (int i = 0; i < x->t->nfields; i++) if (!ae_eq(x->f[i], y->f[i])) return false; return true; }
    case AE_RESULT: return AS_RESULT(a)->ok == AS_RESULT(b)->ok && ae_eq(AS_RESULT(a)->v, AS_RESULT(b)->v);
    case AE_RANGE: return AS_RANGE(a)->start == AS_RANGE(b)->start && AS_RANGE(a)->stop == AS_RANGE(b)->stop && AS_RANGE(a)->step == AS_RANGE(b)->step;
    case AE_PTR: return a.u.p == b.u.p;
    default: return a.u.o == b.u.o;
    }
}
static uint64_t ae_mix(uint64_t h) { h ^= h >> 33; h *= 0xff51afd7ed558ccdULL; h ^= h >> 33; h *= 0xc4ceb9fe1a85ec53ULL; h ^= h >> 33; return h ? h : 1; }
static uint64_t ae_hash(ae_val v) {
    switch (v.tag) {
    case AE_NULL: return 7;
    case AE_BOOL: return ae_mix((uint64_t)v.u.b + 1);          /* true != 1 as a key in the AVM */
    case AE_INT: return ae_mix((uint64_t)v.u.i);
    case AE_FLOAT: { double f = v.u.f; if (f == (double)(int64_t)f) return ae_mix((uint64_t)(int64_t)f); uint64_t b; memcpy(&b, &f, 8); return ae_mix(b); }
    case AE_DEC: { ae_dec d = ((ae_decbox*)v.u.o)->d; return ae_mix(d.lo ^ (d.hi * 31)); }
    case AE_STR: { ae_strobj* s = AS_STR(v); if (!s->hash) s->hash = ae_hash_bytes(s->data, s->len); return s->hash; }
    case AE_TUPLE: { uint64_t h = 1234; for (int64_t i = 0; i < AS_TUPLE(v)->n; i++) h = ae_mix(h * 31 + ae_hash(AS_TUPLE(v)->items[i])); return h; }
    case AE_STRUCT: { uint64_t h = ae_hash_bytes(AS_STRUCT(v)->t->name, strlen(AS_STRUCT(v)->t->name));
        for (int i = 0; i < AS_STRUCT(v)->t->nfields; i++) h = ae_mix(h * 31 + ae_hash(AS_STRUCT(v)->f[i])); return h; }
    case AE_LIST: ae_panic("List is not hashable (cannot be used as a Map key)"); return 0;
    case AE_MAP: ae_panic("Map is not hashable (cannot be used as a Map key)"); return 0;
    default: return ae_mix((uint64_t)(uintptr_t)v.u.p);
    }
}
static void ae_bad_op(const char* op, ae_val a, ae_val b) {
    char m[256]; snprintf(m, sizeof m, "unsupported operand types for '%s': %s and %s", op, ae_tag_name(a), ae_tag_name(b));
    ae_panic(ae_strn(m, strlen(m)));
}
/* ordering for <, sort(): numbers, Str, tuples and lists (lexicographic) */
static int ae_cmp(ae_val a, ae_val b, const char* op) {
    int an = a.tag == AE_INT || a.tag == AE_FLOAT || a.tag == AE_DEC || a.tag == AE_BOOL;
    int bn = b.tag == AE_INT || b.tag == AE_FLOAT || b.tag == AE_DEC || b.tag == AE_BOOL;
    if (an && bn) {
        if (a.tag == AE_DEC || b.tag == AE_DEC) {
            if (a.tag == AE_FLOAT || b.tag == AE_FLOAT) ae_panic("cannot mix dec128 and Float in a comparison");
            return ae_dec_cmp(ae_as_dec(a), ae_as_dec(b));
        }
        if (a.tag == AE_FLOAT || b.tag == AE_FLOAT) { double x = ae_as_float(a), y = ae_as_float(b); return x < y ? -1 : x > y ? 1 : 0; }
        int64_t x = ae_as_int(a), y = ae_as_int(b); return x < y ? -1 : x > y ? 1 : 0;
    }
    if (a.tag == AE_STR && b.tag == AE_STR) {
        int64_t la = AS_STR(a)->len, lb = AS_STR(b)->len; int c = memcmp(AS_STR(a)->data, AS_STR(b)->data, la < lb ? la : lb);
        return c ? (c < 0 ? -1 : 1) : (la < lb ? -1 : la > lb ? 1 : 0);
    }
    if (a.tag == AE_TUPLE && b.tag == AE_TUPLE) {
        ae_tupleobj *x = AS_TUPLE(a), *y = AS_TUPLE(b); int64_t n = x->n < y->n ? x->n : y->n;
        for (int64_t i = 0; i < n; i++) { int c = ae_cmp(x->items[i], y->items[i], op); if (c) return c; }
        return x->n < y->n ? -1 : x->n > y->n ? 1 : 0;
    }
    if (a.tag == AE_LIST && b.tag == AE_LIST) {
        ae_listobj *x = AS_LIST(a), *y = AS_LIST(b); int64_t n = x->len < y->len ? x->len : y->len;
        for (int64_t i = 0; i < n; i++) { int c = ae_cmp(x->items[i], y->items[i], op); if (c) return c; }
        return x->len < y->len ? -1 : x->len > y->len ? 1 : 0;
    }
    if (a.tag == AE_PYOBJ || b.tag == AE_PYOBJ) {
        return ae_py_truth(ae_py_binop("<", a, b)) ? -1 : ae_py_truth(ae_py_binop("<", b, a)) ? 1 : 0;
    }
    ae_bad_op(op, a, b); return 0;
}

/* ------------------------------------------------------------------ printing (aether/values.py repr_value) */
static void ae_repr_into(ae_buf* b, ae_val v, int depth, int top);
static void ae_repr_float(ae_buf* b, double f) { ae_buf_puts(b, ae_f64_str(f)); }
static void ae_repr_str(ae_buf* b, ae_val s) {
    ae_buf_put(b, "\"", 1);
    const char* p = AS_STR(s)->data; int64_t n = AS_STR(s)->len;
    for (int64_t i = 0; i < n; i++) {
        if (p[i] == '\\') ae_buf_put(b, "\\\\", 2);
        else if (p[i] == '"') ae_buf_put(b, "\\\"", 2);
        else if (p[i] == '\n') ae_buf_put(b, "\\n", 2);
        else ae_buf_put(b, p + i, 1);
    }
    ae_buf_put(b, "\"", 1);
}
static void ae_repr_into(ae_buf* b, ae_val v, int depth, int top) {
    char tmp[64];
    if (depth > 50) { ae_buf_puts(b, "..."); return; }
    switch (v.tag) {
    case AE_TENSOR: ae_tensor_repr_into(b, v); return;
    case AE_PYOBJ: ae_py_repr_into(b, v); return;
    case AE_SOCK: ae_sock_repr_into(b, v); return;
    case AE_NULL: ae_buf_puts(b, "null"); return;
    case AE_BOOL: ae_buf_puts(b, v.u.b ? "true" : "false"); return;
    case AE_INT: snprintf(tmp, sizeof tmp, "%lld", (long long)v.u.i); ae_buf_puts(b, tmp); return;
    case AE_FLOAT: ae_repr_float(b, v.u.f); return;
    case AE_DEC: ae_buf_puts(b, ae_dec_str(((ae_decbox*)v.u.o)->d)); return;
    case AE_STR: if (top) ae_buf_put(b, AS_STR(v)->data, AS_STR(v)->len); else ae_repr_str(b, v); return;
    case AE_LIST: { ae_listobj* l = AS_LIST(v); ae_buf_puts(b, "[");
        for (int64_t i = 0; i < l->len; i++) { if (i) ae_buf_puts(b, ", "); ae_repr_into(b, l->items[i], depth + 1, 0); }
        ae_buf_puts(b, "]"); return; }
    case AE_TUPLE: { ae_tupleobj* t = AS_TUPLE(v); ae_buf_puts(b, "(");
        for (int64_t i = 0; i < t->n; i++) { if (i) ae_buf_puts(b, ", "); ae_repr_into(b, t->items[i], depth + 1, 0); }
        ae_buf_puts(b, t->n == 1 ? ",)" : ")"); return; }
    case AE_MAP: { ae_mapobj* m = AS_MAP(v); int first = 1; ae_buf_puts(b, "{");
        for (int64_t i = 0; i < m->nent; i++) if (m->ent[i].live) {
            if (!first) ae_buf_puts(b, ", "); first = 0;
            ae_repr_into(b, m->ent[i].k, depth + 1, 0); ae_buf_puts(b, ": "); ae_repr_into(b, m->ent[i].v, depth + 1, 0);
        }
        ae_buf_puts(b, "}"); return; }
    case AE_STRUCT: { ae_structobj* s = AS_STRUCT(v); const ae_type* t = s->t;
        ae_buf_puts(b, t->name);
        if (!t->nfields) return;
        ae_buf_puts(b, "(");
        for (int i = 0; i < t->nfields; i++) {
            if (i) ae_buf_puts(b, ", ");
            if (!t->positional) { ae_buf_puts(b, t->fields[i]); ae_buf_puts(b, "="); }
            ae_repr_into(b, s->f[i], depth + 1, 0);
        }
        ae_buf_puts(b, ")"); return; }
    case AE_RESULT: ae_buf_puts(b, AS_RESULT(v)->ok ? "Ok(" : "Err("); ae_repr_into(b, AS_RESULT(v)->v, depth + 1, 0); ae_buf_puts(b, ")"); return;
    case AE_RANGE: snprintf(tmp, sizeof tmp, "%lld .. %lld", (long long)AS_RANGE(v)->start, (long long)AS_RANGE(v)->stop); ae_buf_puts(b, tmp); return;
    case AE_CLOSURE: ae_buf_puts(b, "<fn "); ae_buf_puts(b, ((ae_closure*)v.u.o)->name); ae_buf_puts(b, ">"); return;
    case AE_PTR:
        if (v.aux & 1u) {                          /* a device pointer from ptr(addr): the AVM's form */
            static const char* const el[] = {"u8", "u16", "u32", "u64", "i8", "i16", "i32", "i64"};
            snprintf(tmp, sizeof tmp, "Ptr[%s, addr=0x%llX]", el[(v.aux >> 8) & 7], (unsigned long long)v.u.i);
        } else snprintf(tmp, sizeof tmp, "Ptr[addr=0x%llX]", (unsigned long long)(uintptr_t)v.u.p);
        ae_buf_puts(b, tmp); return;
    case AE_CHAN: ae_buf_puts(b, "<chan>"); return;
    case AE_CBLOB: ae_buf_puts(b, "<C "); ae_buf_puts(b, ((ae_cblobobj*)v.u.o)->tname); ae_buf_puts(b, ">"); return;
    case AE_TASK: ae_buf_puts(b, "<task>"); return;
    default: ae_buf_puts(b, "<value>"); return;
    }
}
/* str(x): strings unquoted at top level */
static ae_val ae_to_strv(ae_val v) {
    if (v.tag == AE_STR) return ae_dup(v);
    ae_buf b = {0}; ae_repr_into(&b, v, 0, 1); return ae_buf_take(&b);
}
static ae_val ae_reprv(ae_val v) { ae_buf b = {0}; ae_repr_into(&b, v, 0, 0); return ae_buf_take(&b); }
static ae_val ae_i64_strv(int64_t i) { char t[32]; snprintf(t, sizeof t, "%lld", (long long)i); return ae_strv(t); }
static ae_val ae_f64_strv(double f) { return ae_strv(ae_f64_str(f)); }
static ae_val ae_dec_strv(ae_dec d) { return ae_strv(ae_dec_str(d)); }
static ae_val ae_bool_strv(bool b) { return ae_strv(b ? "true" : "false"); }

/* print(a, b, ...) */
static ae_mutex ae_print_lock;
static void ae_print_vals(int n, ae_val* vals, ae_val sep, ae_val end) {
    ae_buf b = {0};
    for (int i = 0; i < n; i++) {
        if (i) ae_buf_put(&b, AS_STR(sep)->data, AS_STR(sep)->len);
        ae_repr_into(&b, vals[i], 0, 1);
    }
    ae_buf_put(&b, AS_STR(end)->data, AS_STR(end)->len);
    ae_lock(&ae_print_lock);
    fwrite(b.p, 1, b.n, stdout);
    ae_out_dirty = 1;
    ae_unlock(&ae_print_lock);
    free(b.p);
    for (int i = 0; i < n; i++) ae_drop(vals[i]);
}

/* ------------------------------------------------------------------ dynamic arithmetic (aether/builtins.py binary) */
static int ae_numkind(ae_val v) { return v.tag == AE_INT ? 1 : v.tag == AE_FLOAT ? 2 : v.tag == AE_DEC ? 3 : 0; }
static void ae_mix_check(ae_val a, ae_val b, const char* op) {
    if ((a.tag == AE_DEC && b.tag == AE_FLOAT) || (a.tag == AE_FLOAT && b.tag == AE_DEC)) {
        char m[256]; snprintf(m, sizeof m, "cannot mix dec128 and Float in '%s' (exact decimal arithmetic never silently uses IEEE-754); convert explicitly with dec(x) or x.to_float()", op);
        ae_panic(ae_strn(m, strlen(m)));
    }
}
static int64_t ae_ipow2(int64_t base, int64_t e) { return ae_ipow(base, e); }
static ae_val ae_list_concat(ae_val a, ae_val b);
static ae_val ae_str_repeat(ae_val s, int64_t n);
static ae_val ae_list_repeat(ae_val l, int64_t n);
static ae_val ae_v_binop(int op, ae_val a, ae_val b);   /* op: '+', '-', '*', '/', 'd' (//), '%', 'p' (**) */
static ae_dec ae_dec_mod(ae_dec a, ae_dec b);            /* aether_lib.h */
static ae_val ae_v_binop(int op, ae_val a, ae_val b) {
    int ka = ae_numkind(a), kb = ae_numkind(b);
    const char* ops = op == '+' ? "+" : op == '-' ? "-" : op == '*' ? "*" : op == '/' ? "/" : op == 'd' ? "//" : op == '%' ? "%" : "**";
    if (ka && kb) {
        ae_mix_check(a, b, ops);
        if (ka == 3 || kb == 3) {
            ae_dec x = ae_as_dec(a), y = ae_as_dec(b);
            switch (op) {
            case '+': return ae_decv(ae_dec_add(x, y)); case '-': return ae_decv(ae_dec_sub(x, y));
            case '*': return ae_decv(ae_dec_mul(x, y)); case '/': return ae_decv(ae_dec_div(x, y));
            case '%': return ae_decv(ae_dec_mod(x, y));
            case 'd': { ae_dec q = ae_dec_div(x, y); ae_dec w = ae_dec_round(q, 4); (void)w;
                        /* floor of the quotient to whole units, matching Dec.from_int((x / y).units // 10_000) */
                        int neg = ae_dec_neg_p(q); ae_dec m = neg ? ae_dec_negate_raw(q) : q; uint32_t L[4]; ae_u128_limbs(m, L);
                        uint32_t r = ae_limbs_divsmall(L, 4, 10000); ae_dec whole; whole.lo = (uint64_t)L[0] | ((uint64_t)L[1] << 32); whole.hi = (uint64_t)L[2] | ((uint64_t)L[3] << 32);
                        uint32_t W[5] = {(uint32_t)whole.lo, (uint32_t)(whole.lo >> 32), (uint32_t)whole.hi, (uint32_t)(whole.hi >> 32), 0};
                        if (neg && r) ae_limbs_addsmall(W, 5, 1);
                        uint64_t c = 0; for (int i = 0; i < 5; i++) { uint64_t t = (uint64_t)W[i] * 10000 + c; W[i] = (uint32_t)t; c = t >> 32; }
                        return ae_decv(ae_dec_from_mag(W, 5, neg)); }
            case 'p': { if (b.tag != AE_INT || b.u.i < 0) ae_panic("dec128 ** needs a non-negative Int exponent");
                        ae_dec r = ae_dec_int(1); for (int64_t i = 0; i < b.u.i; i++) r = ae_dec_mul(r, x); return ae_decv(r); }
            default: ae_bad_op(ops, a, b);
            }
        }
        if (ka == 2 || kb == 2 || op == '/') {
            double x = ae_as_float(a), y = ae_as_float(b);
            switch (op) {
            case '+': return ae_float(x + y); case '-': return ae_float(x - y); case '*': return ae_float(x * y);
            case '/': if (y == 0.0) ae_panic("division by zero"); return ae_float(x / y);
            case 'd': if (y == 0.0) ae_panic("division by zero"); return ae_float(floor(x / y));
            case '%': { if (y == 0.0) ae_panic("modulo by zero"); double r = fmod(x, y); if (r != 0 && ((r < 0) != (y < 0))) r += y; return ae_float(r); }
            case 'p': return ae_float(pow(x, y));
            }
        }
        int64_t x = a.u.i, y = b.u.i;
        switch (op) {
        case '+': return ae_int(ae_add(x, y)); case '-': return ae_int(ae_sub(x, y)); case '*': return ae_int(ae_mul(x, y));
        case 'd': return ae_int(ae_floordiv(x, y)); case '%': return ae_int(ae_mod(x, y));
        case 'p': if (y < 0) return ae_float(pow((double)x, (double)y)); return ae_int(ae_ipow2(x, y));
        }
    }
    if (op == '+' && a.tag == AE_STR && b.tag == AE_STR) return ae_str_concat(a, b);
    if (op == '+' && a.tag == AE_LIST && b.tag == AE_LIST) return ae_list_concat(a, b);
    if (op == '*' && a.tag == AE_STR && b.tag == AE_INT) return ae_str_repeat(a, b.u.i);
    if (op == '*' && a.tag == AE_LIST && b.tag == AE_INT) return ae_list_repeat(a, b.u.i);
    if (a.tag == AE_TENSOR || b.tag == AE_TENSOR) return ae_tensor_binop(op, a, b);
    if (a.tag == AE_PYOBJ || b.tag == AE_PYOBJ) return ae_py_binop(ops, a, b);
    ae_bad_op(ops, a, b); return AE_NULLV;
}
static ae_val ae_v_neg(ae_val a) {
    if (a.tag == AE_INT) return ae_int(ae_sub(0, a.u.i));
    if (a.tag == AE_FLOAT) return ae_float(-a.u.f);
    if (a.tag == AE_DEC) return ae_decv(ae_dec_neg(((ae_decbox*)a.u.o)->d));
    if (a.tag == AE_TENSOR) return ae_tensor_neg(a);
    if (a.tag == AE_PYOBJ) return ae_py_binop("neg", a, a);
    ae_type_panic("cannot negate", a); return AE_NULLV;
}
static bool ae_v_cmp(int op, ae_val a, ae_val b) {    /* op: '<' 'l'(<=) '>' 'g'(>=) */
    const char* s = op == '<' ? "<" : op == 'l' ? "<=" : op == '>' ? ">" : ">=";
    if (a.tag == AE_PYOBJ || b.tag == AE_PYOBJ) return ae_py_truth(ae_py_binop(s, a, b));   /* Python's own operator */
    int c = ae_cmp(a, b, s);
    return op == '<' ? c < 0 : op == 'l' ? c <= 0 : op == '>' ? c > 0 : c >= 0;
}
static int64_t ae_v_len(ae_val v) {
    switch (v.tag) {
    case AE_STR: return ae_str_cps(v);
    case AE_LIST: return AS_LIST(v)->len;
    case AE_MAP: return AS_MAP(v)->count;
    case AE_TUPLE: return AS_TUPLE(v)->n;
    case AE_RANGE: return ae_range_len(AS_RANGE(v));
    case AE_TENSOR: return ae_tensor_len(v);
    default: ae_type_panic("len() needs a sized value", v); return 0;
    }
}
static bool ae_v_in(ae_val item, ae_val c) {
    switch (c.tag) {
    case AE_LIST: for (int64_t i = 0; i < AS_LIST(c)->len; i++) if (ae_eq(AS_LIST(c)->items[i], item)) return true; return false;
    case AE_TUPLE: for (int64_t i = 0; i < AS_TUPLE(c)->n; i++) if (ae_eq(AS_TUPLE(c)->items[i], item)) return true; return false;
    case AE_MAP: return ae_map_lookup(c, item) != NULL;
    case AE_STR: if (item.tag != AE_STR) ae_panic("'in' on Str needs a Str");
        return strstr(AS_STR(c)->data, AS_STR(item)->data) != NULL;
    case AE_RANGE: { if (item.tag != AE_INT) return false; ae_rangeobj* r = AS_RANGE(c); int64_t x = item.u.i;
        if (r->step > 0 ? (x < r->start || x >= r->stop) : (x > r->start || x <= r->stop)) return false;
        return (x - r->start) % r->step == 0; }
    default: { char m[128]; snprintf(m, sizeof m, "'in' is not supported on %s", ae_tag_name(c)); ae_panic(ae_strn(m, strlen(m))); return false; }
    }
}

/* ------------------------------------------------------------------ indexing and slicing */
static int64_t ae_norm_index(int64_t i, int64_t n, const char* what) {
    (void)what;
    if (i < 0) i += n;
    if (i < 0 || i >= n) { char m[128]; snprintf(m, sizeof m, "index %lld out of bounds for length %lld", (long long)i, (long long)n); ae_panic(ae_strn(m, strlen(m))); }
    return i;
}
static void ae_slice_bounds(ae_rangeobj* r, int64_t n, int64_t* lo, int64_t* hi) {
    int64_t a = r->start, b = r->stop;
    if (a < 0) a += n;
    if (b < 0) b += n;
    if (!(0 <= a && a <= b && b <= n)) {
        char m[160]; snprintf(m, sizeof m, "slice %lld .. %lld out of bounds for length %lld", (long long)r->start, (long long)r->stop, (long long)n);
        ae_panic(ae_strn(m, strlen(m)));
    }
    *lo = a; *hi = b;
}
static ae_val ae_v_index(ae_val o, ae_val k) {       /* borrowed in, owned out */
    switch (o.tag) {
    case AE_TENSOR: return ae_tensor_index(o, k);
    case AE_LIST: {
        ae_listobj* l = AS_LIST(o);
        if (k.tag == AE_RANGE) { int64_t lo, hi; ae_slice_bounds(AS_RANGE(k), l->len, &lo, &hi);
            ae_val r = ae_list_newv(hi - lo); for (int64_t i = lo; i < hi; i++) ae_list_append(r, ae_dup(l->items[i])); return r; }
        return ae_dup(l->items[ae_norm_index(ae_as_int(k), l->len, "list")]);
    }
    case AE_TUPLE: return ae_dup(AS_TUPLE(o)->items[ae_norm_index(ae_as_int(k), AS_TUPLE(o)->n, "tuple")]);
    case AE_MAP: {
        ae_val* v = ae_map_lookup(o, k);
        if (!v) { ae_val r = ae_reprv(k); char m[300]; snprintf(m, sizeof m, "key %s not found in Map", AS_STR(r)->data); ae_drop(r); ae_panic(ae_strn(m, strlen(m))); }
        return ae_dup(*v);
    }
    case AE_STR: {
        ae_strobj* s = AS_STR(o); int64_t n = ae_str_cps(o);
        if (k.tag == AE_RANGE) { int64_t lo, hi; ae_slice_bounds(AS_RANGE(k), n, &lo, &hi);
            int64_t a = ae_cp_offset(s->data, s->len, lo), b = ae_cp_offset(s->data, s->len, hi); return ae_strv_n(s->data + a, b - a); }
        int64_t i = ae_norm_index(ae_as_int(k), n, "string"); int64_t a = ae_cp_offset(s->data, s->len, i);
        return ae_strv_n(s->data + a, ae_cp_len((unsigned char)s->data[a]));
    }
    case AE_RANGE: { ae_rangeobj* r = AS_RANGE(o); int64_t i = ae_norm_index(ae_as_int(k), ae_range_len(r), "range"); return ae_int(r->start + i * r->step); }
    case AE_NULL: ae_panic("cannot index null"); return AE_NULLV;
    default: { char m[128]; snprintf(m, sizeof m, "value of type %s is not indexable", ae_tag_name(o)); ae_panic(ae_strn(m, strlen(m))); return AE_NULLV; }
    }
}
/* `slot[k] = v` with copy-on-write of *slot (takes v) */
static void ae_make_unique(ae_val* slot) {
    if (ae_unique(*slot)) { if (ae_is_heap(slot->tag)) ae_rc_count(AE_RC_IN_PLACE); return; }
    ae_val c;
    switch (slot->tag) {
    case AE_LIST: c = ae_list_shallow_copy(*slot); break;
    case AE_MAP: c = ae_map_shallow_copy(*slot); break;
    case AE_STRUCT: c = ae_struct_shallow_copy(*slot); break;
    case AE_TENSOR: c = ae_tensor_copy_any(*slot); break;
    default: return;
    }
    ae_rc_count(AE_RC_COPIES);
    ae_drop(*slot); *slot = c;
}
static void ae_v_setindex(ae_val* slot, ae_val k, ae_val v) {
    ae_make_unique(slot);
    switch (slot->tag) {
    case AE_LIST: { ae_listobj* l = AS_LIST(*slot); int64_t i = ae_norm_index(ae_as_int(k), l->len, "list"); ae_drop(l->items[i]); l->items[i] = v; return; }
    case AE_MAP: ae_map_put(*slot, ae_dup(k), v); return;
    case AE_STR: ae_panic("Str is immutable"); return;
    case AE_TENSOR: { int64_t i = ae_as_int(k); ae_tensor_set(*slot, &i, 1, v); ae_drop(v); return; }
    default: { char m[128]; snprintf(m, sizeof m, "cannot assign by index into %s", ae_tag_name(*slot)); ae_panic(ae_strn(m, strlen(m))); }
    }
}

/* ------------------------------------------------------------------ iteration */
typedef struct { ae_val src; int64_t i, n; int kind; int64_t cur, step; } ae_iter;
static ae_iter ae_iter_new(ae_val v) {      /* borrows v (the caller keeps it alive) */
    ae_iter it; it.src = v; it.i = 0; it.kind = v.tag; it.cur = 0; it.step = 1;
    switch (v.tag) {
    case AE_LIST: it.n = AS_LIST(v)->len; break;
    case AE_TUPLE: it.n = AS_TUPLE(v)->n; break;
    case AE_MAP: it.n = AS_MAP(v)->nent; break;
    case AE_STR: it.n = AS_STR(v)->len; break;
    case AE_RANGE: it.n = ae_range_len(AS_RANGE(v)); it.cur = AS_RANGE(v)->start; it.step = AS_RANGE(v)->step; break;
    case AE_CHAN: it.n = -1; break;
    case AE_TENSOR: it.n = ae_tensor_iter_len(v); break;
    default: { char m[128]; snprintf(m, sizeof m, "value of type %s is not iterable", ae_tag_name(v)); ae_panic(ae_strn(m, strlen(m))); it.n = 0; }
    }
    return it;
}
static int ae_chan_recv_val(ae_val ch, ae_val* out);
static int ae_iter_next(ae_iter* it, ae_val* out) {       /* *out is owned */
    switch (it->kind) {
    case AE_LIST: if (it->i >= AS_LIST(it->src)->len) return 0; *out = ae_dup(AS_LIST(it->src)->items[it->i++]); return 1;
    case AE_TUPLE: if (it->i >= it->n) return 0; *out = ae_dup(AS_TUPLE(it->src)->items[it->i++]); return 1;
    case AE_MAP: { ae_mapobj* m = AS_MAP(it->src); while (it->i < m->nent && !m->ent[it->i].live) it->i++;
        if (it->i >= m->nent) return 0; *out = ae_dup(m->ent[it->i++].k); return 1; }
    case AE_STR: { if (it->i >= it->n) return 0; const char* p = AS_STR(it->src)->data + it->i; int l = ae_cp_len((unsigned char)*p);
        *out = ae_strv_n(p, l); it->i += l; return 1; }
    case AE_RANGE: if (it->i >= it->n) return 0; *out = ae_int(it->cur); it->cur += it->step; it->i++; return 1;
    case AE_CHAN: return ae_chan_recv_val(it->src, out);
    case AE_TENSOR: if (it->i >= it->n) return 0; *out = ae_tensor_iter_item(it->src, it->i++); return 1;
    }
    return 0;
}
static ae_val ae_list_from_iter(ae_val v) {
    if (v.tag == AE_LIST) return ae_dup(v);
    ae_val out = ae_list_newv(4); ae_iter it = ae_iter_new(v); ae_val x;
    while (ae_iter_next(&it, &x)) ae_list_append(out, x);
    return out;
}

/* ------------------------------------------------------------------ channels and tasks (OS threads) */
static ae_val ae_chan_newv(int64_t cap) { ae_chanobj* c = (ae_chanobj*)ae_new_obj(sizeof *c, AE_CHAN); c->ch = ae_chan_new(sizeof(ae_val), cap); return ae_obj_val(c, AE_CHAN); }
static ae_chan* AS_CHAN(ae_val v) { if (v.tag != AE_CHAN) ae_type_panic("expected a channel", v); return ((ae_chanobj*)v.u.o)->ch; }
static void ae_chan_send_val(ae_val ch, ae_val owned) { ae_chan_send(AS_CHAN(ch), &owned); }
static int ae_chan_recv_val(ae_val ch, ae_val* out) { return ae_chan_recv(AS_CHAN(ch), out); }

/* ------------------------------------------------------------------ string methods */
static int ae_is_space(unsigned char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f'; }
static ae_val ae_s_strip(ae_val s) {
    const char* p = ae_sdata(s); int64_t a = 0, b = AS_STR(s)->len;
    while (a < b && ae_is_space(p[a])) a++; while (b > a && ae_is_space(p[b - 1])) b--;
    return ae_strv_n(p + a, b - a);
}
/* Str.upper()/lower(): full Unicode case mapping, the same tables as the AVM's (aether_unicase.h) */
static uint32_t ae_utf8_at(const char* p, int64_t i, int* len) {
    unsigned char b = (unsigned char)p[i]; int l = ae_cp_len(b); *len = l;
    if (l == 1) return b;
    uint32_t cp = b & (l == 2 ? 0x1F : l == 3 ? 0x0F : 0x07);
    for (int k = 1; k < l; k++) cp = (cp << 6) | ((unsigned char)p[i + k] & 0x3F);
    return cp;
}
static int ae_uc_find(const uint32_t* cps, int n, uint32_t cp) {
    int lo = 0, hi = n - 1;
    while (lo <= hi) { int mid = (lo + hi) / 2; if (cps[mid] == cp) return mid; if (cps[mid] < cp) lo = mid + 1; else hi = mid - 1; }
    return -1;
}
static int ae_uc_in(const uint32_t (*rs)[2], int n, uint32_t cp) {
    int lo = 0, hi = n - 1;
    while (lo <= hi) { int mid = (lo + hi) / 2; if (cp < rs[mid][0]) hi = mid - 1; else if (cp > rs[mid][1]) lo = mid + 1; else return 1; }
    return 0;
}
#define AE_UC_N(a) ((int)(sizeof(a) / sizeof((a)[0])))
/* U+03A3 lowers to final sigma when a cased letter precedes it (skipping case-ignorable characters) and
   none follows: Python's rule, and Unicode's Final_Sigma condition */
static int ae_final_sigma(const char* p, int64_t n, int64_t at, int len) {
    int64_t j = at; int l;
    for (;;) {
        if (j == 0) return 0;
        int64_t k = j - 1; while (k > 0 && ((unsigned char)p[k] & 0xC0) == 0x80) k--;
        uint32_t c = ae_utf8_at(p, k, &l); j = k;
        if (ae_uc_in(ae_uc_ignorable, AE_UC_N(ae_uc_ignorable), c)) continue;
        if (!ae_uc_in(ae_uc_cased, AE_UC_N(ae_uc_cased), c)) return 0;
        break;
    }
    for (j = at + len; j < n; j += l) {
        uint32_t c = ae_utf8_at(p, j, &l);
        if (ae_uc_in(ae_uc_ignorable, AE_UC_N(ae_uc_ignorable), c)) continue;
        return !ae_uc_in(ae_uc_cased, AE_UC_N(ae_uc_cased), c);
    }
    return 1;
}
static ae_val ae_s_case(ae_val s, int up) {
    const char* p = ae_sdata(s); int64_t n = AS_STR(s)->len, i;
    for (i = 0; i < n && (unsigned char)p[i] < 0x80; i++) {}
    if (i == n) {                                         /* ASCII: in place on a copy */
        ae_val r = ae_strv_n(p, n); char* q = AS_STR(r)->data;
        for (i = 0; i < n; i++) { if (up && q[i] >= 'a' && q[i] <= 'z') q[i] -= 32; else if (!up && q[i] >= 'A' && q[i] <= 'Z') q[i] += 32; }
        return r;
    }
    ae_buf o = {0};
    for (i = 0; i < n;) {
        int l; uint32_t cp = ae_utf8_at(p, i, &l);
        if (!up && cp == 0x3A3) ae_buf_puts(&o, ae_final_sigma(p, n, i, l) ? "\xcf\x82" : "\xcf\x83");
        else {
            int k = up ? ae_uc_find(ae_uc_upper_cp, AE_UC_N(ae_uc_upper_cp), cp)
                       : ae_uc_find(ae_uc_lower_cp, AE_UC_N(ae_uc_lower_cp), cp);
            if (k >= 0) ae_buf_puts(&o, up ? ae_uc_upper_to[k] : ae_uc_lower_to[k]);
            else ae_buf_put(&o, p + i, l);
        }
        i += l;
    }
    if (!o.p) ae_buf_put(&o, "", 0);
    return ae_buf_take(&o);
}
static ae_val ae_s_upper(ae_val s) { return ae_s_case(s, 1); }
static ae_val ae_s_lower(ae_val s) { return ae_s_case(s, 0); }
static ae_val ae_s_split(ae_val s, ae_val sep) {
    const char* p = ae_sdata(s); int64_t n = AS_STR(s)->len; ae_val out = ae_list_newv(4);
    if (sep.tag == AE_NULL || (sep.tag == AE_STR && AS_STR(sep)->len == 0)) {      /* whitespace split */
        int64_t i = 0;
        for (;;) { while (i < n && ae_is_space(p[i])) i++; if (i >= n) break; int64_t j = i; while (j < n && !ae_is_space(p[j])) j++;
                   ae_list_append(out, ae_strv_n(p + i, j - i)); i = j; }
        return out;
    }
    const char* q = ae_sdata(sep); int64_t m = AS_STR(sep)->len, i = 0;
    for (;;) { const char* hit = NULL; for (int64_t k = i; k + m <= n; k++) if (memcmp(p + k, q, m) == 0) { hit = p + k; break; }
               if (!hit) { ae_list_append(out, ae_strv_n(p + i, n - i)); break; }
               ae_list_append(out, ae_strv_n(p + i, hit - (p + i))); i = (hit - p) + m; }
    return out;
}
static ae_val ae_s_replace(ae_val s, ae_val a, ae_val b) {
    const char* p = ae_sdata(s); int64_t n = AS_STR(s)->len, m = ae_slen(a); ae_buf o = {0};
    if (m == 0) {          /* Python: insert b between every character and at both ends */
        ae_buf_put(&o, AS_STR(b)->data, AS_STR(b)->len);
        for (int64_t i = 0; i < n;) { int l = ae_cp_len((unsigned char)p[i]); ae_buf_put(&o, p + i, l); ae_buf_put(&o, AS_STR(b)->data, AS_STR(b)->len); i += l; }
        if (!o.p) ae_buf_put(&o, "", 0);
        return ae_buf_take(&o);
    }
    int64_t i = 0;
    while (i < n) { if (i + m <= n && memcmp(p + i, AS_STR(a)->data, m) == 0) { ae_buf_put(&o, AS_STR(b)->data, AS_STR(b)->len); i += m; } else { ae_buf_put(&o, p + i, 1); i++; } }
    if (!o.p) ae_buf_put(&o, "", 0);
    return ae_buf_take(&o);
}
static int64_t ae_s_find(ae_val s, ae_val sub) {
    const char* p = ae_sdata(s); const char* h = strstr(p, ae_sdata(sub));
    return h ? ae_utf8_count(p, h - p) : -1;
}
static int64_t ae_s_count(ae_val s, ae_val sub) {
    const char* p = ae_sdata(s); int64_t n = AS_STR(s)->len, m = ae_slen(sub), c = 0;
    if (m == 0) return ae_str_cps(s) + 1;
    for (int64_t i = 0; i + m <= n;) { if (memcmp(p + i, AS_STR(sub)->data, m) == 0) { c++; i += m; } else i++; }
    return c;
}
static bool ae_s_starts(ae_val s, ae_val p) { return ae_slen(p) <= ae_slen(s) && memcmp(AS_STR(s)->data, AS_STR(p)->data, AS_STR(p)->len) == 0; }
static bool ae_s_ends(ae_val s, ae_val p) { int64_t a = ae_slen(s), b = ae_slen(p); return b <= a && memcmp(AS_STR(s)->data + a - b, AS_STR(p)->data, b) == 0; }
static bool ae_s_contains(ae_val s, ae_val p) { return strstr(ae_sdata(s), ae_sdata(p)) != NULL; }
static ae_val ae_str_repeat(ae_val s, int64_t n) {
    ae_buf o = {0}; for (int64_t i = 0; i < n; i++) ae_buf_put(&o, AS_STR(s)->data, AS_STR(s)->len);
    if (!o.p) ae_buf_put(&o, "", 0); return ae_buf_take(&o);
}
static ae_val ae_s_chars(ae_val s) {
    ae_val out = ae_list_newv(AS_STR(s)->len); const char* p = AS_STR(s)->data;
    for (int64_t i = 0; i < AS_STR(s)->len;) { int l = ae_cp_len((unsigned char)p[i]); ae_list_append(out, ae_strv_n(p + i, l)); i += l; }
    return out;
}
static ae_val ae_s_bytes(ae_val s) {
    ae_val out = ae_list_newv(AS_STR(s)->len);
    for (int64_t i = 0; i < AS_STR(s)->len; i++) ae_list_append(out, ae_int((unsigned char)AS_STR(s)->data[i]));
    return out;
}
static ae_val ae_s_lines(ae_val s) {
    const char* p = ae_sdata(s); int64_t n = AS_STR(s)->len, i = 0; ae_val out = ae_list_newv(4);
    while (i < n) { int64_t j = i; while (j < n && p[j] != '\n' && p[j] != '\r') j++;
        ae_list_append(out, ae_strv_n(p + i, j - i));
        if (j < n && p[j] == '\r' && j + 1 < n && p[j + 1] == '\n') j++;
        i = j + 1; }
    return out;
}
static ae_val ae_s_reversed(ae_val s) {
    const char* p = ae_sdata(s); int64_t n = AS_STR(s)->len; ae_strobj* r = ae_str_alloc(n); int64_t o = n;
    for (int64_t i = 0; i < n;) { int l = ae_cp_len((unsigned char)p[i]); o -= l; memcpy(r->data + o, p + i, l); i += l; }
    return ae_obj_val(r, AE_STR);
}
static ae_val ae_s_join(ae_val sep, ae_val items) {
    ae_val l = ae_list_from_iter(items); ae_buf o = {0};
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) {
        if (i) ae_buf_put(&o, AS_STR(sep)->data, AS_STR(sep)->len);
        ae_repr_into(&o, AS_LIST(l)->items[i], 0, 1);
    }
    ae_drop(l); if (!o.p) ae_buf_put(&o, "", 0); return ae_buf_take(&o);
}
static void ae_parse_panic(ae_val s, const char* what) {
    ae_val r = ae_reprv(s); char m[400]; snprintf(m, sizeof m, "cannot parse %s as %s", AS_STR(r)->data, what); ae_drop(r);
    /* the AVM quotes with Python repr (single quotes) */
    for (char* c = m; *c; c++) if (*c == '"') *c = '\'';
    ae_panic(ae_strn(m, strlen(m)));
}
static int64_t ae_s_to_int(ae_val s) {
    ae_val t = ae_s_strip(s); const char* p = AS_STR(t)->data; int base = 10; const char* q = p; int neg = 0;
    if (*q == '+' || *q == '-') { neg = *q == '-'; q++; }
    if (q[0] == '0' && (q[1] == 'x' || q[1] == 'X')) { base = 16; q += 2; }
    else if (q[0] == '0' && (q[1] == 'b' || q[1] == 'B')) { base = 2; q += 2; }
    else if (q[0] == '0' && (q[1] == 'o' || q[1] == 'O')) { base = 8; q += 2; }
    if (!*q) { ae_drop(t); ae_parse_panic(s, "Int"); }
    uint64_t v = 0; int any = 0;
    for (; *q; q++) {
        if (*q == '_' && any && q[1] && q[1] != '_') continue;
        int d = isdigit((unsigned char)*q) ? *q - '0' : isalpha((unsigned char)*q) ? tolower((unsigned char)*q) - 'a' + 10 : 99;
        if (d >= base) { ae_drop(t); ae_parse_panic(s, "Int"); }
        if (v > (UINT64_MAX - d) / base) { ae_drop(t); ae_panic("Int overflow (Int is 64-bit)"); }
        v = v * base + d; any = 1;
    }
    ae_drop(t);
    if (!neg && v > (uint64_t)INT64_MAX) ae_panic("Int overflow (Int is 64-bit)");
    if (neg && v > (uint64_t)INT64_MAX + 1) ae_panic("Int overflow (Int is 64-bit)");
    return neg ? (int64_t)(0 - v) : (int64_t)v;
}
static int ae_strieq(const char* a, const char* b) { for (; *a && *b; a++, b++) if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return 0; return *a == *b; }
static double ae_s_to_float(ae_val s) {
    ae_val t = ae_s_strip(s); const char* p = AS_STR(t)->data; char* end; errno = 0;
    double v = strtod(p, &end);
    int ok = *p && *end == 0;
    if (!ok) { /* Python accepts inf / nan / infinity in any case */
        if (ae_strieq(p, "inf") || ae_strieq(p, "+inf") || ae_strieq(p, "infinity") || ae_strieq(p, "+infinity")) { v = INFINITY; ok = 1; }
        else if (ae_strieq(p, "-inf") || ae_strieq(p, "-infinity")) { v = -INFINITY; ok = 1; }
        else if (ae_strieq(p, "nan") || ae_strieq(p, "+nan") || ae_strieq(p, "-nan")) { v = NAN; ok = 1; }
    }
    ae_drop(t);
    if (!ok) ae_parse_panic(s, "Float");
    return v;
}
static ae_dec ae_s_to_dec(ae_val s) {
    ae_val t = ae_s_strip(s); const char* p = AS_STR(t)->data; int neg = 0; const char* q = p;
    if (*q == '$') q++;
    if (*q == '+' || *q == '-') { neg = *q == '-'; q++; }
    if (*q == '$') q++;
    uint32_t L[5] = {0}; int digits = 0, frac = -1;
    for (; *q; q++) {
        if (*q == '_' || *q == ',') continue;
        if (*q == '.') { if (frac >= 0) { ae_drop(t); ae_parse_panic(s, "dec128"); } frac = 0; continue; }
        if (!isdigit((unsigned char)*q)) { ae_drop(t); ae_parse_panic(s, "dec128"); }
        if (frac >= 0) { if (frac >= 4) { /* round half away from zero on the 5th digit */ if (frac == 4 && *q >= '5') ae_limbs_addsmall(L, 5, 1); frac++; continue; } frac++; }
        uint64_t c = (uint32_t)(*q - '0'); for (int i = 0; i < 5; i++) { uint64_t v = (uint64_t)L[i] * 10 + c; L[i] = (uint32_t)v; c = v >> 32; }
        digits++;
    }
    if (!digits) { ae_drop(t); ae_parse_panic(s, "dec128"); }
    int scale = frac < 0 ? 0 : (frac > 4 ? 4 : frac);
    for (int k = scale; k < 4; k++) { uint64_t c = 0; for (int i = 0; i < 5; i++) { uint64_t v = (uint64_t)L[i] * 10 + c; L[i] = (uint32_t)v; c = v >> 32; } }
    ae_drop(t);
    int zero = !(L[0] | L[1] | L[2] | L[3] | L[4]);
    return ae_dec_from_mag(L, 5, neg && !zero);
}

/* ------------------------------------------------------------------ list methods */
static ae_val ae_list_concat(ae_val a, ae_val b) {
    ae_val r = ae_list_newv(AS_LIST(a)->len + AS_LIST(b)->len);
    for (int64_t i = 0; i < AS_LIST(a)->len; i++) ae_list_append(r, ae_dup(AS_LIST(a)->items[i]));
    for (int64_t i = 0; i < AS_LIST(b)->len; i++) ae_list_append(r, ae_dup(AS_LIST(b)->items[i]));
    return r;
}
static ae_val ae_list_repeat(ae_val l, int64_t n) {
    ae_val r = ae_list_newv(AS_LIST(l)->len * (n > 0 ? n : 0));
    for (int64_t k = 0; k < n; k++) for (int64_t i = 0; i < AS_LIST(l)->len; i++) ae_list_append(r, ae_dup(AS_LIST(l)->items[i]));
    return r;
}
static ae_val ae_l_pop(ae_val* slot, int64_t idx, int has_idx) {
    ae_make_unique(slot); ae_listobj* l = ae_list_of(*slot);
    if (!l->len) ae_panic("pop from empty List");
    int64_t i = has_idx ? ae_norm_index(idx, l->len, "list") : l->len - 1;
    ae_val v = l->items[i]; memmove(l->items + i, l->items + i + 1, sizeof(ae_val) * (l->len - i - 1)); l->len--;
    return v;
}
static void ae_l_insert(ae_val* slot, int64_t i, ae_val v) {
    ae_make_unique(slot); ae_listobj* l = ae_list_of(*slot);
    if (i < 0) i += l->len; if (i < 0) i = 0; if (i > l->len) i = l->len;
    ae_list_reserve(l, l->len + 1); memmove(l->items + i + 1, l->items + i, sizeof(ae_val) * (l->len - i)); l->items[i] = v; l->len++;
}
static void ae_l_push(ae_val* slot, ae_val v) { ae_make_unique(slot); ae_list_append(*slot, v); }
static ae_val ae_l_remove_at(ae_val* slot, int64_t i) { return ae_l_pop(slot, i, 1); }
static bool ae_l_remove(ae_val* slot, ae_val x) {
    ae_make_unique(slot); ae_listobj* l = ae_list_of(*slot);
    for (int64_t i = 0; i < l->len; i++) if (ae_eq(l->items[i], x)) { ae_drop(l->items[i]); memmove(l->items + i, l->items + i + 1, sizeof(ae_val) * (l->len - i - 1)); l->len--; return true; }
    return false;
}
static void ae_l_clear(ae_val* slot) { ae_make_unique(slot); ae_listobj* l = ae_list_of(*slot); for (int64_t i = 0; i < l->len; i++) ae_drop(l->items[i]); l->len = 0; }
static void ae_l_extend(ae_val* slot, ae_val src) {
    ae_make_unique(slot); ae_iter it = ae_iter_new(src); ae_val x; while (ae_iter_next(&it, &x)) ae_list_append(*slot, x);
}
static int64_t ae_l_index_of(ae_val l, ae_val x) { for (int64_t i = 0; i < AS_LIST(l)->len; i++) if (ae_eq(AS_LIST(l)->items[i], x)) return i; return -1; }
static ae_val ae_l_reversed(ae_val l) { ae_val r = ae_list_newv(AS_LIST(l)->len); for (int64_t i = AS_LIST(l)->len - 1; i >= 0; i--) ae_list_append(r, ae_dup(AS_LIST(l)->items[i])); return r; }
static void ae_l_reverse(ae_val* slot) { ae_make_unique(slot); ae_listobj* l = AS_LIST(*slot); for (int64_t i = 0, j = l->len - 1; i < j; i++, j--) { ae_val t = l->items[i]; l->items[i] = l->items[j]; l->items[j] = t; } }
static ae_val ae_l_take(ae_val l, int64_t n) { int64_t m = AS_LIST(l)->len; if (n < 0) n = m + n < 0 ? 0 : m + n; if (n > m) n = m; ae_val r = ae_list_newv(n); for (int64_t i = 0; i < n; i++) ae_list_append(r, ae_dup(AS_LIST(l)->items[i])); return r; }
static ae_val ae_l_skip(ae_val l, int64_t n) { int64_t m = AS_LIST(l)->len; if (n < 0) n = m + n < 0 ? 0 : m + n; if (n > m) n = m; ae_val r = ae_list_newv(m - n); for (int64_t i = n; i < m; i++) ae_list_append(r, ae_dup(AS_LIST(l)->items[i])); return r; }
static ae_val ae_l_unique(ae_val l) {
    ae_val r = ae_list_newv(AS_LIST(l)->len);
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) { ae_val x = AS_LIST(l)->items[i]; if (!ae_v_in(x, r)) ae_list_append(r, ae_dup(x)); }
    return r;
}
static ae_val ae_l_enumerate(ae_val src) {
    ae_val l = ae_list_from_iter(src); ae_val r = ae_list_newv(AS_LIST(l)->len);
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) ae_list_append(r, ae_tuple2(ae_int(i), ae_dup(AS_LIST(l)->items[i])));
    ae_drop(l); return r;
}
static ae_val ae_l_zip(ae_val a0, ae_val b0) {
    ae_val a = ae_list_from_iter(a0), b = ae_list_from_iter(b0); int64_t n = AS_LIST(a)->len < AS_LIST(b)->len ? AS_LIST(a)->len : AS_LIST(b)->len;
    ae_val r = ae_list_newv(n);
    for (int64_t i = 0; i < n; i++) ae_list_append(r, ae_tuple2(ae_dup(AS_LIST(a)->items[i]), ae_dup(AS_LIST(b)->items[i])));
    ae_drop(a); ae_drop(b); return r;
}
static ae_val ae_l_sum(ae_val src) {
    ae_val l = ae_list_from_iter(src);
    if (!AS_LIST(l)->len) { ae_drop(l); return ae_int(0); }
    ae_val acc = ae_dup(AS_LIST(l)->items[0]);
    for (int64_t i = 1; i < AS_LIST(l)->len; i++) { ae_val n = ae_v_binop('+', acc, AS_LIST(l)->items[i]); ae_drop(acc); acc = n; }
    ae_drop(l); return acc;
}
static ae_val ae_l_minmax(ae_val src, int is_max) {
    ae_val l = ae_list_from_iter(src);
    if (!AS_LIST(l)->len) { ae_drop(l); ae_panic(is_max ? "max() of an empty sequence" : "min() of an empty sequence"); }
    ae_val best = AS_LIST(l)->items[0];
    for (int64_t i = 1; i < AS_LIST(l)->len; i++) if (ae_v_cmp(is_max ? '>' : '<', AS_LIST(l)->items[i], best)) best = AS_LIST(l)->items[i];
    best = ae_dup(best); ae_drop(l); return best;
}
/* stable merge sort on (key, value) pairs */
typedef struct { ae_val key; ae_val v; } ae_kv;
static void ae_msort(ae_kv* a, ae_kv* tmp, int64_t n, int rev) {
    if (n < 2) return;
    int64_t m = n / 2; ae_msort(a, tmp, m, rev); ae_msort(a + m, tmp, n - m, rev);
    int64_t i = 0, j = m, k = 0;
    while (i < m && j < n) {
        int c = ae_cmp(a[j].key, a[i].key, "<");
        if (rev ? c > 0 : c < 0) tmp[k++] = a[j++]; else tmp[k++] = a[i++];
    }
    while (i < m) tmp[k++] = a[i++]; while (j < n) tmp[k++] = a[j++];
    memcpy(a, tmp, sizeof(ae_kv) * n);
}
static ae_val ae_l_sorted(ae_val src, ae_val key, bool rev) {
    ae_val l = ae_list_from_iter(src); int64_t n = AS_LIST(l)->len;
    ae_kv* kv = (ae_kv*)malloc(sizeof(ae_kv) * (n ? n : 1)); ae_kv* tmp = (ae_kv*)malloc(sizeof(ae_kv) * (n ? n : 1));
    for (int64_t i = 0; i < n; i++) {
        kv[i].v = AS_LIST(l)->items[i];
        if (key.tag != AE_NULL) { ae_val a = ae_dup(kv[i].v); kv[i].key = ae_call(key, 1, &a); } else kv[i].key = ae_dup(kv[i].v);
    }
    ae_msort(kv, tmp, n, rev);
    ae_val r = ae_list_newv(n);
    for (int64_t i = 0; i < n; i++) { ae_list_append(r, ae_dup(kv[i].v)); ae_drop(kv[i].key); }
    free(kv); free(tmp); ae_drop(l); return r;
}
static void ae_l_sort(ae_val* slot, ae_val key, bool rev) { ae_val s = ae_l_sorted(*slot, key, rev); AE_SET(*slot, s); }
static ae_val ae_l_map(ae_val src, ae_val f) {
    ae_val l = ae_list_from_iter(src); ae_val r = ae_list_newv(AS_LIST(l)->len);
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) { ae_val a = ae_dup(AS_LIST(l)->items[i]); ae_list_append(r, ae_call(f, 1, &a)); }
    ae_drop(l); return r;
}
static ae_val ae_l_filter(ae_val src, ae_val f) {
    ae_val l = ae_list_from_iter(src); ae_val r = ae_list_newv(4);
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) { ae_val a = ae_dup(AS_LIST(l)->items[i]); ae_val k = ae_call(f, 1, &a);
        if (k.tag == AE_BOOL && k.u.b) ae_list_append(r, ae_dup(AS_LIST(l)->items[i])); ae_drop(k); }
    ae_drop(l); return r;
}
static void ae_l_each(ae_val src, ae_val f) {
    ae_val l = ae_list_from_iter(src);
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) { ae_val a = ae_dup(AS_LIST(l)->items[i]); ae_drop(ae_call(f, 1, &a)); }
    ae_drop(l);
}
static int64_t ae_l_count_pred(ae_val l, ae_val f, int mode) {     /* mode 0 count, 1 any, 2 all */
    int64_t c = 0;
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) {
        bool t;
        if (f.tag == AE_NULL) t = mode == 0 ? true : (AS_LIST(l)->items[i].tag == AE_BOOL && AS_LIST(l)->items[i].u.b);
        else { ae_val a = ae_dup(AS_LIST(l)->items[i]); ae_val k = ae_call(f, 1, &a); t = k.tag == AE_BOOL && k.u.b; ae_drop(k); }
        if (mode == 0) c += t; else if (mode == 1 && t) return 1; else if (mode == 2 && !t) return 0;
    }
    return mode == 0 ? c : mode == 2;
}
static ae_val ae_l_find(ae_val l, ae_val f) {
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) { ae_val a = ae_dup(AS_LIST(l)->items[i]); ae_val k = ae_call(f, 1, &a);
        int t = k.tag == AE_BOOL && k.u.b; ae_drop(k); if (t) return ae_dup(AS_LIST(l)->items[i]); }
    return AE_NULLV;
}
static ae_val ae_l_reduce(ae_val l, int has_init, ae_val init, ae_val f) {
    int64_t i = 0; ae_val acc;
    if (has_init) acc = ae_dup(init);
    else { if (!AS_LIST(l)->len) ae_panic("reduce() of empty List with no initial value"); acc = ae_dup(AS_LIST(l)->items[0]); i = 1; }
    for (; i < AS_LIST(l)->len; i++) { ae_val a[2] = {acc, ae_dup(AS_LIST(l)->items[i])}; acc = ae_call(f, 2, a); }
    return acc;
}
static ae_val ae_l_flat_map(ae_val l, ae_val f) {
    ae_val r = ae_list_newv(4);
    for (int64_t i = 0; i < AS_LIST(l)->len; i++) { ae_val a = ae_dup(AS_LIST(l)->items[i]); ae_val part = ae_call(f, 1, &a);
        ae_iter it = ae_iter_new(part); ae_val x; while (ae_iter_next(&it, &x)) ae_list_append(r, x); ae_drop(part); }
    return r;
}
static ae_val ae_l_get(ae_val l, ae_val i, ae_val dflt) {
    if (i.tag == AE_INT && -AS_LIST(l)->len <= i.u.i && i.u.i < AS_LIST(l)->len) return ae_dup(AS_LIST(l)->items[i.u.i < 0 ? i.u.i + AS_LIST(l)->len : i.u.i]);
    return ae_dup(dflt);
}

/* ------------------------------------------------------------------ map methods */
static ae_val ae_m_get(ae_val m, ae_val k, ae_val dflt) { ae_val* v = ae_map_lookup(m, k); return v ? ae_dup(*v) : ae_dup(dflt); }
static ae_val ae_m_keys(ae_val m) { ae_val r = ae_list_newv(AS_MAP(m)->count); for (int64_t i = 0; i < AS_MAP(m)->nent; i++) if (AS_MAP(m)->ent[i].live) ae_list_append(r, ae_dup(AS_MAP(m)->ent[i].k)); return r; }
static ae_val ae_m_values(ae_val m) { ae_val r = ae_list_newv(AS_MAP(m)->count); for (int64_t i = 0; i < AS_MAP(m)->nent; i++) if (AS_MAP(m)->ent[i].live) ae_list_append(r, ae_dup(AS_MAP(m)->ent[i].v)); return r; }
static ae_val ae_m_items(ae_val m) { ae_val r = ae_list_newv(AS_MAP(m)->count); for (int64_t i = 0; i < AS_MAP(m)->nent; i++) if (AS_MAP(m)->ent[i].live) ae_list_append(r, ae_tuple2(ae_dup(AS_MAP(m)->ent[i].k), ae_dup(AS_MAP(m)->ent[i].v))); return r; }
static void ae_m_set(ae_val* slot, ae_val k, ae_val v) { ae_make_unique(slot); ae_map_put(*slot, k, v); }

/* rc_stats() / reset_rc_stats(): the same keys, in the same order, as the AVM */
static ae_val ae_rc_stats_map(void) {
    ae_val m = ae_map_newv();
    for (int i = 0; i < AE_RC_N; i++) ae_map_put(m, ae_strv(ae_rc_names[i]), ae_int(ae_rc_total(i)));
    return m;
}
static void ae_rc_stats_reset(void) {
    for (ae_rcstats* b = ae_rc_blocks; b; b = b->next) memset(b->c, 0, sizeof b->c);
}
/* `region name:` -- values die (and are freed) inside it as everywhere else; the counters record what
   was allocated in the region as allocated and released by it, like the AVM's arena */
static int64_t ae_region_begin(void) { return ae_rc_counting ? ae_rc_total(AE_RC_ALLOCS) : 0; }
static void ae_region_end(int64_t start) {
    if (!ae_rc_counting) return;
    int64_t n = ae_rc_total(AE_RC_ALLOCS) - start;
    ae_rcstats* b = ae_rcs();
    if (b && n > 0) { b->c[AE_RC_REGION_ALLOCS] += n; b->c[AE_RC_REGION_FREES] += n; }
}
static ae_val ae_m_remove(ae_val* slot, ae_val k) { ae_make_unique(slot); ae_val out; if (ae_map_del(*slot, k, &out)) return out; return AE_NULLV; }
static void ae_m_clear(ae_val* slot) { ae_val n = ae_map_newv(); AE_SET(*slot, n); }

/* ------------------------------------------------------------------ result methods */
static ae_val ae_r_unwrap(ae_val r) {
    if (r.tag != AE_RESULT) return ae_dup(r);
    if (AS_RESULT(r)->ok) return ae_dup(AS_RESULT(r)->v);
    ae_val s = ae_reprv(AS_RESULT(r)->v); char m[512]; snprintf(m, sizeof m, "called unwrap() on an Err value: %s", AS_STR(s)->data); ae_drop(s);
    ae_panic(ae_strn(m, strlen(m))); return AE_NULLV;
}
static ae_val ae_r_expect(ae_val r, ae_val msg) {
    if (AS_RESULT(r)->ok) return ae_dup(AS_RESULT(r)->v);
    ae_val s = ae_reprv(AS_RESULT(r)->v); char m[512]; snprintf(m, sizeof m, "%s: %s", ae_sdata(msg), AS_STR(s)->data); ae_drop(s);
    ae_panic(ae_strn(m, strlen(m))); return AE_NULLV;
}

/* ------------------------------------------------------------------ conversions */
static ae_val ae_v_str(ae_val v) { return ae_to_strv(v); }
static int64_t ae_v_int(ae_val v) {
    switch (v.tag) {
    case AE_BOOL: return v.u.b; case AE_INT: return v.u.i;
    case AE_FLOAT: if (v.u.f != v.u.f || isinf(v.u.f)) ae_panic("cannot convert nan/inf to Int");
        if (v.u.f >= 9223372036854775808.0 || v.u.f < -9223372036854775808.0) ae_panic("Int overflow (Int is 64-bit)");
        return (int64_t)v.u.f;
    case AE_DEC: { ae_dec d = ((ae_decbox*)v.u.o)->d; int neg = ae_dec_neg_p(d); ae_dec m = neg ? ae_dec_negate_raw(d) : d; uint32_t L[4]; ae_u128_limbs(m, L);
        ae_limbs_divsmall(L, 4, 10000); if (L[2] || L[3] || (L[1] & 0x80000000u)) ae_panic("Int overflow (Int is 64-bit)");
        int64_t w = (int64_t)((uint64_t)L[0] | ((uint64_t)L[1] << 32)); return neg ? -w : w; }
    case AE_STR: return ae_s_to_int(v);
    default: { char m[128]; snprintf(m, sizeof m, "cannot convert %s to Int", ae_tag_name(v)); ae_panic(ae_strn(m, strlen(m))); return 0; }
    }
}
static double ae_v_float(ae_val v) {
    switch (v.tag) {
    case AE_DEC: return ae_dec_to_f64(((ae_decbox*)v.u.o)->d);
    case AE_STR: return ae_s_to_float(v);
    case AE_INT: return (double)v.u.i; case AE_FLOAT: return v.u.f;
    default: { char m[128]; snprintf(m, sizeof m, "cannot convert %s to Float", ae_tag_name(v)); ae_panic(ae_strn(m, strlen(m))); return 0; }
    }
}
static bool ae_v_truthy_bool(ae_val v) {        /* bool(x) */
    switch (v.tag) {
    case AE_BOOL: return v.u.b; case AE_NULL: return false; case AE_INT: return v.u.i != 0; case AE_FLOAT: return v.u.f != 0;
    case AE_STR: return AS_STR(v)->len > 0; case AE_LIST: return AS_LIST(v)->len > 0; case AE_MAP: return AS_MAP(v)->count > 0;
    case AE_TUPLE: return AS_TUPLE(v)->n > 0; default: return true;
    }
}
static ae_dec ae_dec_from_f64(double f) {
    /* the AVM: Dec(_round_div(round(f * 10000 * 1000), 1000)) */
    if (f != f || isinf(f)) ae_panic("cannot convert nan/inf to dec128");
    double t = nearbyint((f * 10000.0) * 1000.0);
    if (fabs(t) < 9.0e18) {
        int64_t n = (int64_t)t, q = n / 1000, r = n % 1000;
        if (r < 0) r = -r;
        if (2 * r >= 1000) q += n < 0 ? -1 : 1;
        return ae_dec_from_i64(q);
    }
    char b[400]; snprintf(b, sizeof b, "%.4f", f);
    ae_val s = ae_strv(b); ae_dec d = ae_s_to_dec(s); ae_drop(s); return d;
}
static ae_dec ae_v_dec(ae_val v) {
    switch (v.tag) {
    case AE_DEC: return ((ae_decbox*)v.u.o)->d; case AE_INT: return ae_dec_int(v.u.i);
    case AE_FLOAT: return ae_dec_from_f64(v.u.f); case AE_STR: return ae_s_to_dec(v);
    default: { char m[128]; snprintf(m, sizeof m, "cannot convert %s to dec128", ae_tag_name(v)); ae_panic(ae_strn(m, strlen(m))); return ae_dec_from_i64(0); }
    }
}
/* round(x) / round(x, n) with Python semantics (half-even, correctly rounded) */
static double ae_round_places(double x, int64_t n) {
    if (n > 300 || x != x || isinf(x)) return x;
    char b[400]; if (n >= 0) { snprintf(b, sizeof b, "%.*f", (int)n, x); return strtod(b, NULL); }
    double p = pow(10.0, (double)-n); return nearbyint(x / p) * p;
}
static int64_t ae_round_int(double x) {
    if (x != x || isinf(x)) ae_panic("cannot convert nan/inf to Int");
    return (int64_t)nearbyint(x);
}

/* ------------------------------------------------------------------ random numbers (CPython's MT19937, so `seed(n)` reproduces the AVM) */
typedef struct { uint32_t mt[624]; int mti; } ae_mt;
static ae_mt ae_rng; static int ae_rng_ready = 0; static ae_mutex ae_rng_lock;
static void ae_mt_init(ae_mt* r, uint32_t s) { r->mt[0] = s; for (r->mti = 1; r->mti < 624; r->mti++) r->mt[r->mti] = 1812433253U * (r->mt[r->mti - 1] ^ (r->mt[r->mti - 1] >> 30)) + r->mti; }
static void ae_mt_init_by_array(ae_mt* r, const uint32_t* key, int len) {
    ae_mt_init(r, 19650218U); int i = 1, j = 0, k = 624 > len ? 624 : len;
    for (; k; k--) { r->mt[i] = (r->mt[i] ^ ((r->mt[i - 1] ^ (r->mt[i - 1] >> 30)) * 1664525U)) + key[j] + j; i++; j++;
        if (i >= 624) { r->mt[0] = r->mt[623]; i = 1; } if (j >= len) j = 0; }
    for (k = 623; k; k--) { r->mt[i] = (r->mt[i] ^ ((r->mt[i - 1] ^ (r->mt[i - 1] >> 30)) * 1566083941U)) - i; i++;
        if (i >= 624) { r->mt[0] = r->mt[623]; i = 1; } }
    r->mt[0] = 0x80000000U; r->mti = 624;
}
static uint32_t ae_mt_next(ae_mt* r) {
    static const uint32_t mag01[2] = {0x0U, 0x9908b0dfU}; uint32_t y;
    if (r->mti >= 624) { int kk;
        for (kk = 0; kk < 624 - 397; kk++) { y = (r->mt[kk] & 0x80000000U) | (r->mt[kk + 1] & 0x7fffffffU); r->mt[kk] = r->mt[kk + 397] ^ (y >> 1) ^ mag01[y & 1]; }
        for (; kk < 623; kk++) { y = (r->mt[kk] & 0x80000000U) | (r->mt[kk + 1] & 0x7fffffffU); r->mt[kk] = r->mt[kk + (397 - 624)] ^ (y >> 1) ^ mag01[y & 1]; }
        y = (r->mt[623] & 0x80000000U) | (r->mt[0] & 0x7fffffffU); r->mt[623] = r->mt[396] ^ (y >> 1) ^ mag01[y & 1]; r->mti = 0; }
    y = r->mt[r->mti++]; y ^= (y >> 11); y ^= (y << 7) & 0x9d2c5680U; y ^= (y << 15) & 0xefc60000U; y ^= (y >> 18); return y;
}
static void ae_seed(int64_t s) {
    if (!ae_rng_ready) { ae_mutex_init(&ae_rng_lock); ae_rng_ready = 1; }
    uint64_t a = s < 0 ? (uint64_t)0 - (uint64_t)s : (uint64_t)s; uint32_t key[2] = {(uint32_t)a, (uint32_t)(a >> 32)};
    ae_lock(&ae_rng_lock); ae_mt_init_by_array(&ae_rng, key, key[1] ? 2 : 1); ae_unlock(&ae_rng_lock);
}
static void ae_rng_check(void) { if (!ae_rng_ready) ae_seed((int64_t)time(NULL) ^ (int64_t)(uintptr_t)&ae_rng); }
static double ae_random(void) {
    ae_rng_check(); ae_lock(&ae_rng_lock);
    uint32_t a = ae_mt_next(&ae_rng) >> 5, b = ae_mt_next(&ae_rng) >> 6;
    ae_unlock(&ae_rng_lock);
    return (a * 67108864.0 + b) * (1.0 / 9007199254740992.0);
}
static uint64_t ae_getrandbits(int k) {    /* k <= 64 */
    uint64_t r = 0; int shift = 0;
    ae_rng_check(); ae_lock(&ae_rng_lock);
    while (k > 0) { uint32_t w = ae_mt_next(&ae_rng); if (k < 32) w >>= (32 - k); r |= (uint64_t)w << shift; shift += 32; k -= 32; }
    ae_unlock(&ae_rng_lock);
    return r;
}
static int64_t ae_rand_int(int64_t lo, int64_t hi) {     /* random.randint: lo + _randbelow(hi - lo + 1) */
    if (hi < lo) ae_panic("empty range for rand_int()");
    uint64_t n = (uint64_t)(hi - lo) + 1; int k = 0; uint64_t t = n; while (t) { k++; t >>= 1; }
    uint64_t r = ae_getrandbits(k); while (r >= n) r = ae_getrandbits(k);
    return lo + (int64_t)r;
}

/* ------------------------------------------------------------------ files, time, input */
static ae_val ae_read_file(ae_val path) {
    FILE* f = fopen(ae_sdata(path), "rb");
    if (!f) { char m[512]; snprintf(m, sizeof m, "read_file(%s): %s", ae_sdata(path), strerror(errno)); ae_panic(ae_strn(m, strlen(m))); }
    ae_buf b = {0}; char chunk[65536]; size_t n;
    while ((n = fread(chunk, 1, sizeof chunk, f)) > 0) ae_buf_put(&b, chunk, (int64_t)n);
    fclose(f); if (!b.p) ae_buf_put(&b, "", 0);
    return ae_buf_take(&b);
}
static void ae_write_file(ae_val path, ae_val text) {
    FILE* f = fopen(ae_sdata(path), "wb");
    if (!f) { char m[512]; snprintf(m, sizeof m, "write_file(%s): %s", ae_sdata(path), strerror(errno)); ae_panic(ae_strn(m, strlen(m))); }
    fwrite(AS_STR(text)->data, 1, AS_STR(text)->len, f); fclose(f);
}
static ae_val ae_input(ae_val prompt) {
    if (prompt.tag == AE_STR) { fputs(AS_STR(prompt)->data, stdout); fflush(stdout); }
    ae_buf b = {0}; int c;
    while ((c = fgetc(stdin)) != EOF && c != '\n') { char ch = (char)c; ae_buf_put(&b, &ch, 1); }
    if (b.n && b.p[b.n - 1] == '\r') b.n--;
    if (!b.p) ae_buf_put(&b, "", 0);
    return ae_buf_take(&b);
}
static double ae_now(void) {
#ifdef _WIN32
    FILETIME ft; GetSystemTimeAsFileTime(&ft); uint64_t t = ((uint64_t)ft.dwHighDateTime << 32) | ft.dwLowDateTime;
    return (double)(t - 116444736000000000ULL) / 1e7;
#else
    struct timespec ts; clock_gettime(CLOCK_REALTIME, &ts); return ts.tv_sec + ts.tv_nsec / 1e9;
#endif
}
static void ae_sleep_ms(double ms) {
    ae_out_flush();
    if (ms <= 0) return;
#ifdef _WIN32
    Sleep((DWORD)ms);
#else
    struct timespec ts; ts.tv_sec = (time_t)(ms / 1000); ts.tv_nsec = (long)((ms - ts.tv_sec * 1000.0) * 1e6); nanosleep(&ts, NULL);
#endif
    ae_prof_resync();
}

static void ae_val_init(void) {
    ae_mutex_init(&ae_print_lock);
    ae_sched_init();
    const char* s = getenv("AETHER_SEED");        /* `ae run --seed N` */
    if (s && *s) ae_seed((int64_t)atoll(s));
}

/* ------------------------------------------------------------------ C values inside dynamic values (import c) */
static ae_val ae_cblob(const void* p, size_t n, const char* tname) {
    ae_cblobobj* b = (ae_cblobobj*)ae_new_obj(sizeof *b + n, AE_CBLOB); b->n = n; b->tname = tname; memcpy(b->data, p, n);
    return ae_obj_val(b, AE_CBLOB);
}
static void* ae_cblob_data(ae_val v, size_t n) {
    if (v.tag != AE_CBLOB || ((ae_cblobobj*)v.u.o)->n != n) ae_type_panic("expected a C struct value", v);
    return ((ae_cblobobj*)v.u.o)->data;
}
static void* ae_ptr_of(ae_val v) {
    if (v.tag == AE_PTR) return v.u.p;
    if (v.tag == AE_NULL) return NULL;
    if (v.tag == AE_STR) return AS_STR(v)->data;
    ae_type_panic("expected a pointer", v); return NULL;
}
static ae_val ae_strv_null(const char* p) { return p ? ae_strv(p) : AE_NULLV; }

/* ==========================================================================
 * Aether native library: error unions, dynamic member/method dispatch,
 * struct field checks, Python-compatible format specs, tasks, misc builtins.
 * (included after aether_val.h)
 * ========================================================================== */

/* ------------------------------------------------------------------ error unions: T!E returns */
typedef struct { bool is_err; int64_t ok; ae_val err; } ae_res_i;
typedef struct { bool is_err; double ok; ae_val err; } ae_res_f;
typedef struct { bool is_err; bool ok; ae_val err; } ae_res_b;
typedef struct { bool is_err; ae_dec ok; ae_val err; } ae_res_d;
typedef struct { bool is_err; ae_val ok; ae_val err; } ae_res_v;
typedef struct { bool is_err; int ok; ae_val err; } ae_res_n;
static ae_val ae_res_box_i(ae_res_i r) { return r.is_err ? ae_result(false, r.err) : ae_result(true, ae_int(r.ok)); }
static ae_val ae_res_box_f(ae_res_f r) { return r.is_err ? ae_result(false, r.err) : ae_result(true, ae_float(r.ok)); }
static ae_val ae_res_box_b(ae_res_b r) { return r.is_err ? ae_result(false, r.err) : ae_result(true, ae_bool(r.ok)); }
static ae_val ae_res_box_d(ae_res_d r) { return r.is_err ? ae_result(false, r.err) : ae_result(true, ae_decv(r.ok)); }
static ae_val ae_res_box_v(ae_res_v r) { return r.is_err ? ae_result(false, r.err) : ae_result(true, r.ok); }
static ae_val ae_res_box_n(ae_res_n r) { return r.is_err ? ae_result(false, r.err) : ae_result(true, AE_NULLV); }
/* `return some_result` inside a T!E function: unpack a boxed Result (or a plain value) */
static ae_res_i ae_res_unbox_i(ae_val v) {
    ae_res_i r; memset(&r, 0, sizeof r); r.err = AE_NULLV;
    if (v.tag == AE_RESULT) { ae_resultobj* o = AS_RESULT(v);
        if (!o->ok) { r.is_err = true; r.err = ae_dup(o->v); ae_drop(v); return r; }
        ae_val inner = ae_dup(o->v); ae_drop(v); v = inner; }
    r.ok = ae_take_int(v); return r;
}
static ae_res_f ae_res_unbox_f(ae_val v) {
    ae_res_f r; memset(&r, 0, sizeof r); r.err = AE_NULLV;
    if (v.tag == AE_RESULT) { ae_resultobj* o = AS_RESULT(v);
        if (!o->ok) { r.is_err = true; r.err = ae_dup(o->v); ae_drop(v); return r; }
        ae_val inner = ae_dup(o->v); ae_drop(v); v = inner; }
    r.ok = ae_take_float(v); return r;
}
static ae_res_b ae_res_unbox_b(ae_val v) {
    ae_res_b r; memset(&r, 0, sizeof r); r.err = AE_NULLV;
    if (v.tag == AE_RESULT) { ae_resultobj* o = AS_RESULT(v);
        if (!o->ok) { r.is_err = true; r.err = ae_dup(o->v); ae_drop(v); return r; }
        ae_val inner = ae_dup(o->v); ae_drop(v); v = inner; }
    r.ok = ae_take_bool(v); return r;
}
static ae_res_d ae_res_unbox_d(ae_val v) {
    ae_res_d r; memset(&r, 0, sizeof r); r.err = AE_NULLV;
    if (v.tag == AE_RESULT) { ae_resultobj* o = AS_RESULT(v);
        if (!o->ok) { r.is_err = true; r.err = ae_dup(o->v); ae_drop(v); return r; }
        ae_val inner = ae_dup(o->v); ae_drop(v); v = inner; }
    r.ok = ae_take_dec(v); return r;
}
static ae_res_v ae_res_unbox_v(ae_val v) {
    ae_res_v r; memset(&r, 0, sizeof r); r.err = AE_NULLV;
    if (v.tag == AE_RESULT) { ae_resultobj* o = AS_RESULT(v);
        if (!o->ok) { r.is_err = true; r.err = ae_dup(o->v); ae_drop(v); return r; }
        ae_val inner = ae_dup(o->v); ae_drop(v); v = inner; }
    r.ok = v; return r;
}
static ae_res_n ae_res_unbox_n(ae_val v) {
    ae_res_n r; memset(&r, 0, sizeof r); r.err = AE_NULLV;
    if (v.tag == AE_RESULT) { ae_resultobj* o = AS_RESULT(v);
        if (!o->ok) { r.is_err = true; r.err = ae_dup(o->v); ae_drop(v); return r; }
        ae_val inner = ae_dup(o->v); ae_drop(v); v = inner; }
    r.ok = (ae_drop(v), 0); return r;
}

/* ------------------------------------------------------------------ small numeric helpers */
static inline int64_t ae_shift(int64_t a, int64_t b, int left) {
    if (b < 0) ae_panic("negative shift count");
    if (left) { if (b >= 64) { if (a) ae_panic("Int overflow (Int is 64-bit)"); return 0; }
        int64_t r = (int64_t)((uint64_t)a << b); if ((r >> b) != a) ae_panic("Int overflow (Int is 64-bit)"); return r; }
    return b >= 64 ? (a < 0 ? -1 : 0) : a >> b;
}
static inline double ae_fmod_py(double x, double y) { if (y == 0.0) ae_panic("modulo by zero"); double r = fmod(x, y); if (r != 0 && ((r < 0) != (y < 0))) r += y; return r; }
static ae_val ae_ipow_v(int64_t b, int64_t e) { if (e < 0) return ae_float(pow((double)b, (double)e)); return ae_int(ae_ipow(b, e)); }
static inline int64_t ae_abs_i(int64_t a) { return a < 0 ? ae_sub(0, a) : a; }
static ae_dec ae_dec_abs(ae_dec d) { return ae_dec_neg_p(d) ? ae_dec_neg(d) : d; }
/* Dec.round(places): half away from zero, places clamped to 0..4 */
static ae_dec ae_dec_round_py(ae_dec d, int64_t places) { if (places < 0) places = 0; if (places > 4) places = 4; return ae_dec_round(d, (int)places); }
static ae_dec ae_dec_floordiv(ae_dec x, ae_dec y) {
    ae_val bx = ae_decv(x), by = ae_decv(y);
    ae_val r = ae_v_binop('d', bx, by); ae_dec d = ae_as_dec(r); ae_drop(r); ae_drop(bx); ae_drop(by); return d;
}
/* units % units with Python floor semantics (binary long division on magnitudes) */
static ae_dec ae_dec_mod(ae_dec a, ae_dec b) {
    if (!b.lo && !b.hi) ae_panic("dec128 modulo by zero");
    int na = ae_dec_neg_p(a), nb = ae_dec_neg_p(b);
    ae_dec ma = na ? ae_dec_negate_raw(a) : a, mb = nb ? ae_dec_negate_raw(b) : b;
    uint32_t N[4], D[4], R[5] = {0}; ae_u128_limbs(ma, N); ae_u128_limbs(mb, D);
    for (int bit = 127; bit >= 0; bit--) {
        uint32_t carry = (N[bit >> 5] >> (bit & 31)) & 1;
        for (int i = 0; i < 5; i++) { uint32_t nc = R[i] >> 31; R[i] = (R[i] << 1) | carry; carry = nc; }
        int ge = 1; if (R[4]) ge = 1; else for (int i = 3; i >= 0; i--) { if (R[i] != D[i]) { ge = R[i] > D[i]; break; } }
        if (ge) { int64_t bw = 0; for (int i = 0; i < 5; i++) { int64_t t = (int64_t)R[i] - (i < 4 ? D[i] : 0) - bw; bw = t < 0; R[i] = (uint32_t)t; } }
    }
    ae_dec r; r.lo = (uint64_t)R[0] | ((uint64_t)R[1] << 32); r.hi = (uint64_t)R[2] | ((uint64_t)R[3] << 32);
    if (na) r = ae_dec_negate_raw(r);
    if ((r.lo || r.hi) && na != nb) r = ae_dec_add(r, b);
    return r;
}
static ae_dec ae_dec_pow(ae_dec x, int64_t e) {
    if (e < 0) ae_panic("dec128 ** needs a non-negative Int exponent");
    ae_dec r = ae_dec_int(1); for (int64_t i = 0; i < e; i++) r = ae_dec_mul(r, x); return r;
}
static int64_t ae_dec_to_i64_exact(ae_dec d) { ae_val v = ae_decv(d); int64_t r = ae_v_int(v); ae_drop(v); return r; }
static void ae_math_domain(const char* fn, double x) {
    char m[160]; snprintf(m, sizeof m, "%s(%s): math domain error", fn, ae_f64_str(x)); ae_panic(ae_strn(m, strlen(m)));
}
static double ae_math1_sqrt(double x) { if (x < 0) ae_math_domain("sqrt", x); return sqrt(x); }
static double ae_math1_log(double x) { if (x <= 0) ae_math_domain("log", x); return log(x); }
static double ae_math1_exp(double x) { double r = exp(x); if (isinf(r) && !isinf(x)) { char m[160]; snprintf(m, sizeof m, "exp(%s): math range error", ae_f64_str(x)); ae_panic(ae_strn(m, strlen(m))); } return r; }
static double ae_math1_tanh(double x) { return tanh(x); }
static double ae_math1_sin(double x) { if (isinf(x)) ae_math_domain("sin", x); return sin(x); }
static double ae_math1_cos(double x) { if (isinf(x)) ae_math_domain("cos", x); return cos(x); }
static int64_t ae_floor_int(double x) { if (x != x || isinf(x)) ae_panic("cannot convert nan/inf to Int"); return (int64_t)floor(x); }
static int64_t ae_ceil_int(double x) { if (x != x || isinf(x)) ae_panic("cannot convert nan/inf to Int"); return (int64_t)ceil(x); }
static ae_val ae_v_abs(ae_val x) {
    if (x.tag == AE_INT) return ae_int(ae_abs_i(x.u.i));
    if (x.tag == AE_FLOAT) return ae_float(fabs(x.u.f));
    if (x.tag == AE_DEC) return ae_decv(ae_dec_abs(ae_as_dec(x)));
    ae_type_panic("bad operand type for abs()", x); return AE_NULLV;
}
static ae_val ae_v_round(ae_val x, ae_val nd) {
    if (x.tag == AE_DEC) return ae_decv(ae_dec_round_py(ae_as_dec(x), nd.tag == AE_NULL ? 0 : ae_as_int(nd)));
    if (x.tag == AE_INT) return ae_int(x.u.i);
    if (x.tag == AE_FLOAT) return nd.tag == AE_NULL ? ae_int(ae_round_int(x.u.f)) : ae_float(ae_round_places(x.u.f, ae_as_int(nd)));
    ae_type_panic("round() needs a number", x); return AE_NULLV;
}
static ae_val ae_l_mean(ae_val src) {
    ae_val l = ae_list_from_iter(src);
    if (!AS_LIST(l)->len) { ae_drop(l); ae_panic("mean() of an empty sequence"); }
    ae_val s = ae_l_sum(l); ae_val r = ae_v_binop('/', s, ae_int(AS_LIST(l)->len)); ae_drop(s); ae_drop(l); return r;
}
static ae_val ae_list_copy_items(ae_val src) {
    if (src.tag == AE_LIST) return ae_list_shallow_copy(src);
    return ae_list_from_iter(src);
}
static ae_val ae_list_from_iter_owned(ae_val v) { ae_val l = ae_list_from_iter(v); ae_drop(v); return l; }
static ae_val ae_to_strv_owned(ae_val v) { ae_val s = ae_to_strv(v); ae_drop(v); return s; }
static void ae_yield(void) {
#ifdef _WIN32
    SwitchToThread();
#else
    sched_yield();
#endif
}

/* ------------------------------------------------------------------ destructuring and pattern helpers */
static void ae_unpack(ae_val v, int n, ae_val* out) {        /* borrowed v, owned outputs */
    ae_val* items; int64_t len;
    if (v.tag == AE_LIST) { items = AS_LIST(v)->items; len = AS_LIST(v)->len; }
    else if (v.tag == AE_TUPLE) { items = AS_TUPLE(v)->items; len = AS_TUPLE(v)->n; }
    else if (v.tag == AE_STRUCT) { items = AS_STRUCT(v)->f; len = AS_STRUCT(v)->t->nfields; }
    else { char m[128]; snprintf(m, sizeof m, "cannot unpack %s into %d variables", ae_tag_name(v), n); ae_panic(ae_strn(m, strlen(m))); return; }
    if (len != n) { char m[128]; snprintf(m, sizeof m, "cannot unpack %lld values into %d variables", (long long)len, n); ae_panic(ae_strn(m, strlen(m))); }
    for (int i = 0; i < n; i++) out[i] = ae_dup(items[i]);
}
static bool ae_match_len(ae_val v, int64_t n) {
    if (v.tag == AE_LIST) return AS_LIST(v)->len == n;
    if (v.tag == AE_TUPLE) return AS_TUPLE(v)->n == n;
    return false;
}
static ae_val ae_item_borrow(ae_val v, int64_t i) { return v.tag == AE_LIST ? AS_LIST(v)->items[i] : AS_TUPLE(v)->items[i]; }

/* ------------------------------------------------------------------ dynamic members */
static int ae_field_index(ae_structobj* s, const char* name) {
    for (int i = 0; i < s->t->nfields; i++) if (!strcmp(s->t->fields[i], name)) return i;
    return -1;
}
static void ae_no_member(ae_val v, const char* name) {
    char m[256];
    if (v.tag == AE_STRUCT) snprintf(m, sizeof m, "type '%s' has no field '%s'", AS_STRUCT(v)->t->name, name);
    else if (v.tag == AE_NULL) snprintf(m, sizeof m, "cannot access '.%s' on null", name);
    else snprintf(m, sizeof m, "value of type %s has no member '%s'", ae_tag_name(v), name);
    ae_panic(ae_strn(m, strlen(m)));
}
static ae_val ae_tensor_member(ae_val v, const char* name, int* found);
static ae_val ae_py_getattr(ae_val obj, const char* name);
static int ae_sock_member(ae_val v, const char* name, ae_val* out);
static ae_val ae_sock_method(ae_val v, const char* name, int argc, ae_val* argv, int* handled);
static void ae_py_setattr(ae_val obj, const char* name, ae_val v);
static ae_val ae_py_call_attr(ae_val obj, const char* name, int argc, ae_val* argv, int nkw, const char* const* kwn, ae_val* kwv);
static ae_val ae_tensor_method(ae_val v, const char* name, int argc, ae_val* argv, int* handled);
static ae_val ae_get_member(ae_val v, const char* name) {      /* borrowed in, owned out */
    if (v.tag == AE_STRUCT) { int i = ae_field_index(AS_STRUCT(v), name); if (i >= 0) return ae_dup(AS_STRUCT(v)->f[i]); }
    if (!strcmp(name, "len") && (v.tag == AE_STR || v.tag == AE_LIST || v.tag == AE_MAP || v.tag == AE_TUPLE || v.tag == AE_RANGE)) return ae_int(ae_v_len(v));
    if (v.tag == AE_RESULT) { if (!strcmp(name, "ok")) return ae_bool(AS_RESULT(v)->ok); if (!strcmp(name, "value")) return ae_dup(AS_RESULT(v)->v); }
    if (v.tag == AE_CHAN) { if (!strcmp(name, "closed")) return ae_bool(AS_CHAN(v)->closed); if (!strcmp(name, "capacity")) return ae_int(AS_CHAN(v)->cap); }
    if (v.tag == AE_TASK && !strcmp(name, "done")) return ae_bool(((ae_taskobj*)v.u.o)->done);
    if (v.tag == AE_TENSOR) { int found; ae_val r = ae_tensor_member(v, name, &found); if (found) return r; }
    if (v.tag == AE_PYOBJ) return ae_py_getattr(v, name);
    if (v.tag == AE_SOCK) { ae_val r; if (ae_sock_member(v, name, &r)) return r; }
    ae_no_member(v, name); return AE_NULLV;
}
static ae_val* ae_member_slot(ae_val* slot, const char* name) {
    ae_make_unique(slot);
    if (slot->tag == AE_STRUCT) { int i = ae_field_index(AS_STRUCT(*slot), name); if (i >= 0) return &AS_STRUCT(*slot)->f[i]; }
    ae_no_member(*slot, name); return NULL;
}
static void ae_set_member(ae_val* slot, const char* name, ae_val v) {
    if (slot->tag == AE_PYOBJ) { ae_py_setattr(*slot, name, v); ae_drop(v); return; }
    if (slot->tag != AE_STRUCT) { ae_drop(v); char m[160]; snprintf(m, sizeof m, "cannot set field '%s' on %s", name, ae_tag_name(*slot)); ae_panic(ae_strn(m, strlen(m))); }
    ae_val* f = ae_member_slot(slot, name); AE_SET(*f, v);
}
static ae_val* ae_list_slot(ae_val l, ae_val k) { ae_listobj* o = ae_list_of(l); return &o->items[ae_norm_index(ae_as_int(k), o->len, "list")]; }
static ae_val* ae_index_slot(ae_val* slot, ae_val k) {
    ae_make_unique(slot);
    if (slot->tag == AE_LIST) return ae_list_slot(*slot, k);
    if (slot->tag == AE_MAP) {
        ae_val* v = ae_map_lookup(*slot, k);
        if (!v) { ae_val r = ae_reprv(k); char m[300]; snprintf(m, sizeof m, "key %s not found in Map", AS_STR(r)->data); ae_drop(r); ae_panic(ae_strn(m, strlen(m))); }
        return v;
    }
    char m[128]; snprintf(m, sizeof m, "cannot assign by index into %s", ae_tag_name(*slot)); ae_panic(ae_strn(m, strlen(m))); return NULL;
}
static ae_val ae_map_of(ae_val pairs) {
    ae_val m = ae_map_newv();
    if (pairs.tag != AE_NULL) {
        ae_iter it = ae_iter_new(pairs); ae_val x;
        while (ae_iter_next(&it, &x)) { ae_val kv[2]; ae_unpack(x, 2, kv); ae_drop(x); ae_map_put(m, kv[0], kv[1]); }
        ae_drop(pairs);
    }
    return m;
}

/* ------------------------------------------------------------------ struct field checks (aether/builtins.py check_field) */
static ae_val ae_field_fail(ae_val v, const char* msg) { ae_drop(v); ae_panic(msg); return AE_NULLV; }
static ae_val ae_check_str_field(ae_val v, const char* sname, const char* fname, int64_t size) {
    char m[512];
    if (v.tag != AE_STR) { snprintf(m, sizeof m, "field '%s' of %s expects Str, got %s", fname, sname, ae_tag_name(v)); return ae_field_fail(v, ae_strn(m, strlen(m))); }
    if (size >= 0 && ae_str_cps(v) > size) {
        ae_val r = ae_reprv(v); char* q = AS_STR(r)->data; size_t ql = strlen(q); if (ql >= 2) { q[0] = '\''; q[ql - 1] = '\''; }
        snprintf(m, sizeof m, "field '%s' of %s is Str[%lld] (fixed-size inline string) but got %lld characters: %s",
                 fname, sname, (long long)size, (long long)ae_str_cps(v), q);
        ae_drop(r); return ae_field_fail(v, ae_strn(m, strlen(m)));
    }
    return v;
}
static ae_val ae_check_int_field(ae_val v, const char* sname, const char* fname, const char* tname, int64_t lo, int64_t hi) {
    char m[256];
    if (v.tag != AE_INT) { snprintf(m, sizeof m, "field '%s' of %s expects %s, got %s", fname, sname, tname, ae_tag_name(v)); return ae_field_fail(v, ae_strn(m, strlen(m))); }
    if (v.u.i < lo || v.u.i > hi) { snprintf(m, sizeof m, "value %lld out of range for field '%s' (%s)", (long long)v.u.i, fname, tname); return ae_field_fail(v, ae_strn(m, strlen(m))); }
    return v;
}
static ae_val ae_check_dec_field(ae_val v, const char* sname, const char* fname) {
    if (v.tag == AE_DEC) return v;
    if (v.tag == AE_INT) return ae_decv(ae_dec_int(v.u.i));
    char m[256]; snprintf(m, sizeof m, "field '%s' of %s is dec128; got %s (Float never converts implicitly to exact decimal)", fname, sname, ae_tag_name(v));
    return ae_field_fail(v, ae_strn(m, strlen(m)));
}
static ae_val ae_check_float_field(ae_val v, const char* sname, const char* fname, const char* tname, int mode) {
    if (v.tag != AE_INT && v.tag != AE_FLOAT) { char m[256]; snprintf(m, sizeof m, "field '%s' of %s expects %s, got %s", fname, sname, tname, ae_tag_name(v)); return ae_field_fail(v, ae_strn(m, strlen(m))); }
    double f = ae_as_float(v);
    if (mode == 1 || mode == 3) f = ae_f32(f); else if (mode == 2) f = ae_f16(f);
    return ae_float(f);
}
static ae_val ae_check_tag_field(ae_val v, uint32_t tag, const char* sname, const char* fname, const char* tname) {
    if (v.tag != tag) { char m[256]; snprintf(m, sizeof m, "field '%s' of %s expects %s, got %s", fname, sname, tname, ae_tag_name(v)); return ae_field_fail(v, ae_strn(m, strlen(m))); }
    return v;
}

/* ------------------------------------------------------------------ format specs (Python's mini-language, as the AVM uses format()) */
typedef struct { char fill; char align; char sign; int alt, zero, width, prec; char grouping; char type; } ae_fspec;
static void ae_bad_spec(const char* spec, const char* why) {
    char m[256]; snprintf(m, sizeof m, "bad format spec '%s': %s", spec, why); ae_panic(ae_strn(m, strlen(m)));
}
static ae_fspec ae_parse_spec(const char* s) {
    ae_fspec f; memset(&f, 0, sizeof f); f.fill = ' '; f.prec = -1; f.sign = '-';
    const char* p = s;
    if (p[0] && p[1] && strchr("<>=^", p[1])) { f.fill = p[0]; f.align = p[1]; p += 2; }
    else if (p[0] && strchr("<>=^", p[0])) { f.align = p[0]; p++; }
    if (*p == '+' || *p == '-' || *p == ' ') f.sign = *p++;
    if (*p == 'z') p++;
    if (*p == '#') { f.alt = 1; p++; }
    if (*p == '0') { f.zero = 1; if (!f.align) { f.fill = '0'; f.align = '='; } p++; }
    while (isdigit((unsigned char)*p)) f.width = f.width * 10 + (*p++ - '0');
    if (*p == ',' || *p == '_') f.grouping = *p++;
    if (*p == '.') { p++; if (!isdigit((unsigned char)*p)) ae_bad_spec(s, "Format specifier missing precision"); f.prec = 0; while (isdigit((unsigned char)*p)) f.prec = f.prec * 10 + (*p++ - '0'); }
    if (*p) f.type = *p++;
    if (*p) ae_bad_spec(s, "Invalid format specifier");
    return f;
}
static void ae_group_digits(ae_buf* out, const char* digits, int64_t n, char sep, int every) {
    for (int64_t i = 0; i < n; i++) { if (sep && i && (n - i) % every == 0) ae_buf_put(out, &sep, 1); ae_buf_put(out, digits + i, 1); }
}
/* pad body (sign/prefix part first for '=' alignment) */
static void ae_pad(ae_buf* out, ae_fspec* f, const char* signpart, const char* body, char default_align) {
    int64_t sl = (int64_t)strlen(signpart), bl = ae_utf8_count(body, (int64_t)strlen(body)), total = sl + bl;
    char align = f->align ? f->align : default_align;
    int64_t pad = f->width > total ? f->width - total : 0;
    char fill[8]; int fl = 1; fill[0] = f->fill; fill[1] = 0;
    if (align == '=') { ae_buf_puts(out, signpart); for (int64_t i = 0; i < pad; i++) ae_buf_put(out, fill, fl); ae_buf_puts(out, body); return; }
    int64_t left = align == '>' ? pad : align == '^' ? pad / 2 : 0, right = pad - left;
    for (int64_t i = 0; i < left; i++) ae_buf_put(out, fill, fl);
    ae_buf_puts(out, signpart); ae_buf_puts(out, body);
    for (int64_t i = 0; i < right; i++) ae_buf_put(out, fill, fl);
}
static void ae_format_int(ae_buf* out, int64_t v, ae_fspec* f, const char* spec) {
    char t = f->type ? f->type : 'd';
    if (strchr("eEfFgG%", t)) { /* Python converts to float */ ae_fspec g = *f; (void)g; }
    if (t == 'c') { char b[8] = {0}; uint32_t c = (uint32_t)v; if (c < 0x80) b[0] = (char)c; else if (c < 0x800) { b[0] = 0xC0 | (c >> 6); b[1] = 0x80 | (c & 63); }
        else if (c < 0x10000) { b[0] = 0xE0 | (c >> 12); b[1] = 0x80 | ((c >> 6) & 63); b[2] = 0x80 | (c & 63); }
        else { b[0] = 0xF0 | (c >> 18); b[1] = 0x80 | ((c >> 12) & 63); b[2] = 0x80 | ((c >> 6) & 63); b[3] = 0x80 | (c & 63); }
        ae_pad(out, f, "", b, '<'); return; }
    int base = t == 'b' ? 2 : t == 'o' ? 8 : (t == 'x' || t == 'X') ? 16 : 10;
    if (!strchr("bodxXn", t)) ae_bad_spec(spec, "Unknown format code for object of type 'int'");
    uint64_t m = v < 0 ? (uint64_t)0 - (uint64_t)v : (uint64_t)v;
    char digits[80]; int n = 0;
    do { int d = (int)(m % base); digits[n++] = (char)(d < 10 ? '0' + d : (t == 'X' ? 'A' : 'a') + d - 10); m /= base; } while (m);
    char rev[80]; for (int i = 0; i < n; i++) rev[i] = digits[n - 1 - i]; rev[n] = 0;
    char signpart[8] = {0}; int sp = 0;
    if (v < 0) signpart[sp++] = '-'; else if (f->sign == '+') signpart[sp++] = '+'; else if (f->sign == ' ') signpart[sp++] = ' ';
    if (f->alt && base != 10) { signpart[sp++] = '0'; signpart[sp++] = base == 2 ? 'b' : base == 8 ? 'o' : (t == 'X' ? 'X' : 'x'); }
    ae_buf body = {0};
    char sep = f->grouping;
    if (f->zero && f->align == '=' && f->width && sep) {
        /* zero padding participates in grouping, as in Python */
        int every = base == 10 ? 3 : 4; int64_t want = f->width - sp; int64_t nd = n;
        while (nd + (nd - 1) / every < want) nd++;
        char* z = (char*)malloc(nd + 1); memset(z, '0', nd - n); memcpy(z + nd - n, rev, n); z[nd] = 0;
        ae_group_digits(&body, z, nd, sep, every); free(z);
    } else ae_group_digits(&body, rev, n, sep, base == 10 ? 3 : 4);
    if (!body.p) ae_buf_put(&body, "", 0);
    ae_pad(out, f, signpart, body.p, '>'); free(body.p);
}
static void ae_format_float(ae_buf* out, double v, ae_fspec* f, const char* spec) {
    char t = f->type; char buf[512]; int prec = f->prec;
    if (t && !strchr("eEfFgGn%", t)) ae_bad_spec(spec, "Unknown format code for object of type 'float'");
    int neg = signbit(v) && !(v != v); double a = fabs(v);
    if (t == '%') { a *= 100; }
    if (a != a || isinf(a)) {
        snprintf(buf, sizeof buf, "%s", a != a ? "nan" : "inf");
        if (t && strchr("EFG", t)) for (char* c = buf; *c; c++) *c = (char)toupper((unsigned char)*c);
        if (t == '%') strcat(buf, "%");
    } else if (!t) {
        if (prec < 0) { snprintf(buf, sizeof buf, "%s", ae_f64_str(a)); }
        else { snprintf(buf, sizeof buf, f->alt ? "%#.*g" : "%.*g", prec ? prec : 1, a);
               if (!strchr(buf, '.') && !strchr(buf, 'e')) strcat(buf, ".0"); }
    } else if (t == 'f' || t == 'F' || t == '%') snprintf(buf, sizeof buf, f->alt ? "%#.*f" : "%.*f", prec < 0 ? 6 : prec, a);
    else if (t == 'e' || t == 'E') snprintf(buf, sizeof buf, f->alt ? (t == 'e' ? "%#.*e" : "%#.*E") : (t == 'e' ? "%.*e" : "%.*E"), prec < 0 ? 6 : prec, a);
    else snprintf(buf, sizeof buf, f->alt ? (t == 'G' ? "%#.*G" : "%#.*g") : (t == 'G' ? "%.*G" : "%.*g"), prec < 0 ? 6 : (prec ? prec : 1), a);
    if (t == '%' && !(a != a || isinf(a))) strcat(buf, "%");
    char signpart[4] = {0};
    if (neg) signpart[0] = '-'; else if (f->sign == '+') signpart[0] = '+'; else if (f->sign == ' ') signpart[0] = ' ';
    ae_buf body = {0};
    if (f->grouping) {
        char* dot = buf; while (*dot && isdigit((unsigned char)*dot)) dot++;
        int64_t nint = dot - buf;
        if (f->zero && f->align == '=' && f->width) {
            int64_t rest = (int64_t)strlen(dot), want = f->width - (int64_t)strlen(signpart) - rest, nd = nint;
            while (nd + (nd - 1) / 3 < want) nd++;
            char* z = (char*)malloc(nd + 1); memset(z, '0', nd - nint); memcpy(z + nd - nint, buf, nint); z[nd] = 0;
            ae_group_digits(&body, z, nd, f->grouping, 3); free(z);
        } else ae_group_digits(&body, buf, nint, f->grouping, 3);
        ae_buf_puts(&body, dot);
    } else ae_buf_puts(&body, buf);
    ae_pad(out, f, signpart, body.p, '>'); free(body.p);
}
static void ae_format_dec(ae_buf* out, ae_dec d, ae_fspec* f, const char* spec) {
    char t = f->type;
    if (t && t != 'f' && t != 'F') { ae_format_float(out, ae_dec_to_f64(d), f, spec); return; }
    int neg = ae_dec_neg_p(d); ae_dec m = neg ? ae_dec_negate_raw(d) : d;
    char body0[96];
    if (f->prec < 0) { const char* s = ae_dec_str(m); snprintf(body0, sizeof body0, "%s", s); }
    else {
        /* quantize to prec places, ROUND_HALF_EVEN (Python's decimal default context) */
        uint32_t L[5] = {0}; ae_u128_limbs(m, L); int p = f->prec;
        if (p < 4) {
            uint32_t q = 1; for (int i = p; i < 4; i++) q *= 10;
            uint32_t r = ae_limbs_divsmall(L, 4, q);
            if (2 * (uint64_t)r > q || (2 * (uint64_t)r == q && (L[0] & 1))) ae_limbs_addsmall(L, 5, 1);
        }
        /* digits of the scaled integer */
        char dg[80]; int n = 0; uint32_t W[5]; memcpy(W, L, sizeof W);
        do { dg[n++] = (char)('0' + ae_limbs_divsmall(W, 5, 10)); } while (W[0] | W[1] | W[2] | W[3] | W[4]);
        int scale = p < 4 ? p : 4; int zeros = p > 4 ? p - 4 : 0;
        while (n <= scale) dg[n++] = '0';
        int o = 0; for (int i = n - 1; i >= scale; i--) body0[o++] = dg[i];
        if (p > 0) { body0[o++] = '.'; for (int i = scale - 1; i >= 0; i--) body0[o++] = dg[i]; for (int z = 0; z < zeros; z++) body0[o++] = '0'; }
        body0[o] = 0;
        /* Python keeps the sign of a negative Decimal that rounds to zero (-0.00) */
    }
    char signpart[4] = {0};
    if (neg) signpart[0] = '-'; else if (f->sign == '+') signpart[0] = '+'; else if (f->sign == ' ') signpart[0] = ' ';
    ae_buf body = {0};
    if (f->grouping) { char* dot = body0; while (*dot && isdigit((unsigned char)*dot)) dot++; ae_group_digits(&body, body0, dot - body0, f->grouping, 3); ae_buf_puts(&body, dot); }
    else ae_buf_puts(&body, body0);
    ae_pad(out, f, signpart, body.p, '>'); free(body.p);
}
static void ae_format_into(ae_buf* out, ae_val v, const char* spec) {
    if (!*spec) { ae_repr_into(out, v, 0, 1); if (v.tag == AE_BOOL) { out->n -= v.u.b ? 4 : 5; ae_buf_puts(out, v.u.b ? "True" : "False"); } return; }
    ae_fspec f = ae_parse_spec(spec);
    switch (v.tag) {
    case AE_INT: if (f.type && strchr("eEfFgG%", f.type)) ae_format_float(out, (double)v.u.i, &f, spec); else ae_format_int(out, v.u.i, &f, spec); return;
    case AE_BOOL: if (!f.type) { ae_buf b = {0}; ae_buf_puts(&b, v.u.b ? "True" : "False"); ae_pad(out, &f, "", b.p, '<'); free(b.p); }
                  else ae_format_int(out, v.u.b, &f, spec); return;
    case AE_FLOAT: ae_format_float(out, v.u.f, &f, spec); return;
    case AE_DEC: ae_format_dec(out, ((ae_decbox*)v.u.o)->d, &f, spec); return;
    case AE_STR: {
        if (f.type && f.type != 's') ae_bad_spec(spec, "Unknown format code for object of type 'str'");
        if (f.sign != '-' || f.align == '=') ae_bad_spec(spec, "Sign not allowed in string format specifier");
        const char* s = AS_STR(v)->data; int64_t n = AS_STR(v)->len;
        if (f.prec >= 0) n = ae_cp_offset(s, n, f.prec);
        char* tmp = (char*)malloc(n + 1); memcpy(tmp, s, n); tmp[n] = 0;
        ae_pad(out, &f, "", tmp, '<'); free(tmp); return; }
    default: {
        ae_val r = ae_to_strv(v);
        if (f.type) ae_bad_spec(spec, "unsupported format string passed to value");
        ae_pad(out, &f, "", AS_STR(r)->data, '<'); ae_drop(r); return; }
    }
}

/* ------------------------------------------------------------------ hash() : BLAKE2b-64 of the repr, like the AVM */
static const uint64_t ae_b2_iv[8] = {0x6a09e667f3bcc908ULL, 0xbb67ae8584caa73bULL, 0x3c6ef372fe94f82bULL, 0xa54ff53a5f1d36f1ULL,
                                     0x510e527fade682d1ULL, 0x9b05688c2b3e6c1fULL, 0x1f83d9abfb41bd6bULL, 0x5be0cd19137e2179ULL};
static const uint8_t ae_b2_sigma[12][16] = {
    {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15},{14,10,4,8,9,15,13,6,1,12,0,2,11,7,5,3},{11,8,12,0,5,2,15,13,10,14,3,6,7,1,9,4},
    {7,9,3,1,13,12,11,14,2,6,5,10,4,0,15,8},{9,0,5,7,2,4,10,15,14,1,11,12,6,8,3,13},{2,12,6,10,0,11,8,3,4,13,7,5,15,14,1,9},
    {12,5,1,15,14,13,4,10,0,7,6,3,9,2,8,11},{13,11,7,14,12,1,3,9,5,0,15,4,8,6,2,10},{6,15,14,9,11,3,0,8,12,2,13,7,1,4,10,5},
    {10,2,8,4,7,6,1,5,15,11,9,14,3,12,13,0},{0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15},{14,10,4,8,9,15,13,6,1,12,0,2,11,7,5,3}};
#define AE_ROTR64(x, n) (((x) >> (n)) | ((x) << (64 - (n))))
static void ae_b2_compress(uint64_t h[8], const uint8_t blk[128], uint64_t t, int last) {
    uint64_t m[16], v[16];
    for (int i = 0; i < 16; i++) { uint64_t w = 0; for (int k = 7; k >= 0; k--) w = (w << 8) | blk[i * 8 + k]; m[i] = w; }
    for (int i = 0; i < 8; i++) { v[i] = h[i]; v[i + 8] = ae_b2_iv[i]; }
    v[12] ^= t; if (last) v[14] = ~v[14];
#define AE_G(a, b, c, d, x, y) do { v[a] = v[a] + v[b] + x; v[d] = AE_ROTR64(v[d] ^ v[a], 32); v[c] = v[c] + v[d]; v[b] = AE_ROTR64(v[b] ^ v[c], 24); \
    v[a] = v[a] + v[b] + y; v[d] = AE_ROTR64(v[d] ^ v[a], 16); v[c] = v[c] + v[d]; v[b] = AE_ROTR64(v[b] ^ v[c], 63); } while (0)
    for (int r = 0; r < 12; r++) { const uint8_t* s = ae_b2_sigma[r];
        AE_G(0, 4, 8, 12, m[s[0]], m[s[1]]); AE_G(1, 5, 9, 13, m[s[2]], m[s[3]]); AE_G(2, 6, 10, 14, m[s[4]], m[s[5]]); AE_G(3, 7, 11, 15, m[s[6]], m[s[7]]);
        AE_G(0, 5, 10, 15, m[s[8]], m[s[9]]); AE_G(1, 6, 11, 12, m[s[10]], m[s[11]]); AE_G(2, 7, 8, 13, m[s[12]], m[s[13]]); AE_G(3, 4, 9, 14, m[s[14]], m[s[15]]); }
#undef AE_G
    for (int i = 0; i < 8; i++) h[i] ^= v[i] ^ v[i + 8];
}
static ae_val ae_hash_hex(ae_val v) {
    ae_val r = ae_reprv(v); const uint8_t* p = (const uint8_t*)AS_STR(r)->data; int64_t n = AS_STR(r)->len;
    uint64_t h[8]; for (int i = 0; i < 8; i++) h[i] = ae_b2_iv[i]; h[0] ^= 0x01010000ULL ^ 8;     /* digest_size = 8 */
    uint8_t blk[128]; int64_t off = 0;
    while (n - off > 128) { memcpy(blk, p + off, 128); off += 128; ae_b2_compress(h, blk, (uint64_t)off, 0); }
    memset(blk, 0, 128); memcpy(blk, p + off, n - off); ae_b2_compress(h, blk, (uint64_t)n, 1);
    char hex[17]; for (int i = 0; i < 8; i++) snprintf(hex + 2 * i, 3, "%02x", (unsigned)((h[0] >> (8 * i)) & 0xff));
    ae_drop(r); return ae_strv(hex);
}
static ae_val ae_uuid4(void) {
    uint64_t hi = ae_getrandbits(64), lo = ae_getrandbits(64);
    /* random.getrandbits(128) -> UUID(int=..., version=4): low word first */
    uint8_t b[16]; for (int i = 0; i < 8; i++) { b[i] = (uint8_t)(hi >> (56 - 8 * i)); b[8 + i] = (uint8_t)(lo >> (56 - 8 * i)); }
    { uint64_t t = hi; hi = lo; lo = t; for (int i = 0; i < 8; i++) { b[i] = (uint8_t)(hi >> (56 - 8 * i)); b[8 + i] = (uint8_t)(lo >> (56 - 8 * i)); } }
    b[6] = (b[6] & 0x0f) | 0x40; b[8] = (b[8] & 0x3f) | 0x80;
    char s[40]; snprintf(s, sizeof s, "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
                         b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
    return ae_strv(s);
}

/* ------------------------------------------------------------------ tasks: spawn on an OS thread, join for the result */
typedef struct { ae_val f; int argc; ae_val argv[]; } ae_spawn_args;
typedef struct { ae_taskobj* task; ae_spawn_args* a; } ae_spawn_start;
/* runs on a fiber (or an OS thread on targets without fibers) */
static void ae_task_run(void* p) {
    ae_spawn_start* s = (ae_spawn_start*)p;
    ae_taskobj* t = s->task;
    ae_val r = ae_call(s->a->f, s->a->argc, s->a->argv);
    ae_drop(s->a->f); free(s->a); free(s);
    ae_lock(&t->m);
    t->result = r; t->done = 1;
    ae_waiter* w;
    while ((w = t->waiters) != NULL) { t->waiters = w->next; ae_waiter_wake(w, 1); }
    ae_unlock(&t->m);
    ae_drop(ae_obj_val(t, AE_TASK));          /* the task's own reference */
}
static ae_val ae_spawn(ae_spawn_args* a) {
    ae_taskobj* t = (ae_taskobj*)ae_new_obj(sizeof *t, AE_TASK); t->result = AE_NULLV; t->done = 0; t->panic = NULL;
    ae_mutex_init(&t->m); t->waiters = NULL;
    t->h.rc = 2;                               /* the caller's reference and the running task's */
    ae_spawn_start* s = (ae_spawn_start*)malloc(sizeof *s); s->task = t; s->a = a;
#if defined(AE_NO_FIBERS)
    t->th = ae_thread_spawn(ae_task_run, s);
    t->h.flags |= 2;                           /* OS thread handle not yet joined */
#else
    ae_go(ae_task_run, s);
#endif
    return ae_obj_val(t, AE_TASK);
}
static ae_val ae_task_join(ae_val tv) {
    if (tv.tag != AE_TASK) ae_type_panic("join() needs a Task", tv);
    ae_taskobj* t = (ae_taskobj*)tv.u.o;
    ae_lock(&t->m);
    if (!t->done) {
        ae_waiter w; ae_waiter_init(&w, NULL);
        w.next = t->waiters; t->waiters = &w;
        ae_waiter_wait(&w, &t->m);
    } else ae_unlock(&t->m);
#if defined(AE_NO_FIBERS)
    if (t->h.flags & 2) { ae_thread_join(t->th); t->h.flags &= ~2u; }
#endif
    return ae_dup(t->result);
}
/* parallel for: first error wins */
typedef struct { ae_mutex m; int err; ae_val errv; } ae_verrslot;
static void ae_verrslot_init(ae_verrslot* e) { ae_mutex_init(&e->m); e->err = 0; e->errv = AE_NULLV; }
static void ae_errslot_set_v(ae_verrslot* e, ae_val v) { ae_lock(&e->m); if (!e->err) { e->err = 1; e->errv = v; } else ae_drop(v); ae_unlock(&e->m); }

/* ------------------------------------------------------------------ dynamic method dispatch */
static void ae_no_method(ae_val recv, const char* name) {
    char m[200]; snprintf(m, sizeof m, "no method '%s' on value of type %s", name, ae_tag_name(recv)); ae_panic(ae_strn(m, strlen(m)));
}
static void ae_argc_check(int argc, int lo, int hi, const char* name) {
    if (argc < lo || argc > hi) { char m[160]; snprintf(m, sizeof m, "%s() takes %d argument(s), %d given", name, lo, argc); ae_panic(ae_strn(m, strlen(m))); }
}
#define ARG(i) (argv[i])
#define DROPARGS() do { for (int __i = 0; __i < argc; __i++) ae_drop(argv[__i]); } while (0)
#define M(n) (!strcmp(name, n))
static void ae_ptr_write_volatile(ae_val p, int64_t x);   /* below (MMIO) */
static int64_t ae_ptr_read_volatile(ae_val p);
static ae_val ae_ptr_offset(ae_val p, int64_t n);

/* chan.map(f) / chan.filter(p) on a channel whose type is only known at run time: a fiber pumps the input
   through f into a new channel (capacity 64) that is closed once the input is closed and drained -- the
   reference compiler's effect-polymorphic rewrite (aether/effectpoly.py), done at run time */
static ae_val ae_stream_pump(ae_closure* self, int argc, ae_val* argv) {
    for (int i = 0; i < argc; i++) ae_drop(argv[i]);
    ae_val src = self->free[0], f = self->free[1], out = self->free[2];
    bool keep = self->free[3].u.b;
    ae_iter it = ae_iter_new(src); ae_val x;
    while (ae_iter_next(&it, &x)) {
        ae_val a[1] = {ae_dup(x)};
        ae_val r = ae_call(f, 1, a);
        if (keep) {
            if (r.tag != AE_BOOL) ae_type_panic("filter predicate must return Bool", r);
            if (r.u.b) ae_chan_send_val(out, x); else ae_drop(x);
        } else {
            ae_drop(x);
            ae_chan_send_val(out, r);
        }
    }
    ae_chan_close(AS_CHAN(out));
    return AE_NULLV;
}
static ae_val ae_chan_stream(ae_val src, ae_val f, bool keep) {
    ae_val out = ae_chan_newv(64);
    ae_val c = ae_closure_new(ae_stream_pump, "__aether_stream_pump", 4);
    ae_closure* cl = (ae_closure*)c.u.o;
    cl->free[0] = ae_dup(src); cl->free[1] = ae_dup(f); cl->free[2] = ae_dup(out); cl->free[3] = ae_bool(keep);
    ae_spawn_args* sa = (ae_spawn_args*)malloc(sizeof(ae_spawn_args) + sizeof(ae_val));
    sa->f = c; sa->argc = 0;
    ae_drop(ae_spawn(sa));
    return out;
}

/* receiver borrowed, arguments owned, result owned */
static ae_val ae_call_method(ae_val recv, const char* name, int argc, ae_val* argv, ae_val key, bool rev) {
    ae_val r = AE_NULLV;
    if (recv.tag == AE_PYOBJ) { ae_drop(key); return ae_py_call_attr(recv, name, argc, argv, 0, NULL, NULL); }
    if (recv.tag == AE_SOCK) {
        int handled;
        r = ae_sock_method(recv, name, argc, argv, &handled);
        if (!handled) ae_no_method(recv, name);
        for (int i = 0; i < argc; i++) ae_drop(argv[i]);
        ae_drop(key);
        return r;
    }
    if (recv.tag == AE_TENSOR) {
        int handled;
        r = ae_tensor_method(recv, name, argc, argv, &handled);
        if (!handled) ae_no_method(recv, name);
        for (int i = 0; i < argc; i++) ae_drop(argv[i]);
        ae_drop(key);
        return r;
    }
    switch (recv.tag) {
    case AE_STR:
        if (M("len")) r = ae_int(ae_str_cps(recv));
        else if (M("upper")) r = ae_s_upper(recv);
        else if (M("lower")) r = ae_s_lower(recv);
        else if (M("strip") || M("trim")) r = ae_s_strip(recv);
        else if (M("split")) r = ae_s_split(recv, argc ? ARG(0) : AE_NULLV);
        else if (M("replace")) { ae_argc_check(argc, 2, 2, "replace"); r = ae_s_replace(recv, ARG(0), ARG(1)); }
        else if (M("contains")) r = ae_bool(ae_s_contains(recv, ARG(0)));
        else if (M("starts_with")) r = ae_bool(ae_s_starts(recv, ARG(0)));
        else if (M("ends_with")) r = ae_bool(ae_s_ends(recv, ARG(0)));
        else if (M("find")) r = ae_int(ae_s_find(recv, ARG(0)));
        else if (M("join")) r = ae_s_join(recv, ARG(0));
        else if (M("chars")) r = ae_s_chars(recv);
        else if (M("bytes")) r = ae_s_bytes(recv);
        else if (M("c_str")) r = ae_dup(recv);
        else if (M("to_int")) r = ae_int(ae_s_to_int(recv));
        else if (M("to_float")) r = ae_float(ae_s_to_float(recv));
        else if (M("to_dec")) r = ae_decv(ae_s_to_dec(recv));
        else if (M("repeat")) r = ae_str_repeat(recv, ae_as_int(ARG(0)));
        else if (M("is_empty")) r = ae_bool(AS_STR(recv)->len == 0);
        else if (M("lines")) r = ae_s_lines(recv);
        else if (M("reversed")) r = ae_s_reversed(recv);
        else if (M("count")) r = ae_int(ae_s_count(recv, ARG(0)));
        else ae_no_method(recv, name);
        break;
    case AE_LIST: {
        ae_listobj* l = AS_LIST(recv);
        if (M("len")) r = ae_int(l->len);
        else if (M("contains")) r = ae_bool(ae_v_in(ARG(0), recv));
        else if (M("index_of")) r = ae_int(ae_l_index_of(recv, ARG(0)));
        else if (M("map")) r = ae_l_map(recv, ARG(0));
        else if (M("filter")) r = ae_l_filter(recv, ARG(0));
        else if (M("each")) { ae_l_each(recv, ARG(0)); }
        else if (M("reduce")) r = argc == 2 ? ae_l_reduce(recv, 1, ARG(0), ARG(1)) : ae_l_reduce(recv, 0, AE_NULLV, ARG(0));
        else if (M("find")) r = ae_l_find(recv, ARG(0));
        else if (M("any")) r = ae_bool(ae_l_count_pred(recv, argc ? ARG(0) : AE_NULLV, 1));
        else if (M("all")) r = ae_bool(ae_l_count_pred(recv, argc ? ARG(0) : AE_NULLV, 2));
        else if (M("count")) r = ae_int(ae_l_count_pred(recv, argc ? ARG(0) : AE_NULLV, 0));
        else if (M("sum")) r = ae_l_sum(recv);
        else if (M("min")) r = ae_l_minmax(recv, 0);
        else if (M("max")) r = ae_l_minmax(recv, 1);
        else if (M("sorted")) r = ae_l_sorted(recv, argc ? ARG(0) : key, rev);
        else if (M("reversed")) r = ae_l_reversed(recv);
        else if (M("join")) r = ae_s_join(argc ? ARG(0) : ae_str_lit("", 0), recv);
        else if (M("first")) r = l->len ? ae_dup(l->items[0]) : AE_NULLV;
        else if (M("last")) r = l->len ? ae_dup(l->items[l->len - 1]) : AE_NULLV;
        else if (M("is_empty")) r = ae_bool(l->len == 0);
        else if (M("enumerate")) r = ae_l_enumerate(recv);
        else if (M("zip")) r = ae_l_zip(recv, ARG(0));
        else if (M("copy")) r = ae_list_shallow_copy(recv);
        else if (M("take")) r = ae_l_take(recv, ae_as_int(ARG(0)));
        else if (M("skip")) r = ae_l_skip(recv, ae_as_int(ARG(0)));
        else if (M("unique")) r = ae_l_unique(recv);
        else if (M("get")) r = ae_l_get(recv, ARG(0), argc > 1 ? ARG(1) : AE_NULLV);
        else if (M("flat_map")) r = ae_l_flat_map(recv, ARG(0));
        else ae_no_method(recv, name);
        break; }
    case AE_MAP:
        if (M("len")) r = ae_int(AS_MAP(recv)->count);
        else if (M("get")) r = ae_m_get(recv, ARG(0), argc > 1 ? ARG(1) : AE_NULLV);
        else if (M("has") || M("contains")) r = ae_bool(ae_map_lookup(recv, ARG(0)) != NULL);
        else if (M("keys")) r = ae_m_keys(recv);
        else if (M("values")) r = ae_m_values(recv);
        else if (M("items")) r = ae_m_items(recv);
        else if (M("is_empty")) r = ae_bool(AS_MAP(recv)->count == 0);
        else if (M("copy")) r = ae_map_shallow_copy(recv);
        else ae_no_method(recv, name);
        break;
    case AE_RESULT: {
        ae_resultobj* o = AS_RESULT(recv);
        if (M("is_ok")) r = ae_bool(o->ok);
        else if (M("is_err")) r = ae_bool(!o->ok);
        else if (M("unwrap")) r = ae_r_unwrap(recv);
        else if (M("unwrap_or")) r = o->ok ? ae_dup(o->v) : ae_dup(ARG(0));
        else if (M("unwrap_err")) { if (o->ok) ae_panic("unwrap_err() on Ok"); r = ae_dup(o->v); }
        else if (M("expect")) r = ae_r_expect(recv, ARG(0));
        else if (M("map")) { if (o->ok) { ae_val a = ae_dup(o->v); r = ae_result(true, ae_call(ARG(0), 1, &a)); } else r = ae_dup(recv); }
        else ae_no_method(recv, name);
        break; }
    case AE_DEC: {
        ae_dec d = ae_as_dec(recv);
        if (M("round")) r = ae_decv(ae_dec_round_py(d, argc ? ae_as_int(ARG(0)) : 2));
        else if (M("to_float")) r = ae_float(ae_dec_to_f64(d));
        else if (M("to_int")) r = ae_int(ae_v_int(recv));
        else if (M("abs")) r = ae_decv(ae_dec_abs(d));
        else if (M("to_str")) r = ae_dec_strv(d);
        else ae_no_method(recv, name);
        break; }
    case AE_CHAN: {
        if (M("send")) { ae_chan_send_val(recv, ae_dup(ARG(0))); }
        else if (M("recv")) { ae_val x; if (ae_chan_recv_val(recv, &x)) r = x; else ae_panic("receive on closed channel"); }
        else if (M("try_recv")) { ae_val x; if (ae_chan_try_take(AS_CHAN(recv), &x)) r = x; }
        else if (M("close")) ae_chan_close(AS_CHAN(recv));
        else if (M("len")) r = ae_int(AS_CHAN(recv)->count);
        else if (M("is_closed")) r = ae_bool(AS_CHAN(recv)->closed);
        else if ((M("map") || M("filter")) && argc == 1) r = ae_chan_stream(recv, ARG(0), M("filter"));
        else if (M("collect") || M("sum")) {
            ae_val l = ae_list_newv(4); ae_val x;
            while (ae_chan_try_take(AS_CHAN(recv), &x)) ae_list_append(l, x);
            if (M("sum")) { r = ae_l_sum(l); ae_drop(l); } else r = l;
        }
        else ae_no_method(recv, name);
        break; }
    case AE_PTR:                                              /* memory-mapped I/O pointers */
        if (M("write_volatile") && argc == 1) ae_ptr_write_volatile(recv, ae_as_int(ARG(0)));
        else if (M("read_volatile") && argc == 0) r = ae_int(ae_ptr_read_volatile(recv));
        else if (M("offset") && argc == 1) r = ae_ptr_offset(recv, ae_as_int(ARG(0)));
        else ae_no_method(recv, name);
        break;
    case AE_TASK:
        if (M("join")) r = ae_task_join(recv);
        else if (M("is_done")) r = ae_bool(((ae_taskobj*)recv.u.o)->done);
        else ae_no_method(recv, name);
        break;
    case AE_TUPLE:
        if (M("len")) r = ae_int(AS_TUPLE(recv)->n);
        else ae_no_method(recv, name);
        break;
    case AE_RANGE: {
        ae_val l = ae_list_from_iter(recv);
        r = ae_call_method(l, name, argc, argv, key, rev);
        ae_drop(l); return r; }
    case AE_STRUCT:
        if (M("copy")) r = ae_struct_shallow_copy(recv);
        else ae_no_method(recv, name);
        break;
    default: ae_no_method(recv, name);
    }
    DROPARGS();
    return r;
}
/* methods that mutate the receiver in place (copy-on-write when shared) */
static ae_val ae_mutate_method(ae_val* slot, const char* name, int argc, ae_val* argv, ae_val key, bool rev) {
    ae_val r = AE_NULLV;
    if (slot->tag == AE_LIST) {
        if (M("push") || M("append")) { ae_argc_check(argc, 1, 1, name); ae_l_push(slot, ARG(0)); return r; }
        if (M("pop")) { r = argc ? ae_l_pop(slot, ae_as_int(ARG(0)), 1) : ae_l_pop(slot, 0, 0); DROPARGS(); return r; }
        if (M("insert")) { ae_l_insert(slot, ae_as_int(ARG(0)), ARG(1)); return r; }
        if (M("remove_at")) { r = ae_l_remove_at(slot, ae_as_int(ARG(0))); return r; }
        if (M("remove")) { r = ae_bool(ae_l_remove(slot, ARG(0))); DROPARGS(); return r; }
        if (M("clear")) { ae_l_clear(slot); DROPARGS(); return r; }
        if (M("extend")) { ae_l_extend(slot, ARG(0)); DROPARGS(); return r; }
        if (M("sort")) { ae_l_sort(slot, argc ? ARG(0) : key, rev); DROPARGS(); return r; }
        if (M("sort_by")) { ae_l_sort(slot, ARG(0), false); DROPARGS(); return r; }
        if (M("reverse")) { ae_l_reverse(slot); DROPARGS(); return r; }
    } else if (slot->tag == AE_MAP) {
        if (M("set") || M("insert")) { ae_m_set(slot, ARG(0), ARG(1)); return r; }
        if (M("remove") || M("delete")) { r = ae_m_remove(slot, ARG(0)); DROPARGS(); return r; }
        if (M("clear")) { ae_m_clear(slot); DROPARGS(); return r; }
    }
    return ae_call_method(*slot, name, argc, argv, key, rev);
}
#undef M
#undef ARG

/* ------------------------------------------------------------------ device pointers (`ptr(addr)`)
   A hosted program (ae run, a native executable on an OS) cannot touch physical device registers, so
   `ptr(addr)` names a simulated memory-mapped device exactly like the AVM's: volatile writes are logged
   per address (mmio_log), the UART data register at 0x3F8 collects its bytes (uart_output), and a
   volatile read returns the last value written. Pointers obtained from C (`import c`) are real memory. */
#define AE_PTR_DEVICE 1u
static const char* const ae_ptr_elems[] = {"u8", "u16", "u32", "u64", "i8", "i16", "i32", "i64"};
static ae_mutex ae_mmio_lock;
static int ae_mmio_ready = 0;
static ae_val ae_mmio_map;                 /* addr (Int) -> List of written values */
static ae_val ae_uart_bytes;               /* List of bytes written to 0x3F8 */
static void ae_mmio_setup(void) {                     /* at program start (single-threaded) */
    ae_mutex_init(&ae_mmio_lock);
}
static void ae_mmio_init(void) {                      /* with ae_mmio_lock held */
    if (!ae_mmio_ready) { ae_mmio_map = ae_map_newv(); ae_uart_bytes = ae_list_newv(0); ae_mmio_ready = 1; }
}
static void ae_mmio_release(void) {                   /* leak accounting at exit */
    if (ae_mmio_ready) { ae_drop(ae_mmio_map); ae_drop(ae_uart_bytes); ae_mmio_ready = 0; }
}
static ae_val ae_mmio_ptr(int64_t addr, ae_val elem) {
    int code = 0;
    if (elem.tag == AE_STR)
        for (int i = 0; i < 8; i++) if (!strcmp(ae_sdata(elem), ae_ptr_elems[i])) code = i;
    ae_drop(elem);
    ae_val v; v.tag = AE_PTR; v.aux = AE_PTR_DEVICE | ((uint32_t)code << 8); v.u.i = addr;
    return v;
}
static void ae_ptr_write_volatile(ae_val p, int64_t x) {
    if (!(p.aux & AE_PTR_DEVICE)) { *(volatile uint8_t*)p.u.p = (uint8_t)x; return; }
    int elem = (int)(p.aux >> 8);
    if (elem == 0 && (x < 0 || x > 255)) ae_panic("write_volatile expects a u8");
    ae_lock(&ae_mmio_lock);
    ae_mmio_init();
    ae_val* log = ae_map_lookup(ae_mmio_map, ae_int(p.u.i));
    if (!log) { ae_map_put(ae_mmio_map, ae_int(p.u.i), ae_list_newv(0)); log = ae_map_lookup(ae_mmio_map, ae_int(p.u.i)); }
    ae_list_append(*log, ae_int(x));
    if (p.u.i == 0x3F8) ae_list_append(ae_uart_bytes, ae_int(x));
    ae_unlock(&ae_mmio_lock);
}
static int64_t ae_ptr_read_volatile(ae_val p) {
    if (!(p.aux & AE_PTR_DEVICE)) return *(volatile uint8_t*)p.u.p;
    ae_lock(&ae_mmio_lock);
    ae_mmio_init();
    ae_val* log = ae_map_lookup(ae_mmio_map, ae_int(p.u.i));
    int64_t r = 0;
    if (log && AS_LIST(*log)->len) r = ae_as_int(AS_LIST(*log)->items[AS_LIST(*log)->len - 1]);
    ae_unlock(&ae_mmio_lock);
    return r;
}
static ae_val ae_ptr_offset(ae_val p, int64_t n) {
    ae_val r = p;
    if (p.aux & AE_PTR_DEVICE) r.u.i = p.u.i + n; else r.u.p = (uint8_t*)p.u.p + n;
    return r;
}
static ae_val ae_mmio_log(int64_t addr) {
    ae_lock(&ae_mmio_lock);
    ae_mmio_init();
    ae_val* log = ae_map_lookup(ae_mmio_map, ae_int(addr));
    ae_val r = log ? ae_list_shallow_copy(*log) : ae_list_newv(0);
    ae_unlock(&ae_mmio_lock);
    return r;
}
static ae_val ae_uart_output(void) {
    ae_lock(&ae_mmio_lock);
    ae_mmio_init();
    ae_listobj* l = AS_LIST(ae_uart_bytes);
    char* buf = (char*)malloc((size_t)l->len + 1);
    for (int64_t i = 0; i < l->len; i++) buf[i] = (char)ae_as_int(l->items[i]);
    ae_val s = ae_strv_n(buf, l->len);
    free(buf);
    ae_unlock(&ae_mmio_lock);
    return s;
}

/* ==========================================================================
 * Aether native runtime: Tensor (std.tensor) -- the AVM's semantics in C.
 *
 * A tensor is a dtype name, a shape and its elements in row-major order: doubles for floating dtypes,
 * int64 for integer and Bool dtypes. Every operation produces exactly what aether/tensor.py produces:
 * values are rounded to the dtype after each operation (f16 / bf16 / f32 rounding, integer truncation),
 * broadcasting follows numpy's rules, whole-tensor sums are correctly rounded (math.fsum), randn draws
 * CPython's random.gauss stream, and printing uses the same nested, 6-decimal format. Results stay on
 * the host; `device` is the placement label the AVM reports.
 * ========================================================================== */
#define AE_TMAXDIM 8

typedef struct {
    ae_obj h;
    char dtype[8];
    char device[8];
    int ndim;
    int isint;                    /* integer or Bool dtype: elements in n[] */
    int64_t size;
    int64_t shape[AE_TMAXDIM];
    double* d;                    /* floating dtypes */
    int64_t* n;                   /* integer / Bool dtypes */
} ae_tensorobj;

static inline ae_tensorobj* AS_TENSOR(ae_val v) { return (ae_tensorobj*)v.u.o; }

static int ae_dtype_is_int(const char* dt) {
    static const char* const ints[] = {"i8", "i16", "i32", "i64", "u8", "u16", "u32", "u64", "Int", "Bool"};
    for (int i = 0; i < 10; i++) if (!strcmp(dt, ints[i])) return 1;
    return 0;
}
static int ae_dtype_bytes(const char* dt) {
    if (!strcmp(dt, "f16") || !strcmp(dt, "bf16") || !strcmp(dt, "i16") || !strcmp(dt, "u16")) return 2;
    if (!strcmp(dt, "f32") || !strcmp(dt, "i32") || !strcmp(dt, "u32")) return 4;
    if (!strcmp(dt, "i8") || !strcmp(dt, "u8") || !strcmp(dt, "Bool")) return 1;
    return 8;
}

/* ------------------------------------------------------------------ dtype rounding */
static double ae_round_f32(double x) {
    if (isnan(x) || isinf(x)) return x;
    if (fabs(x) > 3.4028235677973366e38) return copysign(INFINITY, x);   /* beyond FLT_MAX after rounding */
    return (double)(float)x;
}
static double ae_round_f16(double x) {                  /* IEEE binary16, round half to even, like struct 'e' */
    if (isnan(x) || isinf(x) || x == 0) return x;
    double a = fabs(x);
    if (a >= 65520.0) return copysign(INFINITY, x);     /* rounds past the largest half (65504) */
    int e;
    frexp(a, &e);                                       /* a = m * 2^e, m in [0.5, 1) */
    int exp_unbiased = e - 1;
    double quantum = exp_unbiased < -14 ? ldexp(1.0, -24) : ldexp(1.0, exp_unbiased - 10);
    double q = a / quantum;                             /* exact: quantum is a power of two */
    double r = nearbyint(q);                            /* the default rounding mode: half to even */
    return copysign(r * quantum, x);
}
static double ae_round_bf16(double x) {
    float f = (float)ae_round_f32(x);
    uint32_t b; memcpy(&b, &f, 4);
    b = (b + 0x7FFF + ((b >> 16) & 1)) & 0xFFFF0000u;
    memcpy(&f, &b, 4);
    return (double)f;
}
static double ae_round_dtype(const char* dt, double x) {
    if (!strcmp(dt, "f32")) return ae_round_f32(x);
    if (!strcmp(dt, "f16")) return ae_round_f16(x);
    if (!strcmp(dt, "bf16")) return ae_round_bf16(x);
    return x;                                           /* f64, Float */
}
static int64_t ae_tensor_int_of(const char* dt, double x) {   /* Python int(x) for an integer dtype */
    if (!strcmp(dt, "Bool")) return x != 0;
    if (isnan(x) || isinf(x)) ae_panic("runtime type error: cannot convert float NaN or infinity to integer");
    if (x >= 9223372036854775808.0 || x < -9223372036854775808.0) ae_panic("Int overflow (Int is 64-bit)");
    return (int64_t)x;                                  /* truncation toward zero */
}

/* ------------------------------------------------------------------ construction */
static int ae_shape_eq(const int64_t* a, int na, const int64_t* b, int nb) {
    if (na != nb) return 0;
    for (int i = 0; i < na; i++) if (a[i] != b[i]) return 0;
    return 1;
}
static void ae_fmt_shape(char* out, size_t cap, const int64_t* shape, int nd) {
    size_t n = 0;
    n += snprintf(out + n, cap - n, "(");
    for (int i = 0; i < nd && n < cap; i++) n += snprintf(out + n, cap - n, "%s%lld", i ? ", " : "", (long long)shape[i]);
    if (nd == 1 && n < cap) n += snprintf(out + n, cap - n, ",");
    if (n < cap) snprintf(out + n, cap - n, ")");
}
static ae_val ae_tensor_alloc(const char* dtype, const int64_t* shape, int nd, const char* device) {
    if (nd > AE_TMAXDIM) ae_panic("tensors have at most 8 dimensions natively");
    ae_tensorobj* t = (ae_tensorobj*)ae_new_obj(sizeof *t, AE_TENSOR);
    snprintf(t->dtype, sizeof t->dtype, "%s", dtype);
    snprintf(t->device, sizeof t->device, "%s", device ? device : "GPU");
    t->ndim = nd;
    t->size = 1;
    for (int i = 0; i < nd; i++) { t->shape[i] = shape[i]; t->size *= shape[i]; }
    t->isint = ae_dtype_is_int(dtype);
    size_t n = (size_t)(t->size ? t->size : 1);
    t->d = t->isint ? NULL : (double*)calloc(n, sizeof(double));
    t->n = t->isint ? (int64_t*)calloc(n, sizeof(int64_t)) : NULL;
    if (!t->d && !t->n) ae_panic("out of memory");
    return ae_obj_val(t, AE_TENSOR);
}
static void ae_tensor_free(ae_obj* o) { ae_tensorobj* t = (ae_tensorobj*)o; free(t->d); free(t->n); }
static inline double ae_tget(ae_tensorobj* t, int64_t i) { return t->isint ? (double)t->n[i] : t->d[i]; }
/* store a double into element i with the dtype's rounding (Tensor(data, ..., cast=True)) */
static inline void ae_tset_cast(ae_tensorobj* t, int64_t i, double x) {
    if (t->isint) t->n[i] = ae_tensor_int_of(t->dtype, x); else t->d[i] = ae_round_dtype(t->dtype, x);
}
static ae_val ae_tensor_elem(ae_tensorobj* t, int64_t i) {     /* element as an Aether value */
    if (t->isint) return !strcmp(t->dtype, "Bool") ? ae_bool(t->n[i] != 0) : ae_int(t->n[i]);
    return ae_float(t->d[i]);
}
static ae_val ae_tensor_copy_as(ae_tensorobj* s, const char* dtype, const char* device) {
    ae_val r = ae_tensor_alloc(dtype, s->shape, s->ndim, device ? device : s->device);
    ae_tensorobj* t = AS_TENSOR(r);
    for (int64_t i = 0; i < s->size; i++) {
        if (t->isint && s->isint) t->n[i] = s->n[i];
        else if (t->isint) t->n[i] = ae_tensor_int_of(dtype, s->d[i]);
        else t->d[i] = ae_round_dtype(dtype, ae_tget(s, i));
    }
    return r;
}

/* tensor(nested list) / tensor(list of tensors): the AVM's from_nested */
static void ae_tensor_shape_of(ae_val v, int64_t* shape, int* nd, ae_val* leaf) {
    *nd = 0;
    ae_val probe = v;
    while (probe.tag == AE_LIST || probe.tag == AE_TUPLE) {
        int64_t n = probe.tag == AE_LIST ? AS_LIST(probe)->len : AS_TUPLE(probe)->n;
        if (*nd >= AE_TMAXDIM) ae_panic("tensors have at most 8 dimensions natively");
        shape[(*nd)++] = n;
        if (!n) break;
        probe = probe.tag == AE_LIST ? AS_LIST(probe)->items[0] : AS_TUPLE(probe)->items[0];
    }
    *leaf = probe;
}
static inline ae_val ae_seq_item(ae_val s, int64_t i) { return s.tag == AE_LIST ? AS_LIST(s)->items[i] : AS_TUPLE(s)->items[i]; }
static inline int64_t ae_seq_len(ae_val s) { return s.tag == AE_LIST ? AS_LIST(s)->len : s.tag == AE_TUPLE ? AS_TUPLE(s)->n : -1; }
typedef struct { ae_val* v; int64_t n, cap; } ae_vvec;
static void ae_vvec_push(ae_vvec* a, ae_val x) {
    if (a->n == a->cap) { a->cap = a->cap ? a->cap * 2 : 64; a->v = (ae_val*)realloc(a->v, sizeof(ae_val) * a->cap); }
    a->v[a->n++] = x;
}
static void ae_tensor_flatten(ae_val v, int depth, int nd, const int64_t* shape, ae_vvec* out) {
    int64_t n = ae_seq_len(v);
    if (depth == nd - 1) {
        for (int64_t i = 0; i < n; i++) {
            ae_val x = ae_seq_item(v, i);
            if (x.tag == AE_LIST || x.tag == AE_TUPLE) ae_panic("ragged nested list cannot become a Tensor");
            if (x.tag == AE_TENSOR) { ae_tensorobj* s = AS_TENSOR(x); for (int64_t j = 0; j < s->size; j++) ae_vvec_push(out, ae_tensor_elem(s, j)); }
            else ae_vvec_push(out, x);
        }
        return;
    }
    for (int64_t i = 0; i < n; i++) {
        ae_val x = ae_seq_item(v, i);
        if (ae_seq_len(x) != shape[depth + 1]) ae_panic("ragged nested list cannot become a Tensor");
        ae_tensor_flatten(x, depth + 1, nd, shape, out);
    }
}
static ae_val ae_tensor_from(ae_val v, const char* dtype, const char* device) {   /* borrowed v */
    int64_t shape[AE_TMAXDIM]; int nd; ae_val leaf;
    ae_tensor_shape_of(v, shape, &nd, &leaf);
    if (!nd) ae_panic("tensor() needs a (nested) list");
    if (leaf.tag == AE_TENSOR) {                       /* list of tensors -> stack */
        ae_tensorobj* p = AS_TENSOR(leaf);
        int64_t sh[AE_TMAXDIM]; int k = 0;
        sh[k++] = ae_seq_len(v);
        for (int i = 0; i < p->ndim; i++) sh[k++] = p->shape[i];
        ae_val r = ae_tensor_alloc(dtype ? dtype : p->dtype, sh, k, device);
        ae_tensorobj* t = AS_TENSOR(r);
        int64_t o = 0;
        for (int64_t i = 0; i < sh[0]; i++) {
            ae_val x = ae_seq_item(v, i);
            if (x.tag != AE_TENSOR) ae_panic("tensor(): cannot stack a list mixing tensors and other values");
            ae_tensorobj* s = AS_TENSOR(x);
            for (int64_t j = 0; j < s->size && o < t->size; j++) ae_tset_cast(t, o++, ae_tget(s, j));
        }
        if (o != t->size) { char m[200], a[80]; ae_fmt_shape(a, sizeof a, t->shape, t->ndim);
            snprintf(m, sizeof m, "tensor data has %lld elements but shape %s needs %lld", (long long)o, a, (long long)t->size); ae_panic(ae_strn(m, strlen(m))); }
        return r;
    }
    ae_vvec flat = {0};
    ae_tensor_flatten(v, 0, nd, shape, &flat);
    const char* dt = dtype;
    if (!dt) {
        int allint = 1;
        for (int64_t i = 0; i < flat.n; i++) if (flat.v[i].tag != AE_INT) { allint = 0; break; }
        dt = allint ? "i64" : "f32";
    }
    ae_val r = ae_tensor_alloc(dt, shape, nd, device);
    ae_tensorobj* t = AS_TENSOR(r);
    for (int64_t i = 0; i < flat.n; i++) {
        ae_val x = flat.v[i];
        if (x.tag != AE_INT && x.tag != AE_FLOAT && x.tag != AE_BOOL) {
            free(flat.v); ae_drop(r);
            char m[160]; snprintf(m, sizeof m, "runtime type error: a tensor element must be a number, got %s", ae_tag_name(x));
            ae_panic(ae_strn(m, strlen(m)));
        }
        if (t->isint && x.tag != AE_FLOAT) t->n[i] = !strcmp(t->dtype, "Bool") ? (ae_as_int(x) != 0) : ae_as_int(x);
        else ae_tset_cast(t, i, x.tag == AE_BOOL ? (double)x.u.b : ae_as_float(x));
    }
    for (int64_t i = 0; i < flat.n; i++) ae_drop(flat.v[i]);
    free(flat.v);
    return r;
}
static void ae_shape_from_args(int argc, ae_val* argv, int64_t* shape, int* nd) {
    *nd = 0;
    if (argc == 1 && (argv[0].tag == AE_LIST || argv[0].tag == AE_TUPLE)) {
        int64_t n = ae_seq_len(argv[0]);
        for (int64_t i = 0; i < n; i++) shape[(*nd)++] = ae_as_int(ae_seq_item(argv[0], i));
        return;
    }
    if (argc == 1 && argv[0].tag == AE_RANGE) {
        ae_rangeobj* r = AS_RANGE(argv[0]);
        for (int64_t x = r->start; r->step > 0 ? x < r->stop : x > r->stop; x += r->step) shape[(*nd)++] = x;
        return;
    }
    for (int i = 0; i < argc; i++) shape[(*nd)++] = ae_as_int(argv[i]);
}
static ae_val ae_tensor_full(const int64_t* shape, int nd, double value, int value_is_int, const char* dtype, const char* device) {
    ae_val r = ae_tensor_alloc(dtype ? dtype : "f32", shape, nd, device);
    ae_tensorobj* t = AS_TENSOR(r);
    for (int64_t i = 0; i < t->size; i++) {
        if (t->isint) t->n[i] = value_is_int ? (int64_t)value : ae_tensor_int_of(t->dtype, value);
        else t->d[i] = ae_round_dtype(t->dtype, value);
    }
    return r;
}

/* CPython's random.gauss (Box-Muller with the cached second value) over the shared generator */
static double ae_gauss_next_v; static int ae_gauss_has = 0;
static double ae_mt_random(ae_mt* r) {
    uint32_t a = ae_mt_next(r) >> 5, b = ae_mt_next(r) >> 6;
    return (a * 67108864.0 + b) * (1.0 / 9007199254740992.0);
}
static double ae_gauss_from(ae_mt* r, double* next, int* has) {
    if (*has) { *has = 0; return 0.0 + *next * 1.0; }
    double x2pi = ae_mt_random(r) * (2.0 * 3.141592653589793);
    double g2rad = sqrt(-2.0 * log(1.0 - ae_mt_random(r)));
    *next = sin(x2pi) * g2rad; *has = 1;
    return 0.0 + cos(x2pi) * g2rad * 1.0;
}
static ae_val ae_tensor_randn(const int64_t* shape, int nd, const char* dtype, int has_seed, int64_t seed, const char* device) {
    ae_val r = ae_tensor_alloc(dtype ? dtype : "f32", shape, nd, device);
    ae_tensorobj* t = AS_TENSOR(r);
    if (has_seed) {                                     /* random.Random(seed): a private generator */
        ae_mt g; double nx = 0; int has = 0;
        uint64_t a = seed < 0 ? (uint64_t)0 - (uint64_t)seed : (uint64_t)seed;
        uint32_t key[2] = {(uint32_t)a, (uint32_t)(a >> 32)};
        ae_mt_init_by_array(&g, key, key[1] ? 2 : 1);
        for (int64_t i = 0; i < t->size; i++) ae_tset_cast(t, i, ae_gauss_from(&g, &nx, &has));
    } else {
        ae_rng_check(); ae_lock(&ae_rng_lock);
        for (int64_t i = 0; i < t->size; i++) ae_tset_cast(t, i, ae_gauss_from(&ae_rng, &ae_gauss_next_v, &ae_gauss_has));
        ae_unlock(&ae_rng_lock);
    }
    return r;
}

/* ------------------------------------------------------------------ formatting (repr) */
static void ae_tensor_type_str(ae_tensorobj* t, char* out, size_t cap) {
    char sh[200]; ae_fmt_shape(sh, sizeof sh, t->shape, t->ndim);
    snprintf(out, cap, "Tensor[%s, %s]", t->dtype, sh);
}
static double ae_py_round6(double v) {                  /* Python round(v, 6) */
    if (isnan(v) || isinf(v)) return v;
    char b[64]; snprintf(b, sizeof b, "%.6f", v);
    return strtod(b, NULL);
}
static void ae_tensor_fmt_elem(ae_buf* b, ae_tensorobj* t, int64_t i) {
    if (t->isint) {
        if (!strcmp(t->dtype, "Bool")) { ae_buf_puts(b, t->n[i] ? "true" : "false"); return; }
        char s[32]; snprintf(s, sizeof s, "%lld", (long long)t->n[i]); ae_buf_puts(b, s); return;
    }
    double v = t->d[i];
    ae_buf_puts(b, ae_f64_str(fabs(v) < 1e15 ? ae_py_round6(v) : v));
}
static void ae_tensor_fmt_rec(ae_buf* b, ae_tensorobj* t, int64_t off, int dim) {
    int64_t n = t->shape[dim];
    int64_t step = 1;
    for (int k = dim + 1; k < t->ndim; k++) step *= t->shape[k];
    ae_buf_puts(b, "[");
    for (int64_t i = 0; i < n; i++) {
        if (i) ae_buf_puts(b, ", ");
        if (dim == t->ndim - 1) ae_tensor_fmt_elem(b, t, off + i);
        else ae_tensor_fmt_rec(b, t, off + i * step, dim + 1);
    }
    ae_buf_puts(b, "]");
}
static void ae_tensor_repr_into(ae_buf* b, ae_val v) {
    ae_tensorobj* t = AS_TENSOR(v);
    char ts[260]; ae_tensor_type_str(t, ts, sizeof ts);
    ae_buf_puts(b, ts);
    if (t->size > 64) {
        double mb = (double)t->size * ae_dtype_bytes(t->dtype) / (double)(1 << 20);
        char s[120]; snprintf(s, sizeof s, " (device=%s | %.1f MB)", t->device, mb); ae_buf_puts(b, s);
        return;
    }
    ae_buf_puts(b, "(");
    if (!t->ndim) ae_tensor_fmt_elem(b, t, 0); else ae_tensor_fmt_rec(b, t, 0, 0);
    ae_buf_puts(b, ")");
}
static _Thread_local char ae_tensor_tname[260];
static const char* ae_tensor_type_name(ae_val v) { ae_tensor_type_str(AS_TENSOR(v), ae_tensor_tname, sizeof ae_tensor_tname); return ae_tensor_tname; }

/* ------------------------------------------------------------------ element-wise arithmetic */
static double ae_safe_div(double x, double y) {
    if (y == 0) return x > 0 ? INFINITY : (x < 0 ? -INFINITY : NAN);
    return x / y;
}
static double ae_elem_op(int op, double x, double y, int ints) {
    switch (op) {
    case '+': return x + y;
    case '-': return x - y;
    case '*': return x * y;
    case '/': return ae_safe_div(x, y);
    case 'M': return y > x ? y : x;                    /* Python max(x, y) */
    case 'm': return y < x ? y : x;                    /* Python min(x, y) */
    case 'p':
        if (x == 0 && y < 0) ae_panic("division by zero");
        if (ints && y >= 0) { double r = 1; for (int64_t k = 0; k < (int64_t)y; k++) r *= x; return r; }
        return pow(x, y);
    }
    return NAN;
}
static int64_t ae_elem_iop(int op, int64_t x, int64_t y) {     /* integer tensors: Python ints, checked */
    switch (op) {
    case '+': return ae_add(x, y);
    case '-': return ae_sub(x, y);
    case '*': return ae_mul(x, y);
    case 'p': if (y < 0) ae_panic("negative Int exponent (use a Float base)"); return ae_ipow(x, y);
    case 'M': return y > x ? y : x;
    case 'm': return y < x ? y : x;
    }
    return 0;
}
static void ae_bcast_shape(ae_tensorobj* a, ae_tensorobj* b, int64_t* out, int* nd) {
    int n = a->ndim > b->ndim ? a->ndim : b->ndim;
    for (int i = 0; i < n; i++) {
        int64_t x = i < a->ndim ? a->shape[a->ndim - 1 - i] : 1, y = i < b->ndim ? b->shape[b->ndim - 1 - i] : 1;
        if (x != y && x != 1 && y != 1) {
            char m[300], sa[100], sb[100];
            ae_fmt_shape(sa, sizeof sa, a->shape, a->ndim); ae_fmt_shape(sb, sizeof sb, b->shape, b->ndim);
            snprintf(m, sizeof m, "shape mismatch: cannot broadcast %s with %s", sa, sb); ae_panic(ae_strn(m, strlen(m)));
        }
        out[n - 1 - i] = x > y ? x : y;
    }
    *nd = n;
}
static int64_t ae_bcast_off(ae_tensorobj* s, const int64_t* shape, int nd, int64_t flat) {
    int64_t off = 0, stride = 1, rem = flat;
    int64_t idx[AE_TMAXDIM];
    for (int k = nd - 1; k >= 0; k--) { idx[k] = rem % shape[k]; rem /= shape[k]; }
    for (int k = s->ndim - 1; k >= 0; k--) {
        int j = k + (nd - s->ndim);
        if (s->shape[k] != 1) off += idx[j] * stride;
        stride *= s->shape[k];
    }
    return off;
}
static const char* ae_result_dtype(ae_tensorobj* a, ae_val other) {
    if (other.tag == AE_TENSOR) {
        ae_tensorobj* b = AS_TENSOR(other);
        if (a->isint && !b->isint) return b->dtype;
        return a->dtype;
    }
    if (other.tag == AE_FLOAT && a->isint) return "f32";
    return a->dtype;
}
static ae_val ae_tensor_binop(int op, ae_val a, ae_val b) {          /* borrowed, at least one is a tensor */
    const char* ops = op == '+' ? "+" : op == '-' ? "-" : op == '*' ? "*" : op == '/' ? "/" : op == 'd' ? "//" : op == '%' ? "%" : "**";
    if (op == 'd' || op == '%') ae_bad_op(ops, a, b);
    int rev = a.tag != AE_TENSOR;
    ae_val tv = rev ? b : a, ov = rev ? a : b;
    ae_tensorobj* t = AS_TENSOR(tv);
    const char* dt = ae_result_dtype(t, ov);
    if (ov.tag == AE_TENSOR) {
        ae_tensorobj* o = AS_TENSOR(ov);
        int64_t shape[AE_TMAXDIM]; int nd;
        int same = ae_shape_eq(t->shape, t->ndim, o->shape, o->ndim);
        if (same) { nd = t->ndim; memcpy(shape, t->shape, sizeof(int64_t) * nd); }
        else ae_bcast_shape(t, o, shape, &nd);
        ae_val r = ae_tensor_alloc(dt, shape, nd, t->device);
        ae_tensorobj* R = AS_TENSOR(r);
        ae_tensorobj *L = rev ? o : t, *Rt = rev ? t : o;
        for (int64_t i = 0; i < R->size; i++) {
            int64_t li = same ? i : ae_bcast_off(L, shape, nd, i), ri = same ? i : ae_bcast_off(Rt, shape, nd, i);
            if (L->isint && Rt->isint && R->isint && op != '/') R->n[i] = ae_elem_iop(op, L->n[li], Rt->n[ri]);
            else ae_tset_cast(R, i, ae_elem_op(op, ae_tget(L, li), ae_tget(Rt, ri), L->isint && Rt->isint));
        }
        return r;
    }
    if (ov.tag != AE_INT && ov.tag != AE_FLOAT) {
        char m[160]; snprintf(m, sizeof m, "unsupported operand for tensor arithmetic: %s", ov.tag == AE_BOOL ? "bool" : ae_tag_name(ov));
        ae_panic(ae_strn(m, strlen(m)));
    }
    ae_val r = ae_tensor_alloc(dt, t->shape, t->ndim, t->device);
    ae_tensorobj* R = AS_TENSOR(r);
    int oint = ov.tag == AE_INT;
    double s = ae_as_float(ov);
    for (int64_t i = 0; i < R->size; i++) {
        if (t->isint && oint && R->isint && op != '/')
            R->n[i] = rev ? ae_elem_iop(op, ov.u.i, t->n[i]) : ae_elem_iop(op, t->n[i], ov.u.i);
        else {
            double x = ae_tget(t, i);
            ae_tset_cast(R, i, rev ? ae_elem_op(op, s, x, t->isint && oint) : ae_elem_op(op, x, s, t->isint && oint));
        }
    }
    return r;
}
static ae_val ae_tensor_map_c(ae_val tv, double (*fn)(double)) {
    ae_tensorobj* t = AS_TENSOR(tv);
    ae_val r = ae_tensor_alloc(t->dtype, t->shape, t->ndim, t->device);
    for (int64_t i = 0; i < t->size; i++) ae_tset_cast(AS_TENSOR(r), i, fn(ae_tget(t, i)));
    return r;
}
static double ae_t_neg(double x) { return -x; }
static double ae_t_relu(double x) { return x > 0 ? x : 0.0; }
static double ae_t_abs(double x) { return fabs(x); }
static double ae_t_sigmoid(double x) {
    double e = exp(-x);
    if (isinf(e) && !isinf(-x)) ae_panic("runtime type error: math range error");
    return 1.0 / (1.0 + e);
}
static double ae_t_exp(double x) { double r = exp(x); if (isinf(r) && !isinf(x)) ae_panic("runtime type error: math range error"); return r; }
static double ae_t_log(double x) { if (x <= 0) ae_panic("runtime type error: math domain error"); return log(x); }
static double ae_t_sqrt(double x) { if (x < 0) ae_panic("runtime type error: math domain error"); return sqrt(x); }
static double ae_t_tanh(double x) { return tanh(x); }
static ae_val ae_tensor_neg(ae_val v) {
    ae_tensorobj* t = AS_TENSOR(v);
    if (t->isint) { ae_val r = ae_tensor_copy_as(t, t->dtype, NULL); for (int64_t i = 0; i < t->size; i++) AS_TENSOR(r)->n[i] = ae_sub(0, t->n[i]); return r; }
    return ae_tensor_map_c(v, ae_t_neg);
}

/* ------------------------------------------------------------------ linear algebra and reductions */
static ae_val ae_tensor_matmul(ae_val av, ae_val bv) {
    if (av.tag != AE_TENSOR || bv.tag != AE_TENSOR) {
        char m[200]; snprintf(m, sizeof m, "'@' requires Tensor operands, got %s and %s", ae_tag_name(av), ae_tag_name(bv));
        ae_panic(ae_strn(m, strlen(m)));
    }
    ae_tensorobj *a = AS_TENSOR(av), *b = AS_TENSOR(bv);
    int sqa = a->ndim == 1, sqb = b->ndim == 1;
    int64_t M, K, K2, N;
    if ((a->ndim != 1 && a->ndim != 2) || (b->ndim != 1 && b->ndim != 2)) {
        char m[300], sa[100], sb[100]; ae_fmt_shape(sa, sizeof sa, a->shape, a->ndim); ae_fmt_shape(sb, sizeof sb, b->shape, b->ndim);
        snprintf(m, sizeof m, "'@' needs 1-D or 2-D tensors, got %s and %s", sa, sb); ae_panic(ae_strn(m, strlen(m)));
    }
    if (sqa) { M = 1; K = a->shape[0]; } else { M = a->shape[0]; K = a->shape[1]; }
    if (sqb) { K2 = b->shape[0]; N = 1; } else { K2 = b->shape[0]; N = b->shape[1]; }
    if (K != K2) {
        char m[300]; snprintf(m, sizeof m, "shape mismatch in '@': (%lld, %lld) @ (%lld, %lld) -- inner dimensions %lld != %lld",
                              (long long)M, (long long)K, (long long)K2, (long long)N, (long long)K, (long long)K2);
        ae_panic(ae_strn(m, strlen(m)));
    }
    const char* dt = (a->isint && !b->isint) ? b->dtype : a->dtype;
    int64_t shape[2]; int nd;
    if (sqa && sqb) nd = 0;
    else if (sqa) { shape[0] = N; nd = 1; }
    else if (sqb) { shape[0] = M; nd = 1; }
    else { shape[0] = M; shape[1] = N; nd = 2; }
    ae_val r = ae_tensor_alloc(dt, shape, nd, a->device);
    ae_tensorobj* R = AS_TENSOR(r);
    int ints = a->isint && b->isint && R->isint;
    for (int64_t i = 0; i < M; i++) {
        for (int64_t j = 0; j < N; j++) {
            int64_t o = i * N + j;
            if (o >= R->size) break;
            if (ints) {
                int64_t s = 0;
                for (int64_t k = 0; k < K; k++) s = ae_add(s, ae_mul(a->n[i * K + k], b->n[k * N + j]));
                R->n[o] = s;
            } else {
                double s = 0.0;
                for (int64_t k = 0; k < K; k++) s += ae_tget(a, i * K + k) * ae_tget(b, k * N + j);
                if (R->isint) R->n[o] = (int64_t)nearbyint(s); else R->d[o] = ae_round_dtype(R->dtype, s);
            }
        }
    }
    return r;
}
static ae_val ae_tensor_transpose(ae_val v) {
    ae_tensorobj* t = AS_TENSOR(v);
    if (t->ndim == 1) {
        int64_t sh[2] = {1, t->shape[0]};
        ae_val r = ae_tensor_alloc(t->dtype, sh, 2, t->device);
        for (int64_t i = 0; i < t->size; i++) { if (t->isint) AS_TENSOR(r)->n[i] = t->n[i]; else AS_TENSOR(r)->d[i] = t->d[i]; }
        return r;
    }
    if (t->ndim != 2) ae_panic("transpose needs a 2-D tensor");
    int64_t M = t->shape[0], N = t->shape[1], sh[2] = {N, M};
    ae_val r = ae_tensor_alloc(t->dtype, sh, 2, t->device);
    ae_tensorobj* R = AS_TENSOR(r);
    for (int64_t j = 0; j < N; j++)
        for (int64_t i = 0; i < M; i++) {
            if (t->isint) R->n[j * M + i] = t->n[i * N + j]; else R->d[j * M + i] = t->d[i * N + j];
        }
    return r;
}
static ae_val ae_tensor_reshape(ae_val v, const int64_t* shape_in, int nd) {
    ae_tensorobj* t = AS_TENSOR(v);
    int64_t shape[AE_TMAXDIM]; int64_t known = 1; int wild = -1;
    for (int i = 0; i < nd; i++) { shape[i] = shape_in[i]; if (shape[i] == -1) wild = i; else known *= shape[i]; }
    if (wild >= 0) shape[wild] = known ? t->size / known : 0;
    int64_t size = 1;
    for (int i = 0; i < nd; i++) size *= shape[i];
    if (size != t->size) {
        char m[200], s[100]; ae_fmt_shape(s, sizeof s, shape, nd);
        snprintf(m, sizeof m, "tensor data has %lld elements but shape %s needs %lld", (long long)t->size, s, (long long)size);
        ae_panic(ae_strn(m, strlen(m)));
    }
    ae_val r = ae_tensor_alloc(t->dtype, shape, nd, t->device);
    if (t->isint) memcpy(AS_TENSOR(r)->n, t->n, sizeof(int64_t) * t->size); else memcpy(AS_TENSOR(r)->d, t->d, sizeof(double) * t->size);
    return r;
}
/* math.fsum: Shewchuk's exact partials, then the correctly rounded total (CPython's algorithm) */
static double ae_fsum(const double* xs, int64_t n) {
    double* p = (double*)malloc(sizeof(double) * 64); int np = 0, cap = 64;
    double special = 0.0, inf_sum = 0.0; int has_special = 0;
    for (int64_t k = 0; k < n; k++) {
        double x = xs[k];
        if (!isfinite(x)) { if (isinf(x)) inf_sum += x; special += x; has_special = 1; continue; }
        int i = 0;
        for (int j = 0; j < np; j++) {
            double y = p[j];
            if (fabs(x) < fabs(y)) { double t = x; x = y; y = t; }
            double hi = x + y, lo = y - (hi - x);
            if (lo != 0.0) p[i++] = lo;
            x = hi;
        }
        np = i;
        if (np == cap) { cap *= 2; p = (double*)realloc(p, sizeof(double) * cap); }
        p[np++] = x;
    }
    if (has_special) { free(p); return isnan(inf_sum) ? NAN : (inf_sum != 0 ? inf_sum : special); }
    double hi = 0.0;
    if (np > 0) {
        hi = p[--np];
        double lo = 0;
        while (np > 0) {
            double x = hi, y = p[--np];
            hi = x + y; double yr = hi - x; lo = y - yr;
            if (lo != 0.0) break;
        }
        if (np > 0 && ((lo < 0.0 && p[np - 1] < 0.0) || (lo > 0.0 && p[np - 1] > 0.0))) {
            double y = lo * 2.0, x = hi + y, yr = x - hi;
            if (y == yr) hi = x;
        }
    }
    free(p);
    return hi;
}
static ae_val ae_tensor_sum(ae_val v, int has_axis, int64_t axis) {
    ae_tensorobj* t = AS_TENSOR(v);
    if (!has_axis) {
        if (t->isint) { int64_t s = 0; for (int64_t i = 0; i < t->size; i++) s = ae_add(s, t->n[i]); return ae_int(s); }
        return ae_float(ae_round_dtype(t->dtype, ae_fsum(t->d, t->size)));
    }
    if (axis < 0) axis += t->ndim;
    if (axis < 0 || axis >= t->ndim) ae_panic("runtime type error: tuple index out of range");
    int64_t oshape[AE_TMAXDIM]; int ond = 0;
    for (int k = 0; k < t->ndim; k++) if (k != axis) oshape[ond++] = t->shape[k];
    ae_val r = ae_tensor_alloc(t->dtype, oshape, ond, t->device);
    ae_tensorobj* R = AS_TENSOR(r);
    double* acc = (double*)calloc((size_t)(R->size ? R->size : 1), sizeof(double));
    int64_t* iacc = (int64_t*)calloc((size_t)(R->size ? R->size : 1), sizeof(int64_t));
    int64_t inner = 1;
    for (int k = (int)axis + 1; k < t->ndim; k++) inner *= t->shape[k];
    int64_t len = t->shape[axis];
    for (int64_t flat = 0; flat < t->size; flat++) {          /* flat order, like the AVM's dict accumulation */
        int64_t outer = flat / (inner * len), in = flat % inner;
        int64_t o = outer * inner + in;
        if (t->isint) iacc[o] = ae_add(iacc[o], t->n[flat]); else acc[o] += t->d[flat];
    }
    for (int64_t i = 0; i < R->size; i++) { if (R->isint) R->n[i] = iacc[i]; else R->d[i] = ae_round_dtype(R->dtype, acc[i]); }
    free(acc); free(iacc);
    return r;
}
static ae_val ae_tensor_softmax(ae_val v) {
    ae_tensorobj* t = AS_TENSOR(v);
    ae_val r = ae_tensor_alloc(t->dtype, t->shape, t->ndim, t->device);
    ae_tensorobj* R = AS_TENSOR(r);
    if (!t->ndim) { ae_tset_cast(R, 0, 1.0); return r; }
    int64_t n = t->shape[t->ndim - 1];
    double* e = (double*)malloc(sizeof(double) * (size_t)(n ? n : 1));
    for (int64_t row = 0; row < t->size; row += n) {
        double m = ae_tget(t, row);
        for (int64_t i = 1; i < n; i++) { double x = ae_tget(t, row + i); if (x > m) m = x; }
        double s = 0;
        for (int64_t i = 0; i < n; i++) { e[i] = exp(ae_tget(t, row + i) - m); s += e[i]; }
        for (int64_t i = 0; i < n; i++) ae_tset_cast(R, row + i, e[i] / s);
    }
    free(e);
    return r;
}
static ae_val ae_tensor_extreme(ae_val v, int is_max, int want_index) {
    ae_tensorobj* t = AS_TENSOR(v);
    if (!t->size) ae_panic(is_max ? "runtime type error: max() arg is an empty sequence" : "runtime type error: min() arg is an empty sequence");
    int64_t best = 0;
    for (int64_t i = 1; i < t->size; i++) {
        double x = ae_tget(t, i), b = ae_tget(t, best);
        if (is_max ? x > b : x < b) best = i;
    }
    return want_index ? ae_int(best) : ae_tensor_elem(t, best);
}
static int ae_tensor_equals(ae_val a, ae_val b) {
    if (a.tag != AE_TENSOR || b.tag != AE_TENSOR) return 0;
    ae_tensorobj *x = AS_TENSOR(a), *y = AS_TENSOR(b);
    if (!ae_shape_eq(x->shape, x->ndim, y->shape, y->ndim)) return 0;
    for (int64_t i = 0; i < x->size; i++) if (ae_tget(x, i) != ae_tget(y, i)) return 0;
    return 1;
}
static int ae_tensor_allclose(ae_val a, ae_val b, double tol) {
    if (a.tag != AE_TENSOR || b.tag != AE_TENSOR) return 0;
    ae_tensorobj *x = AS_TENSOR(a), *y = AS_TENSOR(b);
    if (!ae_shape_eq(x->shape, x->ndim, y->shape, y->ndim)) return 0;
    for (int64_t i = 0; i < x->size; i++) { double p = ae_tget(x, i), q = ae_tget(y, i); if (!(fabs(p - q) <= tol * (1 + fabs(q)))) return 0; }
    return 1;
}

/* ------------------------------------------------------------------ indexing and lists */
static int64_t ae_tensor_flat_index(ae_tensorobj* t, const int64_t* idx, int n) {
    if (n > t->ndim) { char m[120]; snprintf(m, sizeof m, "too many indices for tensor of rank %d", t->ndim); ae_panic(ae_strn(m, strlen(m))); }
    int64_t off = 0, stride[AE_TMAXDIM], s = 1;
    for (int k = t->ndim - 1; k >= 0; k--) { stride[k] = s; s *= t->shape[k]; }
    for (int k = 0; k < n; k++) {
        int64_t i = idx[k], d = t->shape[k];
        if (i < 0) i += d;
        if (i < 0 || i >= d) {
            char m[160]; snprintf(m, sizeof m, "tensor index %lld out of bounds for dimension %d of size %lld", (long long)i, k, (long long)d);
            ae_panic(ae_strn(m, strlen(m)));
        }
        off += i * stride[k];
    }
    return off;
}
static ae_val ae_tensor_get(ae_val v, const int64_t* idx, int n) {
    ae_tensorobj* t = AS_TENSOR(v);
    int64_t off = ae_tensor_flat_index(t, idx, n);
    if (n == t->ndim) return ae_tensor_elem(t, off);
    ae_val r = ae_tensor_alloc(t->dtype, t->shape + n, t->ndim - n, t->device);
    ae_tensorobj* R = AS_TENSOR(r);
    for (int64_t i = 0; i < R->size; i++) { if (t->isint) R->n[i] = t->n[off + i]; else R->d[i] = t->d[off + i]; }
    return r;
}
static void ae_tensor_set(ae_val v, const int64_t* idx, int n, ae_val x) {
    ae_tensorobj* t = AS_TENSOR(v);
    if (n != t->ndim) ae_panic("tensor element assignment needs one index per dimension");
    int64_t off = ae_tensor_flat_index(t, idx, n);
    if (t->isint && (x.tag == AE_INT || x.tag == AE_BOOL)) t->n[off] = !strcmp(t->dtype, "Bool") ? ae_as_int(x) != 0 : ae_as_int(x);
    else ae_tset_cast(t, off, x.tag == AE_BOOL ? (double)x.u.b : ae_as_float(x));
}
static ae_val ae_tensor_index(ae_val v, ae_val k) {            /* t[i] or t[a .. b] */
    ae_tensorobj* t = AS_TENSOR(v);
    if (k.tag == AE_RANGE) {
        int64_t lo, hi, n0 = t->ndim ? t->shape[0] : 0;
        ae_slice_bounds(AS_RANGE(k), n0, &lo, &hi);
        int64_t step = n0 ? t->size / n0 : 1;
        int64_t sh[AE_TMAXDIM]; sh[0] = hi - lo;
        for (int i = 1; i < t->ndim; i++) sh[i] = t->shape[i];
        ae_val r = ae_tensor_alloc(t->dtype, sh, t->ndim ? t->ndim : 1, t->device);
        ae_tensorobj* R = AS_TENSOR(r);
        for (int64_t i = 0; i < R->size; i++) { if (t->isint) R->n[i] = t->n[lo * step + i]; else R->d[i] = t->d[lo * step + i]; }
        return r;
    }
    int64_t i = ae_as_int(k);
    return ae_tensor_get(v, &i, 1);
}
static ae_val ae_tensor_index_n(ae_val v, int n, ae_val* ks) {
    int64_t idx[AE_TMAXDIM];
    if (n > AE_TMAXDIM) ae_panic("too many indices");
    for (int i = 0; i < n; i++) { if (ks[i].tag != AE_INT) ae_panic("tensor indices must be Int"); idx[i] = ks[i].u.i; }
    return ae_tensor_get(v, idx, n);
}
static ae_val ae_tensor_to_list_rec(ae_tensorobj* t, int64_t off, int dim) {
    int64_t n = t->shape[dim], step = 1;
    for (int k = dim + 1; k < t->ndim; k++) step *= t->shape[k];
    ae_val l = ae_list_newv(n);
    for (int64_t i = 0; i < n; i++)
        ae_list_append(l, dim == t->ndim - 1 ? ae_tensor_elem(t, off + i) : ae_tensor_to_list_rec(t, off + i * step, dim + 1));
    return l;
}
static ae_val ae_tensor_to_list(ae_val v) {
    ae_tensorobj* t = AS_TENSOR(v);
    if (!t->ndim) return ae_tensor_elem(t, 0);
    return ae_tensor_to_list_rec(t, 0, 0);
}
static int64_t ae_tensor_len(ae_val v) { ae_tensorobj* t = AS_TENSOR(v); return t->ndim ? t->shape[0] : 1; }
static ae_val ae_tensor_iter_item(ae_val v, int64_t i) {         /* `for x in t`: elements of a 1-D tensor, else rows */
    ae_tensorobj* t = AS_TENSOR(v);
    if (t->ndim <= 1) return ae_tensor_elem(t, i);
    return ae_tensor_get(v, &i, 1);
}
static int64_t ae_tensor_iter_len(ae_val v) { ae_tensorobj* t = AS_TENSOR(v); return t->ndim <= 1 ? t->size : t->shape[0]; }

/* ------------------------------------------------------------------ members and methods */
static const char* ae_dtype_arg(ae_val v) {
    if (v.tag == AE_STR) return ae_sdata(v);
    ae_type_panic("expected a dtype", v); return "f32";
}
static ae_val ae_tensor_member(ae_val v, const char* name, int* found) {
    ae_tensorobj* t = AS_TENSOR(v);
    *found = 1;
    if (!strcmp(name, "shape")) { ae_val r = ae_tuple_newv(t->ndim); for (int i = 0; i < t->ndim; i++) AS_TUPLE(r)->items[i] = ae_int(t->shape[i]); return r; }
    if (!strcmp(name, "T")) return ae_tensor_transpose(v);
    if (!strcmp(name, "dtype")) return ae_strv(t->dtype);
    if (!strcmp(name, "size")) return ae_int(t->size);
    if (!strcmp(name, "rank")) return ae_int(t->ndim);
    if (!strcmp(name, "device")) return ae_strv(t->device);
    if (!strcmp(name, "nbytes")) return ae_int(t->size * ae_dtype_bytes(t->dtype));
    *found = 0;
    return AE_NULLV;
}
static ae_val ae_tensor_to_device(ae_val v, ae_val dev) {
    ae_val s = ae_to_strv(dev);
    char d[8]; snprintf(d, sizeof d, "%s", ae_sdata(s));
    for (char* p = d; *p; p++) *p = (char)toupper((unsigned char)*p);
    ae_drop(s);
    return ae_tensor_copy_as(AS_TENSOR(v), AS_TENSOR(v)->dtype, d);
}
/* t.name(args): argv borrowed; *handled = 0 when the method does not exist */
static ae_val ae_tensor_method(ae_val v, const char* name, int argc, ae_val* argv, int* handled) {
    ae_tensorobj* t = AS_TENSOR(v);
    *handled = 1;
#define TM(s) (!strcmp(name, s))
    if (TM("transpose")) return ae_tensor_transpose(v);
    if (TM("sum")) return argc ? ae_tensor_sum(v, 1, ae_as_int(argv[0])) : ae_tensor_sum(v, 0, 0);
    if (TM("mean")) { ae_val s = ae_tensor_sum(v, 0, 0); double m = ae_as_float(s) / (double)t->size; return ae_float(m); }
    if (TM("max")) return ae_tensor_extreme(v, 1, 0);
    if (TM("min")) return ae_tensor_extreme(v, 0, 0);
    if (TM("argmax")) return ae_tensor_extreme(v, 1, 1);
    if (TM("reshape")) {
        int64_t sh[AE_TMAXDIM]; int nd;
        ae_shape_from_args(argc, argv, sh, &nd);
        return ae_tensor_reshape(v, sh, nd);
    }
    if (TM("to_list")) return ae_tensor_to_list(v);
    if (TM("item")) { if (t->size != 1) ae_panic("item() needs a 1-element tensor"); return ae_tensor_elem(t, 0); }
    if (TM("map")) {
        ae_val r = ae_tensor_alloc(t->dtype, t->shape, t->ndim, t->device);
        for (int64_t i = 0; i < t->size; i++) {
            ae_val a = ae_tensor_elem(t, i);
            ae_val y = ae_call(argv[0], 1, &a);
            ae_tensorobj* R = AS_TENSOR(r);
            if (R->isint && (y.tag == AE_INT || y.tag == AE_BOOL)) R->n[i] = !strcmp(R->dtype, "Bool") ? ae_as_int(y) != 0 : ae_as_int(y);
            else ae_tset_cast(R, i, y.tag == AE_BOOL ? (double)y.u.b : ae_as_float(y));
            ae_drop(y);
        }
        return r;
    }
    if (TM("matmul")) return ae_tensor_matmul(v, argv[0]);
    if (TM("relu")) return ae_tensor_map_c(v, ae_t_relu);
    if (TM("softmax")) return ae_tensor_softmax(v);
    if (TM("exp")) return ae_tensor_map_c(v, ae_t_exp);
    if (TM("log")) return ae_tensor_map_c(v, ae_t_log);
    if (TM("tanh")) return ae_tensor_map_c(v, ae_t_tanh);
    if (TM("sqrt")) return ae_tensor_map_c(v, ae_t_sqrt);
    if (TM("abs")) return ae_tensor_map_c(v, ae_t_abs);
    if (TM("to")) return ae_tensor_to_device(v, argv[0]);
    if (TM("cpu")) { ae_val d = ae_strv("CPU"); ae_val r = ae_tensor_to_device(v, d); ae_drop(d); return r; }
    if (TM("gpu")) { ae_val d = ae_strv("GPU"); ae_val r = ae_tensor_to_device(v, d); ae_drop(d); return r; }
    if (TM("allclose")) return ae_bool(ae_tensor_allclose(v, argv[0], argc > 1 ? ae_as_float(argv[1]) : 1e-3));
    if (TM("astype")) return ae_tensor_copy_as(t, ae_dtype_arg(argv[0]), NULL);
    if (TM("copy")) return ae_tensor_copy_as(t, t->dtype, NULL);
#undef TM
    *handled = 0;
    return AE_NULLV;
}

/* ------------------------------------------------------------------ builtins */
static const char* ae_kw_dtype(ae_val v, const char* dflt) { return v.tag == AE_NULL ? dflt : ae_dtype_arg(v); }
static const char* ae_kw_device(ae_val v, char* buf) {
    if (v.tag == AE_NULL) return NULL;
    ae_val s = ae_to_strv(v);
    snprintf(buf, 8, "%s", ae_sdata(s));
    for (char* p = buf; *p; p++) *p = (char)toupper((unsigned char)*p);
    ae_drop(s);
    return buf;
}
static ae_val ae_bi_tensor(ae_val data, ae_val dtype, ae_val device) {
    char dev[8];
    return ae_tensor_from(data, dtype.tag == AE_NULL ? NULL : ae_dtype_arg(dtype), ae_kw_device(device, dev));
}
static ae_val ae_bi_filled(double value, int argc, ae_val* argv, ae_val dtype, ae_val device) {
    int64_t sh[AE_TMAXDIM]; int nd; char dev[8];
    ae_shape_from_args(argc, argv, sh, &nd);
    return ae_tensor_full(sh, nd, value, 0, ae_kw_dtype(dtype, "f32"), ae_kw_device(device, dev));
}
static ae_val ae_bi_full(int argc, ae_val* argv, ae_val dtype) {
    int64_t sh[AE_TMAXDIM]; int nd = 0;
    if (argc > 1) ae_shape_from_args(argc - 1, argv, sh, &nd);
    ae_val v = argv[argc - 1];
    return ae_tensor_full(sh, nd, ae_as_float(v), v.tag == AE_INT, ae_kw_dtype(dtype, "f32"), NULL);
}
static ae_val ae_bi_eye(int64_t n, ae_val dtype) {
    int64_t sh[2] = {n, n};
    ae_val r = ae_tensor_alloc(ae_kw_dtype(dtype, "f32"), sh, 2, NULL);
    for (int64_t i = 0; i < n; i++) ae_tset_cast(AS_TENSOR(r), i * n + i, 1.0);
    return r;
}
static ae_val ae_bi_randn(int argc, ae_val* argv, ae_val dtype, ae_val seed, ae_val device) {
    int64_t sh[AE_TMAXDIM]; int nd; char dev[8];
    ae_shape_from_args(argc, argv, sh, &nd);
    return ae_tensor_randn(sh, nd, ae_kw_dtype(dtype, "f32"), seed.tag != AE_NULL, seed.tag == AE_NULL ? 0 : ae_as_int(seed),
                           ae_kw_device(device, dev));
}
static ae_val ae_bi_arange(int argc, ae_val* argv, ae_val dtype) {
    int64_t lo = 0, hi, st = 1;
    if (argc == 1) hi = ae_as_int(argv[0]);
    else { lo = ae_as_int(argv[0]); hi = ae_as_int(argv[1]); if (argc > 2) st = ae_as_int(argv[2]); }
    if (st == 0) ae_panic("range() step cannot be zero");
    int64_t n = 0;
    for (int64_t x = lo; st > 0 ? x < hi : x > hi; x += st) n++;
    int64_t sh[1] = {n};
    ae_val r = ae_tensor_alloc(ae_kw_dtype(dtype, "f32"), sh, 1, NULL);
    int64_t i = 0;
    for (int64_t x = lo; st > 0 ? x < hi : x > hi; x += st) ae_tset_cast(AS_TENSOR(r), i++, (double)x);
    return r;
}
static ae_val ae_bi_relu(ae_val v) {
    if (v.tag == AE_TENSOR) return ae_tensor_map_c(v, ae_t_relu);
    double x = ae_as_float(v);
    return x > 0 ? ae_dup(v) : ae_float(0.0);
}
static ae_val ae_bi_sigmoid(ae_val v) {
    if (v.tag == AE_TENSOR) return ae_tensor_map_c(v, ae_t_sigmoid);
    return ae_float(ae_t_sigmoid(ae_as_float(v)));
}
static ae_val ae_bi_softmax(ae_val v) { if (v.tag != AE_TENSOR) ae_type_panic("softmax() needs a Tensor", v); return ae_tensor_softmax(v); }
static ae_val ae_bi_transpose(ae_val v) { if (v.tag != AE_TENSOR) ae_type_panic("transpose() needs a Tensor", v); return ae_tensor_transpose(v); }

static ae_val ae_tensor_copy_any(ae_val v) { return ae_tensor_copy_as(AS_TENSOR(v), AS_TENSOR(v)->dtype, NULL); }
/* t[i, j] = x and t[i, j] (multi-index); lists index one level at a time like the AVM */
static ae_val ae_v_index_n(ae_val o, int n, ae_val* ks) {
    if (o.tag == AE_TENSOR) return ae_tensor_index_n(o, n, ks);
    if (o.tag == AE_LIST) {
        ae_val cur = ae_dup(o);
        for (int i = 0; i < n; i++) { ae_val nx = ae_v_index(cur, ks[i]); ae_drop(cur); cur = nx; }
        return cur;
    }
    char m[160]; snprintf(m, sizeof m, "multi-dimensional indexing is not supported on %s", ae_tag_name(o));
    ae_panic(ae_strn(m, strlen(m))); return AE_NULLV;
}
static void ae_v_setindex_n(ae_val* slot, int n, ae_val* ks, ae_val v) {
    if (slot->tag != AE_TENSOR) {
        char m[160]; snprintf(m, sizeof m, "multi-dimensional index assignment is not supported on %s", ae_tag_name(*slot));
        ae_panic(ae_strn(m, strlen(m)));
    }
    ae_make_unique(slot);
    int64_t idx[AE_TMAXDIM];
    for (int i = 0; i < n && i < AE_TMAXDIM; i++) { if (ks[i].tag != AE_INT) ae_panic("tensor indices must be Int"); idx[i] = ks[i].u.i; }
    ae_tensor_set(*slot, idx, n, v);
    ae_drop(v);
}

/* ------------------------------------------------------------------ builtins over tensors and autodiff helpers */
static ae_val ae_tensor_unary(const char* name, ae_val v) {       /* exp(t), log(t), ... (borrowed t) */
    if (!strcmp(name, "exp")) return ae_tensor_map_c(v, ae_t_exp);
    if (!strcmp(name, "log")) return ae_tensor_map_c(v, ae_t_log);
    if (!strcmp(name, "tanh")) return ae_tensor_map_c(v, ae_t_tanh);
    if (!strcmp(name, "sqrt")) return ae_tensor_map_c(v, ae_t_sqrt);
    if (!strcmp(name, "abs")) return ae_tensor_map_c(v, ae_t_abs);
    if (!strcmp(name, "relu")) return ae_tensor_map_c(v, ae_t_relu);
    if (!strcmp(name, "sigmoid")) return ae_tensor_map_c(v, ae_t_sigmoid);
    if (!strcmp(name, "softmax")) return ae_tensor_softmax(v);
    if (!strcmp(name, "transpose")) return ae_tensor_transpose(v);
    ae_panic("unknown tensor function"); return AE_NULLV;
}
static ae_val ae_tensor_mean(ae_val v) {
    ae_val s = ae_tensor_sum(v, 0, 0);
    double m = ae_as_float(s) / (double)AS_TENSOR(v)->size;
    return ae_float(m);
}
/* max(a, b) / min(a, b) with a tensor operand: element-wise like Python's max(x, y) */
static ae_val ae_tensor_maxmin(ae_val a, ae_val b, int is_max) {
    if (a.tag == AE_TENSOR && b.tag == AE_TENSOR) return ae_tensor_binop(is_max ? 'M' : 'm', a, b);
    ae_val tv = a.tag == AE_TENSOR ? a : b, sv = a.tag == AE_TENSOR ? b : a;
    ae_tensorobj* t = AS_TENSOR(tv);
    double s = ae_as_float(sv);
    ae_val r = ae_tensor_alloc(t->dtype, t->shape, t->ndim, t->device);
    ae_tensorobj* R = AS_TENSOR(r);
    for (int64_t i = 0; i < t->size; i++) {
        double x = ae_tget(t, i);
        int keep = is_max ? x > s : x < s;
        if (t->isint) R->n[i] = keep ? t->n[i] : ae_tensor_int_of(t->dtype, s);
        else R->d[i] = keep ? t->d[i] : ae_round_dtype(t->dtype, s);
    }
    return r;
}
static ae_val ae_ad_acc(ae_val acc, ae_val g) {                    /* owned args */
    if (acc.tag == AE_NULL) return g;
    ae_val r = ae_v_binop('+', acc, g); ae_drop(acc); ae_drop(g); return r;
}
static ae_val ae_ad_unb(ae_val g, ae_val like) {                   /* sum the broadcast dimensions back out */
    if (g.tag == AE_TENSOR && like.tag != AE_TENSOR) { ae_val r = ae_tensor_sum(g, 0, 0); ae_drop(g); ae_drop(like); return r; }
    if (g.tag == AE_TENSOR && like.tag == AE_TENSOR) {
        ae_tensorobj *G = AS_TENSOR(g), *Lk = AS_TENSOR(like);
        if (!ae_shape_eq(G->shape, G->ndim, Lk->shape, Lk->ndim)) {
            ae_val out = g;
            while (AS_TENSOR(out)->ndim > Lk->ndim) { ae_val s = ae_tensor_sum(out, 1, 0); ae_drop(out); out = s; }
            for (int i = 0; i < AS_TENSOR(out)->ndim && i < Lk->ndim; i++) {
                ae_tensorobj* O = AS_TENSOR(out);
                if (Lk->shape[i] == 1 && O->shape[i] != 1) {
                    int64_t sh[AE_TMAXDIM]; int nd = O->ndim;
                    for (int k = 0; k < nd; k++) sh[k] = O->shape[k];
                    sh[i] = 1;
                    ae_val s = ae_tensor_sum(out, 1, i);
                    ae_val rs = ae_tensor_reshape(s, sh, nd);
                    ae_drop(s); ae_drop(out); out = rs;
                }
            }
            ae_drop(like);
            return out;
        }
    }
    ae_drop(like);
    return g;
}
static ae_val ae_ad_bcast(ae_val g, ae_val like) {
    if (like.tag == AE_TENSOR) {
        if (g.tag == AE_TENSOR) { ae_drop(like); return g; }
        ae_tensorobj* Lk = AS_TENSOR(like);
        ae_val r = ae_tensor_full(Lk->shape, Lk->ndim, ae_as_float(g), 0, Lk->dtype, NULL);
        ae_drop(g); ae_drop(like); return r;
    }
    ae_drop(like);
    return g;
}
static ae_val ae_ad_maxg(ae_val a, ae_val b, ae_val dz, ae_val first) {
    int fst = ae_as_bool(first);
    ae_val tv = a.tag == AE_TENSOR ? a : b.tag == AE_TENSOR ? b : dz.tag == AE_TENSOR ? dz : AE_NULLV;
    ae_val r;
    if (tv.tag == AE_TENSOR) {
        ae_tensorobj* T = AS_TENSOR(tv);
        r = ae_tensor_alloc(T->dtype, T->shape, T->ndim, NULL);
        ae_tensorobj* R = AS_TENSOR(r);
        for (int64_t i = 0; i < R->size; i++) {
            double x = a.tag == AE_TENSOR ? ae_tget(AS_TENSOR(a), ae_bcast_off(AS_TENSOR(a), R->shape, R->ndim, i)) : ae_as_float(a);
            double y = b.tag == AE_TENSOR ? ae_tget(AS_TENSOR(b), ae_bcast_off(AS_TENSOR(b), R->shape, R->ndim, i)) : ae_as_float(b);
            double d = dz.tag == AE_TENSOR ? ae_tget(AS_TENSOR(dz), ae_bcast_off(AS_TENSOR(dz), R->shape, R->ndim, i)) : ae_as_float(dz);
            ae_tset_cast(R, i, fst ? (x > y ? d : 0.0) : (!(x > y) ? d : 0.0));
        }
    } else {
        double x = ae_as_float(a), y = ae_as_float(b), d = ae_as_float(dz);
        r = ae_float(fst ? (x > y ? d : 0.0) : (!(x > y) ? d : 0.0));
    }
    ae_drop(a); ae_drop(b); ae_drop(dz); ae_drop(first);
    return r;
}
static ae_val ae_ad_zeros_like(ae_val v) {
    ae_val r = v.tag == AE_TENSOR ? ae_tensor_full(AS_TENSOR(v)->shape, AS_TENSOR(v)->ndim, 0.0, 0, AS_TENSOR(v)->dtype, NULL)
                                  : ae_float(0.0);
    ae_drop(v); return r;
}
static double ae_ad_size(ae_val v) { double r = v.tag == AE_TENSOR ? (double)AS_TENSOR(v)->size : 1.0; ae_drop(v); return r; }
static ae_val ae_ad_softmax_grad(ae_val s, ae_val dz) {
    if (s.tag != AE_TENSOR) { ae_drop(s); ae_drop(dz); return ae_float(0.0); }
    ae_tensorobj* S = AS_TENSOR(s);
    int64_t n = S->ndim ? S->shape[S->ndim - 1] : 1;
    ae_val r = ae_tensor_alloc(S->dtype, S->shape, S->ndim, NULL);
    ae_tensorobj* R = AS_TENSOR(r);
    for (int64_t row = 0; row < S->size; row += n) {
        double dot = 0;
        for (int64_t i = 0; i < n; i++) dot += ae_tget(S, row + i) * (dz.tag == AE_TENSOR ? ae_tget(AS_TENSOR(dz), row + i) : ae_as_float(dz));
        for (int64_t i = 0; i < n; i++) {
            double g = dz.tag == AE_TENSOR ? ae_tget(AS_TENSOR(dz), row + i) : ae_as_float(dz);
            ae_tset_cast(R, row + i, ae_tget(S, row + i) * (g - dot));
        }
    }
    ae_drop(s); ae_drop(dz);
    return r;
}

/* ==========================================================================
 * Aether native runtime: @gpu functions on the GPU from compiled programs.
 *
 * The compiler lowers each @gpu function into the same fused kernel plan the AVM executes
 * (aether.gpu.make_plan): SSA primitives grouped into kernels. At a call, this runtime runs the plan on
 * the first available backend -- CUDA (driver API, PTX JIT-compiled by the driver), then OpenCL -- and
 * falls back to the function's compiled CPU body when no GPU is present or the plan does not apply,
 * exactly like `ae run`. Kernel text is produced at the call (it depends on which operands are tensors
 * and how they broadcast) by the same rules as aether/gpu.py (OpenCL C) and aether/ptx.py (PTX), so a
 * native program launches the very kernels the AVM launches. Values are f32 on the device; the result
 * is rounded to the dtype of the first tensor argument when read, as the AVM does.
 * ========================================================================== */
#if !defined(__wasm__) && !defined(AE_NO_THREADS)
#  define AE_GPU 1
#endif
#include <stdarg.h>

/* ------------------------------------------------------------------ telemetry (`telemetry()`) */
enum { AE_TM_GPU_LAUNCHES, AE_TM_FUSED_KERNELS, AE_TM_RPC_CALLS, AE_TM_RPC_BYTES, AE_TM_FIBERS_SPAWNED, AE_TM_STEALS,
       AE_TM_CONTEXT_SWITCHES, AE_TM_JIT_COMPILED, AE_TM_GPU_OFFLOADED, AE_TM_GPU_CPU_FALLBACKS, AE_TM_GPU_KERNEL_LAUNCHES,
       AE_TM_GPU_CUDA_CALLS, AE_TM_GPU_OPENCL_CALLS, AE_TM_GPU_ERRORS, AE_TM_N };
static const char* const ae_tm_names[AE_TM_N] = {"gpu_launches", "fused_kernels", "rpc_calls", "rpc_bytes",
    "fibers_spawned", "steals", "context_switches", "jit_compiled", "gpu_offloaded_calls", "gpu_cpu_fallbacks",
    "gpu_kernel_launches", "gpu_cuda_calls", "gpu_opencl_calls", "gpu_errors"};
static volatile long ae_tm[AE_TM_N];
static inline void ae_tm_add(int k, long n) { __atomic_add_fetch(&ae_tm[k], n, __ATOMIC_RELAXED); }
static ae_val ae_telemetry_map(void) {
    ae_val m = ae_map_newv();
    for (int i = 0; i < AE_TM_N; i++) {
        long v = __atomic_load_n(&ae_tm[i], __ATOMIC_RELAXED);
        if (i == AE_TM_FIBERS_SPAWNED) v = ae_fibers_spawned_total();
        if (i == AE_TM_STEALS) v = ae_sched_steals_total();
        if (i >= AE_TM_GPU_CUDA_CALLS && v == 0) continue;     /* like the AVM: these appear once used */
        ae_map_put(m, ae_strv(ae_tm_names[i]), ae_int(v));
    }
    return m;
}

/* ------------------------------------------------------------------ the plan (generated by the compiler) */
enum { AE_GOP_CONST, AE_GOP_MATMUL, AE_GOP_SUM, AE_GOP_MEAN, AE_GOP_SOFTMAX, AE_GOP_TRANSPOSE,
       AE_GOP_NEG, AE_GOP_EXP, AE_GOP_LOG, AE_GOP_TANH, AE_GOP_SQRT, AE_GOP_RELU, AE_GOP_SIGMOID, AE_GOP_COPY,
       AE_GOP_ADD, AE_GOP_SUB, AE_GOP_MUL, AE_GOP_DIV, AE_GOP_MAX, AE_GOP_MIN, AE_GOP_POW };
typedef struct { int target; int op; int nargs; int arg[2]; double cval[2]; } ae_gprim;   /* arg -1: constant cval */
typedef struct {
    const char* fn;
    int nslots;
    int nparams; const int* param_slot;
    int nprims; const ae_gprim* prims;
    int ngroups; const int* gstart; const int* glen; const int* gprims;
    int ret_slot;
    const char* const* slot_name;
} ae_gplan;

#ifdef AE_GPU
#  ifdef _WIN32
#    define AE_DLOPEN(n) ((void*)LoadLibraryA(n))
#    define AE_DLSYM(h, s) ((void*)GetProcAddress((HMODULE)(h), s))
#  else
#    include <dlfcn.h>
#    define AE_DLOPEN(n) dlopen(n, RTLD_NOW | RTLD_LOCAL)
#    define AE_DLSYM(h, s) dlsym(h, s)
#  endif

/* ------------------------------------------------------------------ device values */
typedef struct { int kind; double s; void* buf; int ndim; int64_t shape[AE_TMAXDIM]; int64_t size; } ae_gval;  /* kind 1 scalar, 2 tensor */
typedef struct { char* p; size_t n, cap; } ae_sb;
static void ae_sb_put(ae_sb* b, const char* s) {
    size_t l = strlen(s);
    if (b->n + l + 1 > b->cap) { b->cap = (b->n + l + 1) * 2; b->p = (char*)realloc(b->p, b->cap); }
    memcpy(b->p + b->n, s, l + 1); b->n += l;
}
static void ae_sb_fmt(ae_sb* b, const char* fmt, ...) {
    char tmp[1024]; va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap); ae_sb_put(b, tmp);
}
static int64_t ae_gsize(const int64_t* sh, int nd) { int64_t n = 1; for (int i = 0; i < nd; i++) n *= sh[i]; return n; }
static int ae_gop_unary(int op) { return op >= AE_GOP_NEG && op <= AE_GOP_COPY; }
static int ae_gop_binary(int op) { return op >= AE_GOP_ADD && op <= AE_GOP_POW; }
static const char* ae_gop_name(int op) {
    static const char* const n[] = {"const", "matmul", "sum", "mean", "softmax", "transpose", "neg", "exp", "log",
                                    "tanh", "sqrt", "relu", "sigmoid", "copy", "add", "sub", "mul", "div", "max", "min", "pow"};
    return n[op];
}

/* a backend: CUDA or OpenCL */
typedef struct {
    int kind;                                  /* 1 CUDA, 2 OpenCL */
    const char* name;
    void* (*alloc)(int64_t count);
    void* (*upload)(const float* data, int64_t count);
    int (*download)(void* buf, float* out, int64_t count);
    void (*release)(void* buf);
} ae_gdev;
static char ae_gpu_err[512];
static int ae_gpu_failed;                      /* a driver call failed during this call */

/* ================================================================== CUDA (driver API) */
typedef int (*cuInit_t)(unsigned); typedef int (*cuDeviceGetCount_t)(int*); typedef int (*cuDeviceGet_t)(int*, int);
typedef int (*cuCtxCreate_t)(void**, unsigned, int); typedef int (*cuCtxSetCurrent_t)(void*);
typedef int (*cuDeviceGetAttribute_t)(int*, int, int); typedef int (*cuModuleLoadDataEx_t)(void**, const void*, unsigned, void*, void**);
typedef int (*cuModuleGetFunction_t)(void**, void*, const char*); typedef int (*cuMemAlloc_t)(unsigned long long*, size_t);
typedef int (*cuMemFree_t)(unsigned long long); typedef int (*cuMemcpyHtoD_t)(unsigned long long, const void*, size_t);
typedef int (*cuMemcpyDtoH_t)(void*, unsigned long long, size_t); typedef int (*cuMemsetD32_t)(unsigned long long, unsigned, size_t);
typedef int (*cuLaunchKernel_t)(void*, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, void*, void**, void**);
typedef int (*cuCtxSynchronize_t)(void); typedef int (*cuMemGetInfo_t)(size_t*, size_t*);
static struct {
    int ready, ok; void* lib; void* ctx; int major, minor; char target[16];
    cuInit_t Init; cuDeviceGetCount_t DeviceGetCount; cuDeviceGet_t DeviceGet; cuCtxCreate_t CtxCreate; cuCtxSetCurrent_t CtxSetCurrent;
    cuDeviceGetAttribute_t DeviceGetAttribute; cuModuleLoadDataEx_t ModuleLoadDataEx; cuModuleGetFunction_t ModuleGetFunction;
    cuMemAlloc_t MemAlloc; cuMemFree_t MemFree; cuMemcpyHtoD_t MemcpyHtoD; cuMemcpyDtoH_t MemcpyDtoH; cuMemsetD32_t MemsetD32;
    cuLaunchKernel_t LaunchKernel; cuCtxSynchronize_t CtxSynchronize; cuMemGetInfo_t MemGetInfo;
} ae_cu;
static int ae_cu_check(int r, const char* what) {
    if (r == 0) return 1;
    snprintf(ae_gpu_err, sizeof ae_gpu_err, "%s failed with CUDA error %d", what, r);
    ae_gpu_failed = 1;
    return 0;
}
static int ae_cuda_open(void) {
    if (ae_cu.ready) return ae_cu.ok;
    ae_cu.ready = 1;
#  ifdef _WIN32
    ae_cu.lib = AE_DLOPEN("nvcuda.dll");
#  else
    ae_cu.lib = AE_DLOPEN("libcuda.so.1");
#  endif
    if (!ae_cu.lib) return 0;
#  define CUSYM(f, n) if (!(ae_cu.f = (n##_t)AE_DLSYM(ae_cu.lib, #n))) return 0;
#  define CUSYM2(f, n, s) if (!(ae_cu.f = (n##_t)AE_DLSYM(ae_cu.lib, s))) return 0;
    CUSYM(Init, cuInit) CUSYM(DeviceGetCount, cuDeviceGetCount) CUSYM(DeviceGet, cuDeviceGet)
    CUSYM2(CtxCreate, cuCtxCreate, "cuCtxCreate_v2") CUSYM(CtxSetCurrent, cuCtxSetCurrent)
    CUSYM(DeviceGetAttribute, cuDeviceGetAttribute) CUSYM(ModuleLoadDataEx, cuModuleLoadDataEx)
    CUSYM(ModuleGetFunction, cuModuleGetFunction) CUSYM2(MemAlloc, cuMemAlloc, "cuMemAlloc_v2")
    CUSYM2(MemFree, cuMemFree, "cuMemFree_v2") CUSYM2(MemcpyHtoD, cuMemcpyHtoD, "cuMemcpyHtoD_v2")
    CUSYM2(MemcpyDtoH, cuMemcpyDtoH, "cuMemcpyDtoH_v2") CUSYM2(MemsetD32, cuMemsetD32, "cuMemsetD32_v2")
    CUSYM(LaunchKernel, cuLaunchKernel) CUSYM(CtxSynchronize, cuCtxSynchronize) CUSYM2(MemGetInfo, cuMemGetInfo, "cuMemGetInfo_v2")
#  undef CUSYM
#  undef CUSYM2
    if (ae_cu.Init(0) != 0) return 0;
    int n = 0;
    if (ae_cu.DeviceGetCount(&n) != 0 || n < 1) return 0;
    /* $AETHER_CUDA_DEVICE, else the device with the most free memory (as aether.cuda does) */
    int pick = 0;
    const char* env = getenv("AETHER_CUDA_DEVICE");
    if (env) pick = atoi(env);
    else if (n > 1) {
        size_t best = 0;
        for (int i = 0; i < n; i++) {
            int d; void* c = NULL; size_t fr = 0, tot = 0;
            if (ae_cu.DeviceGet(&d, i) != 0 || ae_cu.CtxCreate(&c, 0, d) != 0) continue;
            ae_cu.MemGetInfo(&fr, &tot);
            if (fr > best) { best = fr; pick = i; }
        }
    }
    if (pick < 0 || pick >= n) return 0;
    int dev;
    if (ae_cu.DeviceGet(&dev, pick) != 0) return 0;
    if (ae_cu.CtxCreate(&ae_cu.ctx, 0, dev) != 0) return 0;
    ae_cu.DeviceGetAttribute(&ae_cu.major, 75, dev);     /* CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR */
    ae_cu.DeviceGetAttribute(&ae_cu.minor, 76, dev);
    if (ae_cu.major * 10 + ae_cu.minor < 75) { ae_cu.major = 7; ae_cu.minor = 5; }   /* tanh.approx needs sm_75 */
    snprintf(ae_cu.target, sizeof ae_cu.target, "sm_%d%d", ae_cu.major, ae_cu.minor);
    ae_cu.ok = 1;
    return 1;
}
static void* ae_cu_alloc(int64_t count) {
    unsigned long long p = 0;
    if (!ae_cu_check(ae_cu.MemAlloc(&p, (size_t)(count > 0 ? count : 1) * 4), "cuMemAlloc")) return NULL;
    return (void*)(uintptr_t)p;
}
static void* ae_cu_upload(const float* d, int64_t count) {
    void* p = ae_cu_alloc(count);
    if (p && count && !ae_cu_check(ae_cu.MemcpyHtoD((unsigned long long)(uintptr_t)p, d, (size_t)count * 4), "cuMemcpyHtoD")) return NULL;
    return p;
}
static int ae_cu_download(void* b, float* out, int64_t count) {
    if (!ae_cu_check(ae_cu.CtxSynchronize(), "cuCtxSynchronize")) return 0;
    return !count || ae_cu_check(ae_cu.MemcpyDtoH(out, (unsigned long long)(uintptr_t)b, (size_t)count * 4), "cuMemcpyDtoH");
}
static void ae_cu_release(void* b) { if (b) ae_cu.MemFree((unsigned long long)(uintptr_t)b); }
static const ae_gdev ae_cuda_dev = {1, "CUDA", ae_cu_alloc, ae_cu_upload, ae_cu_download, ae_cu_release};

/* ================================================================== OpenCL */
typedef int (*clGetPlatformIDs_t)(unsigned, void**, unsigned*); typedef int (*clGetDeviceIDs_t)(void*, uint64_t, unsigned, void**, unsigned*);
typedef void* (*clCreateContext_t)(void*, unsigned, void**, void*, void*, int*); typedef void* (*clCreateCommandQueue_t)(void*, void*, uint64_t, int*);
typedef void* (*clCreateProgramWithSource_t)(void*, unsigned, const char**, const size_t*, int*);
typedef int (*clBuildProgram_t)(void*, unsigned, void**, const char*, void*, void*);
typedef int (*clGetProgramBuildInfo_t)(void*, void*, unsigned, size_t, void*, size_t*);
typedef void* (*clCreateKernel_t)(void*, const char*, int*); typedef void* (*clCreateBuffer_t)(void*, uint64_t, size_t, void*, int*);
typedef int (*clSetKernelArg_t)(void*, unsigned, size_t, const void*);
typedef int (*clEnqueueNDRangeKernel_t)(void*, void*, unsigned, const size_t*, const size_t*, const size_t*, unsigned, void*, void*);
typedef int (*clEnqueueReadBuffer_t)(void*, void*, unsigned, size_t, size_t, void*, unsigned, void*, void*);
typedef int (*clFinish_t)(void*); typedef int (*clReleaseMemObject_t)(void*);
static struct {
    int ready, ok; void* lib; void* ctx; void* queue; void* device;
    clGetPlatformIDs_t GetPlatformIDs; clGetDeviceIDs_t GetDeviceIDs; clCreateContext_t CreateContext;
    clCreateCommandQueue_t CreateCommandQueue; clCreateProgramWithSource_t CreateProgramWithSource; clBuildProgram_t BuildProgram;
    clGetProgramBuildInfo_t GetProgramBuildInfo; clCreateKernel_t CreateKernel; clCreateBuffer_t CreateBuffer;
    clSetKernelArg_t SetKernelArg; clEnqueueNDRangeKernel_t EnqueueNDRangeKernel; clEnqueueReadBuffer_t EnqueueReadBuffer;
    clFinish_t Finish; clReleaseMemObject_t ReleaseMemObject;
} ae_cl;
static int ae_cl_check(int r, const char* what) {
    if (r == 0) return 1;
    snprintf(ae_gpu_err, sizeof ae_gpu_err, "%s failed with OpenCL error %d", what, r);
    ae_gpu_failed = 1;
    return 0;
}
static int ae_opencl_open(void) {
    if (ae_cl.ready) return ae_cl.ok;
    ae_cl.ready = 1;
#  ifdef _WIN32
    ae_cl.lib = AE_DLOPEN("OpenCL.dll");
#  else
    ae_cl.lib = AE_DLOPEN("libOpenCL.so.1");
#  endif
    if (!ae_cl.lib) return 0;
#  define CLSYM(f) if (!(ae_cl.f = (cl##f##_t)AE_DLSYM(ae_cl.lib, "cl" #f))) return 0;
    CLSYM(GetPlatformIDs) CLSYM(GetDeviceIDs) CLSYM(CreateContext) CLSYM(CreateCommandQueue) CLSYM(CreateProgramWithSource)
    CLSYM(BuildProgram) CLSYM(GetProgramBuildInfo) CLSYM(CreateKernel) CLSYM(CreateBuffer) CLSYM(SetKernelArg)
    CLSYM(EnqueueNDRangeKernel) CLSYM(EnqueueReadBuffer) CLSYM(Finish) CLSYM(ReleaseMemObject)
#  undef CLSYM
    unsigned np = 0;
    if (ae_cl.GetPlatformIDs(0, NULL, &np) != 0 || !np) return 0;
    void* plats[16]; if (np > 16) np = 16;
    ae_cl.GetPlatformIDs(np, plats, NULL);
    uint64_t kinds[2] = {4 /* GPU */, 0xFFFFFFFFull /* ALL */};
    for (int k = 0; k < 2 && !ae_cl.device; k++)
        for (unsigned i = 0; i < np && !ae_cl.device; i++) {
            unsigned nd = 0; void* d;
            if (ae_cl.GetDeviceIDs(plats[i], kinds[k], 1, &d, &nd) == 0 && nd) ae_cl.device = d;
        }
    if (!ae_cl.device) return 0;
    int err = 0;
    ae_cl.ctx = ae_cl.CreateContext(NULL, 1, &ae_cl.device, NULL, NULL, &err);
    if (!ae_cl.ctx || err) return 0;
    ae_cl.queue = ae_cl.CreateCommandQueue(ae_cl.ctx, ae_cl.device, 0, &err);
    if (!ae_cl.queue || err) return 0;
    ae_cl.ok = 1;
    return 1;
}
static void* ae_cl_alloc(int64_t count) {
    int err = 0;
    void* b = ae_cl.CreateBuffer(ae_cl.ctx, 1 /* READ_WRITE */, (size_t)(count > 0 ? count : 1) * 4, NULL, &err);
    if (!ae_cl_check(err, "clCreateBuffer")) return NULL;
    return b;
}
static void* ae_cl_upload(const float* d, int64_t count) {
    int err = 0;
    float dummy = 0;
    void* b = ae_cl.CreateBuffer(ae_cl.ctx, 1 | (1 << 5) /* READ_WRITE | COPY_HOST_PTR */, (size_t)(count > 0 ? count : 1) * 4,
                                 (void*)(count ? d : &dummy), &err);
    if (!ae_cl_check(err, "clCreateBuffer")) return NULL;
    return b;
}
static int ae_cl_download(void* b, float* out, int64_t count) {
    return !count || ae_cl_check(ae_cl.EnqueueReadBuffer(ae_cl.queue, b, 1, 0, (size_t)count * 4, out, 0, NULL, NULL), "clEnqueueReadBuffer");
}
static void ae_cl_release(void* b) { if (b) ae_cl.ReleaseMemObject(b); }
static const ae_gdev ae_opencl_dev = {2, "OpenCL", ae_cl_alloc, ae_cl_upload, ae_cl_download, ae_cl_release};

/* kernel caches: source text -> compiled kernel */
typedef struct ae_kcache { char* src; char* name; void* kernel; struct ae_kcache* next; } ae_kcache;
static ae_kcache* ae_kcache_head = NULL;
static void* ae_kcache_get(const char* src, const char* name) {
    for (ae_kcache* c = ae_kcache_head; c; c = c->next) if (!strcmp(c->src, src) && !strcmp(c->name, name)) return c->kernel;
    return NULL;
}
static void ae_kcache_put(const char* src, const char* name, void* k) {
    ae_kcache* c = (ae_kcache*)malloc(sizeof *c);
    c->src = (char*)malloc(strlen(src) + 1); strcpy(c->src, src);
    c->name = (char*)malloc(strlen(name) + 1); strcpy(c->name, name);
    c->kernel = k; c->next = ae_kcache_head; ae_kcache_head = c;
}
static void* ae_cl_kernel(const char* src, const char* name) {
    void* k = ae_kcache_get(src, name);
    if (k) return k;
    int err = 0;
    void* prog = ae_cl.CreateProgramWithSource(ae_cl.ctx, 1, &src, NULL, &err);
    if (!ae_cl_check(err, "clCreateProgramWithSource")) return NULL;
    if (ae_cl.BuildProgram(prog, 1, &ae_cl.device, "-cl-fast-relaxed-math", NULL, NULL) != 0) {
        char log[400] = {0};
        ae_cl.GetProgramBuildInfo(prog, ae_cl.device, 0x1183, sizeof log - 1, log, NULL);
        snprintf(ae_gpu_err, sizeof ae_gpu_err, "clBuildProgram failed: %s", log);
        ae_gpu_failed = 1;
        return NULL;
    }
    k = ae_cl.CreateKernel(prog, name, &err);
    if (!ae_cl_check(err, "clCreateKernel")) return NULL;
    ae_kcache_put(src, name, k);
    return k;
}
static void* ae_cu_function(const char* ptx, const char* name) {
    void* f = ae_kcache_get(ptx, name);
    if (f) return f;
    void* mod = NULL;
    if (!ae_cu_check(ae_cu.ModuleLoadDataEx(&mod, ptx, 0, NULL, NULL), "cuModuleLoadDataEx")) return NULL;
    if (!ae_cu_check(ae_cu.ModuleGetFunction(&f, mod, name), "cuModuleGetFunction")) return NULL;
    ae_kcache_put(ptx, name, f);
    return f;
}

/* ================================================================== kernel source: OpenCL C (aether/gpu.py) */
static void ae_cfloat(char* out, size_t cap, double x) {     /* gpu.cfloat */
    if (x != x) { snprintf(out, cap, "NAN"); return; }
    if (isinf(x)) { snprintf(out, cap, x > 0 ? "INFINITY" : "(-INFINITY)"); return; }
    const char* r = ae_f64_str(x);
    if (!strchr(r, 'e') && !strchr(r, '.')) snprintf(out, cap, "(%s.0f)", r); else snprintf(out, cap, "(%sf)", r);
}
static const char* ae_unary_c(int op) {
    switch (op) {
    case AE_GOP_NEG: return "(-%s)"; case AE_GOP_EXP: return "exp(%s)"; case AE_GOP_LOG: return "log(%s)";
    case AE_GOP_TANH: return "tanh(%s)"; case AE_GOP_SQRT: return "sqrt(%s)"; case AE_GOP_RELU: return "fmax(%s, 0.0f)";
    case AE_GOP_SIGMOID: return "(1.0f / (1.0f + exp(-(%s))))"; default: return "%s";
    }
}
static const char* ae_binary_c(int op) {
    switch (op) {
    case AE_GOP_ADD: return "(%s + %s)"; case AE_GOP_SUB: return "(%s - %s)"; case AE_GOP_MUL: return "(%s * %s)";
    case AE_GOP_DIV: return "(%s / %s)"; case AE_GOP_MAX: return "fmax(%s, %s)"; case AE_GOP_MIN: return "fmin(%s, %s)";
    default: return "pow(%s, %s)";
    }
}
typedef struct { int tensors[16]; int ntensors; int scalars[16]; int nscalars; } ae_epi_io;
static void ae_io_add(int* arr, int* n, int slot) { for (int i = 0; i < *n; i++) if (arr[i] == slot) return; if (*n < 16) arr[(*n)++] = slot; }
/* gpu.Epilogue.build: returns 0 when an operand's broadcast has no lowering (GPUUnsupported) */
static int ae_cl_epilogue(const ae_gplan* P, const int* ops, int nops, int start_slot, const char* value, const int64_t* shape,
                          int nd, ae_gval* env, ae_epi_io* io, char** out_expr) {
    char* cur = (char*)malloc(strlen(value ? value : "") + 1); strcpy(cur, value ? value : "");
    int cur_slot = start_slot;
    for (int o = 0; o < nops; o++) {
        const ae_gprim* p = &P->prims[ops[o]];
        char args[2][1024];
        for (int a = 0; a < p->nargs; a++) {
            int s = p->arg[a];
            if (s < 0) { ae_cfloat(args[a], sizeof args[a], p->cval[a]); continue; }
            if (s == cur_slot) { snprintf(args[a], sizeof args[a], "%s", cur); continue; }
            ae_gval* v = &env[s];
            const char* nm = P->slot_name[s];
            if (v->kind == 2) {
                if (ae_shape_eq(v->shape, v->ndim, shape, nd)) {
                    if (nd == 2) snprintf(args[a], sizeof args[a], "in_%s[row * N + col]", nm);
                    else snprintf(args[a], sizeof args[a], "in_%s[col]", nm);
                } else if (v->ndim == 1 && nd == 2 && v->shape[0] == shape[1]) snprintf(args[a], sizeof args[a], "in_%s[col]", nm);
                else if (v->ndim == 2 && nd == 2 && v->shape[0] == shape[0] && v->shape[1] == 1) snprintf(args[a], sizeof args[a], "in_%s[row]", nm);
                else { free(cur); return 0; }
                ae_io_add(io->tensors, &io->ntensors, s);
            } else {
                snprintf(args[a], sizeof args[a], "s_%s", nm);
                ae_io_add(io->scalars, &io->nscalars, s);
            }
        }
        char buf[4096];
        if (ae_gop_unary(p->op)) snprintf(buf, sizeof buf, ae_unary_c(p->op), args[0]);
        else if (ae_gop_binary(p->op)) snprintf(buf, sizeof buf, ae_binary_c(p->op), args[0], args[1]);
        else { free(cur); return 0; }
        cur = (char*)realloc(cur, strlen(buf) + 1); strcpy(cur, buf);
        cur_slot = p->target;
    }
    *out_expr = cur;
    return 1;
}
static void ae_cl_params(ae_sb* b, const ae_gplan* P, const ae_epi_io* io) {
    for (int i = 0; i < io->ntensors; i++) ae_sb_fmt(b, ", __global const float* in_%s", P->slot_name[io->tensors[i]]);
    for (int i = 0; i < io->nscalars; i++) ae_sb_fmt(b, ", const float s_%s", P->slot_name[io->scalars[i]]);
}
static char* ae_cl_matmul_source(const char* expr, const char* params, int flash) {
    ae_sb b = {0};
    if (!flash) {
        ae_sb_fmt(&b, "\n__kernel void fused_matmul(__global const float* A, __global const float* B, __global float* Out,\n"
                      "                           const int M, const int N, const int K%s) {\n", params);
        ae_sb_put(&b, "    __local float tA[16][16];\n    __local float tB[16][16];\n"
                      "    const int lr = get_local_id(1), lc = get_local_id(0);\n"
                      "    const int row = get_group_id(1) * 16 + lr;\n    const int col = get_group_id(0) * 16 + lc;\n"
                      "    float acc = 0.0f;\n    for (int t = 0; t < (K + 15) / 16; ++t) {\n"
                      "        const int ac = t * 16 + lc, br = t * 16 + lr;\n"
                      "        tA[lr][lc] = (row < M && ac < K) ? A[row * K + ac] : 0.0f;\n"
                      "        tB[lr][lc] = (br < K && col < N) ? B[br * N + col] : 0.0f;\n"
                      "        barrier(CLK_LOCAL_MEM_FENCE);\n        for (int k = 0; k < 16; ++k) acc += tA[lr][k] * tB[k][lc];\n"
                      "        barrier(CLK_LOCAL_MEM_FENCE);\n    }\n    if (row < M && col < N) {\n");
        ae_sb_fmt(&b, "        Out[row * N + col] = %s;   /* fused epilogue: computed in registers, one store */\n    }\n}\n", expr);
    } else {
        ae_sb_fmt(&b, "\n__kernel void flash_softmax_matmul(__global const float* S, __global const float* V, __global float* Out,\n"
                      "                                   const int M, const int N, const int K%s) {\n", params);
        ae_sb_put(&b, "    const int col = get_global_id(0), row = get_global_id(1);\n    if (row >= M || col >= N) return;\n"
                      "    __global const float* s = S + row * K;\n    float m = s[0];\n"
                      "    for (int j = 1; j < K; ++j) m = fmax(m, s[j]);\n    float denom = 0.0f, acc = 0.0f;\n"
                      "    for (int j = 0; j < K; ++j) {\n        const float e = exp(s[j] - m);\n        denom += e;\n"
                      "        acc += e * V[j * N + col];\n    }\n    acc = acc / denom;\n");
        ae_sb_fmt(&b, "    Out[row * N + col] = %s;\n}\n", expr);
    }
    return b.p;
}
static const char* AE_CL_REDUCE =
    "\n__kernel void reduce_sum(__global const float* X, __global float* partial, const int N, __local float* scratch) {\n"
    "    const int gid = get_global_id(0), lid = get_local_id(0), gsz = get_global_size(0);\n    float acc = 0.0f;\n"
    "    for (int i = gid; i < N; i += gsz) acc += X[i];\n    scratch[lid] = acc;\n    barrier(CLK_LOCAL_MEM_FENCE);\n"
    "    for (int s = get_local_size(0) / 2; s > 0; s >>= 1) {\n        if (lid < s) scratch[lid] += scratch[lid + s];\n"
    "        barrier(CLK_LOCAL_MEM_FENCE);\n    }\n    if (lid == 0) partial[get_group_id(0)] = scratch[0];\n}\n";
static const char* AE_CL_SOFTMAX =
    "\n__kernel void softmax_rows(__global const float* X, __global float* Out, const int R, const int C) {\n"
    "    const int r = get_global_id(0);\n    if (r >= R) return;\n    __global const float* x = X + r * C;\n    float m = x[0];\n"
    "    for (int j = 1; j < C; ++j) m = fmax(m, x[j]);\n    float s = 0.0f;\n    for (int j = 0; j < C; ++j) s += exp(x[j] - m);\n"
    "    for (int j = 0; j < C; ++j) Out[r * C + j] = exp(x[j] - m) / s;\n}\n";
static const char* AE_CL_TRANSPOSE =
    "\n__kernel void transpose2d(__global const float* X, __global float* Out, const int R, const int C) {\n"
    "    const int c = get_global_id(0), r = get_global_id(1);\n    if (r < R && c < C) Out[c * R + r] = X[r * C + c];\n}\n";

/* an OpenCL launch argument */
typedef struct { int kind; int i; float f; void* buf; size_t local; } ae_clarg;   /* kind 0 int, 1 float, 2 buffer, 3 local */
static int ae_cl_launch(const char* src, const char* name, const ae_clarg* args, int nargs, int dims, const size_t* global, const size_t* local) {
    void* k = ae_cl_kernel(src, name);
    if (!k) return 0;
    for (int i = 0; i < nargs; i++) {
        int r;
        if (args[i].kind == 0) r = ae_cl.SetKernelArg(k, i, 4, &args[i].i);
        else if (args[i].kind == 1) r = ae_cl.SetKernelArg(k, i, 4, &args[i].f);
        else if (args[i].kind == 2) r = ae_cl.SetKernelArg(k, i, sizeof(void*), &args[i].buf);
        else r = ae_cl.SetKernelArg(k, i, args[i].local, NULL);
        if (!ae_cl_check(r, "clSetKernelArg")) return 0;
    }
    if (!ae_cl_check(ae_cl.EnqueueNDRangeKernel(ae_cl.queue, k, dims, NULL, global, local, 0, NULL, NULL), "clEnqueueNDRangeKernel")) return 0;
    if (!ae_cl_check(ae_cl.Finish(ae_cl.queue), "clFinish")) return 0;
    ae_tm_add(AE_TM_GPU_KERNEL_LAUNCHES, 1);
    return 1;
}
static size_t ae_round_up(int64_t x, int64_t m) { return (size_t)((x + m - 1) / m * m); }

/* ================================================================== kernel source: PTX (aether/ptx.py) */
typedef struct {
    ae_sb body;
    char pname[24][32]; char pkind[24][8]; int np;
    int nf, nr, nrd, npred;
    char ptr_name[24][32]; char ptr_reg[24][16]; int nptr;
} ae_ptxk;
static void ae_px_emit(ae_ptxk* k, const char* fmt, ...) {
    char tmp[1024]; va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);
    ae_sb_put(&k->body, "    "); ae_sb_put(&k->body, tmp); ae_sb_put(&k->body, "\n");
}
static void ae_px_label(ae_ptxk* k, const char* l) { ae_sb_put(&k->body, l); ae_sb_put(&k->body, ":\n"); }
static void ae_px_new(ae_ptxk* k, char kind, char* out) {
    if (kind == 'f') sprintf(out, "%%f%d", ++k->nf);
    else if (kind == 'r') sprintf(out, "%%r%d", ++k->nr);
    else if (kind == 'd') sprintf(out, "%%rd%d", ++k->nrd);
    else sprintf(out, "%%p%d", ++k->npred);
}
static int ae_px_has_param(ae_ptxk* k, const char* n) { for (int i = 0; i < k->np; i++) if (!strcmp(k->pname[i], n)) return 1; return 0; }
static void ae_px_param(ae_ptxk* k, const char* n, const char* kind) {
    if (k->np < 24) { snprintf(k->pname[k->np], 32, "%s", n); snprintf(k->pkind[k->np], 8, "%s", kind); k->np++; }
}
static void ae_f32hex(char* out, double x) { float f = (float)x; uint32_t b; memcpy(&b, &f, 4); sprintf(out, "0f%08X", b); }
static const char* ae_px_load_ptr(ae_ptxk* k, const char* pname) {
    for (int i = 0; i < k->nptr; i++) if (!strcmp(k->ptr_name[i], pname)) return k->ptr_reg[i];
    char raw[16], g[16];
    ae_px_new(k, 'd', raw); ae_px_new(k, 'd', g);
    ae_px_emit(k, "ld.param.u64 %s, [%s];", raw, pname);
    ae_px_emit(k, "cvta.to.global.u64 %s, %s;", g, raw);
    snprintf(k->ptr_name[k->nptr], 32, "%s", pname); snprintf(k->ptr_reg[k->nptr], 16, "%s", g);
    return k->ptr_reg[k->nptr++];
}
static void ae_px_load_u32(ae_ptxk* k, const char* pname, char* r) { ae_px_new(k, 'r', r); ae_px_emit(k, "ld.param.u32 %s, [%s];", r, pname); }
static void ae_px_addr(ae_ptxk* k, const char* base, const char* idx, char* a) {
    char off[16]; ae_px_new(k, 'd', off); ae_px_new(k, 'd', a);
    ae_px_emit(k, "mul.wide.s32 %s, %s, 4;", off, idx);
    ae_px_emit(k, "add.s64 %s, %s, %s;", a, base, off);
}
static void ae_px_ld(ae_ptxk* k, const char* base, const char* idx, char* f) {
    char a[16]; ae_px_new(k, 'f', f); ae_px_addr(k, base, idx, a);
    ae_px_emit(k, "ld.global.f32 %s, [%s];", f, a);
}
static void ae_px_st(ae_ptxk* k, const char* base, const char* idx, const char* f) {
    char a[16]; ae_px_addr(k, base, idx, a); ae_px_emit(k, "st.global.f32 [%s], %s;", a, f);
}
static void ae_px_gid(ae_ptxk* k, char dim, char* r) {
    char a[16], b[16], c[16];
    ae_px_new(k, 'r', a); ae_px_new(k, 'r', b); ae_px_new(k, 'r', c); ae_px_new(k, 'r', r);
    ae_px_emit(k, "mov.u32 %s, %%ctaid.%c;", a, dim); ae_px_emit(k, "mov.u32 %s, %%ntid.%c;", b, dim);
    ae_px_emit(k, "mov.u32 %s, %%tid.%c;", c, dim); ae_px_emit(k, "mad.lo.s32 %s, %s, %s, %s;", r, a, b, c);
}
static void ae_px_unary(ae_ptxk* k, int op, const char* x, char* r) {
    char h[16], t[16], e[16], d[16];
    ae_px_new(k, 'f', r);
    switch (op) {
    case AE_GOP_NEG: ae_px_emit(k, "neg.f32 %s, %s;", r, x); break;
    case AE_GOP_RELU: ae_f32hex(h, 0.0); ae_px_emit(k, "max.f32 %s, %s, %s;", r, x, h); break;
    case AE_GOP_EXP: ae_px_new(k, 'f', t); ae_f32hex(h, 1.4426950408889634); ae_px_emit(k, "mul.f32 %s, %s, %s;", t, x, h);
        ae_px_emit(k, "ex2.approx.f32 %s, %s;", r, t); break;
    case AE_GOP_LOG: ae_px_new(k, 'f', t); ae_px_emit(k, "lg2.approx.f32 %s, %s;", t, x); ae_f32hex(h, 0.6931471805599453);
        ae_px_emit(k, "mul.f32 %s, %s, %s;", r, t, h); break;
    case AE_GOP_TANH: ae_px_emit(k, "tanh.approx.f32 %s, %s;", r, x); break;
    case AE_GOP_SQRT: ae_px_emit(k, "sqrt.rn.f32 %s, %s;", r, x); break;
    case AE_GOP_SIGMOID: ae_px_new(k, 'f', t); ae_px_new(k, 'f', e); ae_px_new(k, 'f', d);
        ae_f32hex(h, -1.4426950408889634); ae_px_emit(k, "mul.f32 %s, %s, %s;", t, x, h); ae_px_emit(k, "ex2.approx.f32 %s, %s;", e, t);
        ae_f32hex(h, 1.0); ae_px_emit(k, "add.f32 %s, %s, %s;", d, e, h); ae_px_emit(k, "rcp.rn.f32 %s, %s;", r, d); break;
    default: ae_px_emit(k, "mov.f32 %s, %s;", r, x); break;
    }
}
static void ae_px_binary(ae_ptxk* k, int op, const char* a, const char* b, char* r) {
    if (op == AE_GOP_POW) {
        char lg[16], t[16]; ae_px_new(k, 'f', lg); ae_px_new(k, 'f', t); ae_px_new(k, 'f', r);
        ae_px_emit(k, "lg2.approx.f32 %s, %s;", lg, a); ae_px_emit(k, "mul.f32 %s, %s, %s;", t, lg, b); ae_px_emit(k, "ex2.approx.f32 %s, %s;", r, t);
        return;
    }
    const char* ins = op == AE_GOP_ADD ? "add.f32" : op == AE_GOP_SUB ? "sub.f32" : op == AE_GOP_MUL ? "mul.f32" :
                      op == AE_GOP_DIV ? "div.rn.f32" : op == AE_GOP_MAX ? "max.f32" : "min.f32";
    ae_px_new(k, 'f', r);
    ae_px_emit(k, "%s %s, %s, %s;", ins, r, a, b);
}
/* ptx.epilogue with ptx.broadcast_index (SHAPES: env shapes and the output shape) */
static void ae_px_epilogue(ae_ptxk* k, const ae_gplan* P, const int* ops, int nops, int chain, const char* value, const char* idx,
                           ae_gval* env, const int64_t* oshape, int ond, char* out) {
    char cur[16]; snprintf(cur, sizeof cur, "%s", value ? value : "");
    for (int o = 0; o < nops; o++) {
        const ae_gprim* p = &P->prims[ops[o]];
        char args[2][16];
        for (int a = 0; a < p->nargs; a++) {
            int s = p->arg[a];
            if (s < 0) { ae_f32hex(args[a], p->cval[a]); continue; }
            if (s == chain) { snprintf(args[a], 16, "%s", cur); continue; }
            const char* nm = P->slot_name[s];
            char pn[40];
            if (env[s].kind != 2) {
                snprintf(pn, sizeof pn, "s_%s", nm);
                if (!ae_px_has_param(k, pn)) ae_px_param(k, pn, "f32");
                ae_px_new(k, 'f', args[a]);
                ae_px_emit(k, "ld.param.f32 %s, [%s];", args[a], pn);
            } else {
                snprintf(pn, sizeof pn, "p_%s", nm);
                if (!ae_px_has_param(k, pn)) ae_px_param(k, pn, "u64");
                const char* base = ae_px_load_ptr(k, pn);
                char ix[16]; snprintf(ix, sizeof ix, "%s", idx);
                if (!ae_shape_eq(env[s].shape, env[s].ndim, oshape, ond)) {
                    ae_px_new(k, 'r', ix);
                    ae_px_emit(k, "rem.s32 %s, %s, %lld;", ix, idx, (long long)env[s].size);
                }
                ae_px_ld(k, base, ix, args[a]);
            }
        }
        char r[16];
        if (p->nargs == 1) ae_px_unary(k, p->op, args[0], r); else ae_px_binary(k, p->op, args[0], args[1], r);
        snprintf(cur, sizeof cur, "%s", r);
        chain = p->target;
    }
    snprintf(out, 16, "%s", cur);
}
static char* ae_px_render(ae_ptxk* k, const char* name) {
    ae_sb b = {0};
    ae_sb_fmt(&b, ".version 7.5\n.target %s\n.address_size 64\n\n.visible .entry %s(\n", ae_cu.target, name);
    for (int i = 0; i < k->np; i++) ae_sb_fmt(&b, "    .param .%s %s%s\n", k->pkind[i], k->pname[i], i + 1 < k->np ? "," : "");
    ae_sb_put(&b, ")\n{\n");
    ae_sb_fmt(&b, "    .reg .pred %%p<%d>;\n    .reg .b32 %%r<%d>;\n    .reg .f32 %%f<%d>;\n    .reg .b64 %%rd<%d>;\n",
              k->npred + 1, k->nr + 1, k->nf + 1, k->nrd + 1);
    if (k->body.p) ae_sb_put(&b, k->body.p);
    ae_sb_put(&b, "    ret;\n}");
    free(k->body.p);
    return b.p;
}
static char* ae_px_matmul(const ae_gplan* P, const int* ops, int nops, int flash, ae_gval* env, const int64_t* osh, ae_ptxk* k) {
    char A_[16], B_[16], O_[16], M[16], N[16], K[16], col[16], row[16], p1[16], p2[16], p3[16], acc[16], kk[16], rowK[16];
    char m[16] = "", den[16] = "", h[16];
    ae_px_param(k, "p_A", "u64"); ae_px_param(k, "p_B", "u64"); ae_px_param(k, "p_Out", "u64");
    ae_px_param(k, "p_M", "u32"); ae_px_param(k, "p_N", "u32"); ae_px_param(k, "p_K", "u32");
    snprintf(A_, 16, "%s", ae_px_load_ptr(k, "p_A")); snprintf(B_, 16, "%s", ae_px_load_ptr(k, "p_B")); snprintf(O_, 16, "%s", ae_px_load_ptr(k, "p_Out"));
    ae_px_load_u32(k, "p_M", M); ae_px_load_u32(k, "p_N", N); ae_px_load_u32(k, "p_K", K);
    ae_px_gid(k, 'x', col); ae_px_gid(k, 'y', row);
    ae_px_new(k, 'p', p1); ae_px_new(k, 'p', p2); ae_px_new(k, 'p', p3);
    ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", p1, row, M); ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", p2, col, N);
    ae_px_emit(k, "or.pred %s, %s, %s;", p3, p1, p2); ae_px_emit(k, "@%s bra $Ldone;", p3);
    ae_px_new(k, 'f', acc); ae_px_new(k, 'r', kk); ae_px_new(k, 'r', rowK);
    ae_px_emit(k, "mul.lo.s32 %s, %s, %s;", rowK, row, K);
    if (flash) {
        char a0[16], pm[16], ix[16], s[16];
        ae_px_new(k, 'f', m); ae_px_addr(k, A_, rowK, a0); ae_px_emit(k, "ld.global.f32 %s, [%s];", m, a0);
        ae_px_emit(k, "mov.u32 %s, 1;", kk); ae_px_label(k, "$Lmax");
        ae_px_new(k, 'p', pm); ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", pm, kk, K); ae_px_emit(k, "@%s bra $Lmaxdone;", pm);
        ae_px_new(k, 'r', ix); ae_px_emit(k, "add.s32 %s, %s, %s;", ix, rowK, kk);
        ae_px_ld(k, A_, ix, s); ae_px_emit(k, "max.f32 %s, %s, %s;", m, m, s);
        ae_px_emit(k, "add.s32 %s, %s, 1;", kk, kk); ae_px_emit(k, "bra $Lmax;"); ae_px_label(k, "$Lmaxdone");
        ae_px_new(k, 'f', den); ae_f32hex(h, 0.0); ae_px_emit(k, "mov.f32 %s, %s;", den, h);
    }
    ae_f32hex(h, 0.0); ae_px_emit(k, "mov.f32 %s, %s;", acc, h);
    ae_px_emit(k, "mov.u32 %s, 0;", kk); ae_px_label(k, "$Lk");
    char pk[16], ia[16], ib[16], a[16], b[16];
    ae_px_new(k, 'p', pk); ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", pk, kk, K); ae_px_emit(k, "@%s bra $Lepi;", pk);
    ae_px_new(k, 'r', ia); ae_px_new(k, 'r', ib);
    ae_px_emit(k, "add.s32 %s, %s, %s;", ia, rowK, kk); ae_px_emit(k, "mad.lo.s32 %s, %s, %s, %s;", ib, kk, N, col);
    ae_px_ld(k, A_, ia, a); ae_px_ld(k, B_, ib, b);
    if (flash) {
        char d[16], e[16];
        ae_px_new(k, 'f', d); ae_px_emit(k, "sub.f32 %s, %s, %s;", d, a, m);
        ae_px_unary(k, AE_GOP_EXP, d, e);
        ae_px_emit(k, "add.f32 %s, %s, %s;", den, den, e); ae_px_emit(k, "fma.rn.f32 %s, %s, %s, %s;", acc, e, b, acc);
    } else ae_px_emit(k, "fma.rn.f32 %s, %s, %s, %s;", acc, a, b, acc);
    ae_px_emit(k, "add.s32 %s, %s, 1;", kk, kk); ae_px_emit(k, "bra $Lk;"); ae_px_label(k, "$Lepi");
    if (flash) { char q[16]; ae_px_new(k, 'f', q); ae_px_emit(k, "div.rn.f32 %s, %s, %s;", q, acc, den); snprintf(acc, 16, "%s", q); }
    char oi[16], v[16];
    ae_px_new(k, 'r', oi); ae_px_emit(k, "mad.lo.s32 %s, %s, %s, %s;", oi, row, N, col);
    int first = flash ? 2 : 1;
    ae_px_epilogue(k, P, ops + first, nops - first, P->prims[ops[first - 1]].target, acc, oi, env, osh, 2, v);
    ae_px_st(k, O_, oi, v);
    ae_px_label(k, "$Ldone");
    return NULL;
}
static void ae_px_map(const ae_gplan* P, const int* ops, int nops, ae_gval* env, const int64_t* osh, int ond, ae_ptxk* k) {
    char O_[16], n[16], i[16], p[16], v[16];
    ae_px_param(k, "p_Out", "u64"); ae_px_param(k, "p_count", "u32");
    snprintf(O_, 16, "%s", ae_px_load_ptr(k, "p_Out")); ae_px_load_u32(k, "p_count", n); ae_px_gid(k, 'x', i);
    ae_px_new(k, 'p', p); ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", p, i, n); ae_px_emit(k, "@%s bra $Ldone;", p);
    ae_px_epilogue(k, P, ops, nops, -2, NULL, i, env, osh, ond, v);
    ae_px_st(k, O_, i, v); ae_px_label(k, "$Ldone");
}
static void ae_px_reduce(ae_ptxk* k, const char* opname) {
    char X[16], O_[16], n[16], i[16], p[16], v[16], old[16];
    ae_px_param(k, "p_X", "u64"); ae_px_param(k, "p_Out", "u64"); ae_px_param(k, "p_count", "u32");
    snprintf(X, 16, "%s", ae_px_load_ptr(k, "p_X")); snprintf(O_, 16, "%s", ae_px_load_ptr(k, "p_Out"));
    ae_px_load_u32(k, "p_count", n); ae_px_gid(k, 'x', i);
    ae_px_new(k, 'p', p); ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", p, i, n); ae_px_emit(k, "@%s bra $Ldone;", p);
    ae_px_ld(k, X, i, v); ae_px_new(k, 'f', old);
    ae_px_emit(k, "atom.global.add.f32 %s, [%s], %s;   // %s: device-wide accumulation", old, O_, v, opname);
    ae_px_label(k, "$Ldone");
}
static void ae_px_softmax(ae_ptxk* k) {
    char X[16], O_[16], R[16], C[16], r[16], p[16], base[16], m[16], j[16], s[16] = "", a0[16], h[16];
    ae_px_param(k, "p_X", "u64"); ae_px_param(k, "p_Out", "u64"); ae_px_param(k, "p_R", "u32"); ae_px_param(k, "p_C", "u32");
    snprintf(X, 16, "%s", ae_px_load_ptr(k, "p_X")); snprintf(O_, 16, "%s", ae_px_load_ptr(k, "p_Out"));
    ae_px_load_u32(k, "p_R", R); ae_px_load_u32(k, "p_C", C); ae_px_gid(k, 'x', r);
    ae_px_new(k, 'p', p); ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", p, r, R); ae_px_emit(k, "@%s bra $Ldone;", p);
    ae_px_new(k, 'r', base); ae_px_emit(k, "mul.lo.s32 %s, %s, %s;", base, r, C);
    ae_px_new(k, 'f', m); ae_px_addr(k, X, base, a0); ae_px_emit(k, "ld.global.f32 %s, [%s];", m, a0);
    ae_px_new(k, 'r', j);
    const char* phases[3] = {"max", "sum", "write"}; const char* labels[3] = {"$Lmax", "$Lsum", "$Lwrite"};
    for (int ph = 0; ph < 3; ph++) {
        if (ph == 1) { ae_px_new(k, 'f', s); ae_f32hex(h, 0.0); ae_px_emit(k, "mov.f32 %s, %s;", s, h); }
        ae_px_emit(k, "mov.u32 %s, 0;", j); ae_px_label(k, labels[ph]);
        char pj[16], ix[16], x[16];
        ae_px_new(k, 'p', pj); ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", pj, j, C); ae_px_emit(k, "@%s bra %s_end;", pj, labels[ph]);
        ae_px_new(k, 'r', ix); ae_px_emit(k, "add.s32 %s, %s, %s;", ix, base, j);
        ae_px_ld(k, X, ix, x);
        if (ph == 0) ae_px_emit(k, "max.f32 %s, %s, %s;", m, m, x);
        else {
            char d[16], e[16];
            ae_px_new(k, 'f', d); ae_px_emit(k, "sub.f32 %s, %s, %s;", d, x, m);
            ae_px_unary(k, AE_GOP_EXP, d, e);
            if (ph == 1) ae_px_emit(k, "add.f32 %s, %s, %s;", s, s, e);
            else { char q[16]; ae_px_new(k, 'f', q); ae_px_emit(k, "div.rn.f32 %s, %s, %s;", q, e, s); ae_px_st(k, O_, ix, q); }
        }
        ae_px_emit(k, "add.s32 %s, %s, 1;", j, j); ae_px_emit(k, "bra %s;", labels[ph]);
        char end[24]; snprintf(end, sizeof end, "%s_end", labels[ph]); ae_px_label(k, end);
        (void)phases;
    }
    ae_px_label(k, "$Ldone");
}
static void ae_px_transpose(ae_ptxk* k) {
    char X[16], O_[16], R[16], C[16], c[16], r[16], p1[16], p2[16], p3[16], src[16], dst[16], v[16];
    ae_px_param(k, "p_X", "u64"); ae_px_param(k, "p_Out", "u64"); ae_px_param(k, "p_R", "u32"); ae_px_param(k, "p_C", "u32");
    snprintf(X, 16, "%s", ae_px_load_ptr(k, "p_X")); snprintf(O_, 16, "%s", ae_px_load_ptr(k, "p_Out"));
    ae_px_load_u32(k, "p_R", R); ae_px_load_u32(k, "p_C", C); ae_px_gid(k, 'x', c); ae_px_gid(k, 'y', r);
    ae_px_new(k, 'p', p1); ae_px_new(k, 'p', p2); ae_px_new(k, 'p', p3);
    ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", p1, r, R); ae_px_emit(k, "setp.ge.s32 %s, %s, %s;", p2, c, C);
    ae_px_emit(k, "or.pred %s, %s, %s;", p3, p1, p2); ae_px_emit(k, "@%s bra $Ldone;", p3);
    ae_px_new(k, 'r', src); ae_px_new(k, 'r', dst);
    ae_px_emit(k, "mad.lo.s32 %s, %s, %s, %s;", src, r, C, c); ae_px_emit(k, "mad.lo.s32 %s, %s, %s, %s;", dst, c, R, r);
    ae_px_ld(k, X, src, v); ae_px_st(k, O_, dst, v); ae_px_label(k, "$Ldone");
}
/* launch a CUDA kernel: arguments in the PTX parameter order (fixed ones by name, then p_<operand>/s_<operand>) */
typedef struct { const char* name; int is_ptr; void* ptr; unsigned u; } ae_cufixed;
static int ae_cu_launch(ae_ptxk* k, const char* ptx, const char* kname, const ae_cufixed* fixed, int nfixed, const ae_gplan* P,
                        ae_gval* env, unsigned gx, unsigned gy, unsigned bx, unsigned by) {
    void* fn = ae_cu_function(ptx, kname);
    if (!fn) return 0;
    void* params[24]; unsigned long long ptrs[24]; unsigned u32s[24]; float f32s[24];
    for (int i = 0; i < k->np; i++) {
        const char* pn = k->pname[i];
        int done = 0;
        for (int f = 0; f < nfixed; f++)
            if (!strcmp(fixed[f].name, pn)) {
                if (fixed[f].is_ptr) { ptrs[i] = (unsigned long long)(uintptr_t)fixed[f].ptr; params[i] = &ptrs[i]; }
                else { u32s[i] = fixed[f].u; params[i] = &u32s[i]; }
                done = 1; break;
            }
        if (done) continue;
        int slot = -1;
        for (int s = 0; s < P->nslots; s++) if (!strcmp(P->slot_name[s], pn + 2)) { slot = s; break; }
        if (slot < 0) { snprintf(ae_gpu_err, sizeof ae_gpu_err, "unknown kernel parameter %s", pn); return 0; }
        if (pn[0] == 'p') { ptrs[i] = (unsigned long long)(uintptr_t)env[slot].buf; params[i] = &ptrs[i]; }
        else { f32s[i] = (float)env[slot].s; params[i] = &f32s[i]; }
    }
    if (!ae_cu_check(ae_cu.LaunchKernel(fn, gx, gy, 1, bx, by, 1, 0, NULL, params, NULL), "cuLaunchKernel")) return 0;
    ae_tm_add(AE_TM_GPU_KERNEL_LAUNCHES, 1);
    return 1;
}

/* ================================================================== running a plan */
static double ae_gpu_host_op(int op, double a, double b) {      /* GpuExecutor.scalar_fallback (Python semantics) */
    switch (op) {
    case AE_GOP_ADD: return a + b; case AE_GOP_SUB: return a - b; case AE_GOP_MUL: return a * b;
    case AE_GOP_DIV: if (b == 0) ae_panic("division by zero"); return a / b;
    case AE_GOP_MAX: return b > a ? b : a; case AE_GOP_MIN: return b < a ? b : a;
    case AE_GOP_POW: if (a == 0 && b < 0) ae_panic("division by zero"); return pow(a, b);
    case AE_GOP_NEG: return -a; case AE_GOP_EXP: return exp(a);
    case AE_GOP_LOG: if (a <= 0) ae_panic("runtime type error: math domain error"); return log(a);
    case AE_GOP_TANH: return tanh(a); case AE_GOP_SQRT: if (a < 0) ae_panic("runtime type error: math domain error"); return sqrt(a);
    case AE_GOP_RELU: return a > 0.0 ? a : 0.0; case AE_GOP_SIGMOID: return 1 / (1 + exp(-a));
    default: return a;
    }
}
#define AE_GPU_UNSUPPORTED 2
typedef struct { void* bufs[64]; int n; } ae_owned;
static void ae_own(ae_owned* o, void* b) { if (o->n < 64) o->bufs[o->n++] = b; }

/* one fused group; returns 1 ok, 0 driver failure, AE_GPU_UNSUPPORTED */
static int ae_gpu_group(const ae_gdev* D, const ae_gplan* P, const int* ops, int nops, ae_gval* env, ae_owned* owned, int gi) {
    const ae_gprim* first = &P->prims[ops[0]];
    int has_tensor = 0;
    for (int o = 0; o < nops; o++)
        for (int a = 0; a < P->prims[ops[o]].nargs; a++) { int s = P->prims[ops[o]].arg[a]; if (s >= 0 && env[s].kind == 2) has_tensor = 1; }
    ae_gval* out = &env[P->prims[ops[nops - 1]].target];
    if (!has_tensor) {                                     /* every operand is a host scalar */
        for (int o = 0; o < nops; o++) {
            const ae_gprim* p = &P->prims[ops[o]];
            double v[2];
            for (int a = 0; a < p->nargs; a++) v[a] = p->arg[a] < 0 ? p->cval[a] : env[p->arg[a]].s;
            if (!ae_gop_unary(p->op) && !ae_gop_binary(p->op)) return AE_GPU_UNSUPPORTED;
            env[p->target].kind = 1; env[p->target].s = ae_gpu_host_op(p->op, v[0], p->nargs > 1 ? v[1] : 0);
        }
        return 1;
    }
    int kind = first->op == AE_GOP_MATMUL ? 1 : (first->op == AE_GOP_SOFTMAX && nops > 1 && P->prims[ops[1]].op == AE_GOP_MATMUL) ? 2 :
               first->op == AE_GOP_SOFTMAX ? 3 : (first->op == AE_GOP_SUM || first->op == AE_GOP_MEAN) ? 4 :
               first->op == AE_GOP_TRANSPOSE ? 5 : 6;
    char kname[96]; snprintf(kname, sizeof kname, "aether_fused_kernel_%d", gi);
    if (kind == 1 || kind == 2) {
        ae_gval* a = &env[kind == 1 ? first->arg[0] : first->arg[0]];
        ae_gval* b = &env[kind == 1 ? first->arg[1] : P->prims[ops[1]].arg[1]];
        if (a->kind != 2 || b->kind != 2 || a->ndim != 2 || b->ndim != 2) return AE_GPU_UNSUPPORTED;
        int64_t M = a->shape[0], K = a->shape[1], K2 = b->shape[0], N = b->shape[1];
        if (K != K2) {
            char m[300]; snprintf(m, sizeof m, "shape mismatch in '@': (%lld, %lld) @ (%lld, %lld) -- inner dimensions %lld != %lld",
                                  (long long)M, (long long)K, (long long)K2, (long long)N, (long long)K, (long long)K2);
            ae_panic(ae_strn(m, strlen(m)));
        }
        int64_t osh[2] = {M, N};
        void* ob = D->alloc(M * N); if (!ob) return 0;
        ae_own(owned, ob);
        int first_epi = kind == 1 ? 1 : 2;
        if (D->kind == 2) {
            ae_epi_io io = {{0}, 0, {0}, 0}; char* expr = NULL;
            if (!ae_cl_epilogue(P, ops + first_epi, nops - first_epi, P->prims[ops[first_epi - 1]].target, "acc", osh, 2, env, &io, &expr))
                return AE_GPU_UNSUPPORTED;
            ae_sb pb = {0}; ae_sb_put(&pb, ""); ae_cl_params(&pb, P, &io);
            char* src = ae_cl_matmul_source(expr, pb.p, kind == 2);
            ae_clarg args[40]; int na = 0;
            args[na++] = (ae_clarg){2, 0, 0, a->buf, 0}; args[na++] = (ae_clarg){2, 0, 0, b->buf, 0}; args[na++] = (ae_clarg){2, 0, 0, ob, 0};
            args[na++] = (ae_clarg){0, (int)M, 0, NULL, 0}; args[na++] = (ae_clarg){0, (int)N, 0, NULL, 0}; args[na++] = (ae_clarg){0, (int)K, 0, NULL, 0};
            for (int i = 0; i < io.ntensors; i++) args[na++] = (ae_clarg){2, 0, 0, env[io.tensors[i]].buf, 0};
            for (int i = 0; i < io.nscalars; i++) args[na++] = (ae_clarg){1, 0, (float)env[io.scalars[i]].s, NULL, 0};
            size_t g[2] = {ae_round_up(N, 16), ae_round_up(M, 16)}, l[2] = {16, 16};
            int ok = ae_cl_launch(src, kind == 1 ? "fused_matmul" : "flash_softmax_matmul", args, na, 2, g, l);
            free(expr); free(pb.p); free(src);
            if (!ok) return 0;
        } else {
            for (int o = first_epi; o < nops; o++)          /* epilogue operands must broadcast as a row-major suffix */
                for (int q = 0; q < P->prims[ops[o]].nargs; q++) {
                    int s = P->prims[ops[o]].arg[q];
                    if (s < 0 || env[s].kind != 2) continue;
                    ae_gval* v = &env[s];
                    int okb = ae_shape_eq(v->shape, v->ndim, osh, 2);
                    if (!okb && v->ndim <= 2) { okb = 1; for (int d = 0; d < v->ndim; d++) if (v->shape[d] != osh[2 - v->ndim + d]) okb = 0; }
                    if (!okb) return AE_GPU_UNSUPPORTED;
                }
            ae_ptxk k; memset(&k, 0, sizeof k);
            ae_px_matmul(P, ops, nops, kind == 2, env, osh, &k);
            char* ptx = ae_px_render(&k, kname);
            ae_cufixed fx[6] = {{"p_A", 1, a->buf, 0}, {"p_B", 1, b->buf, 0}, {"p_Out", 1, ob, 0},
                                {"p_M", 0, NULL, (unsigned)M}, {"p_N", 0, NULL, (unsigned)N}, {"p_K", 0, NULL, (unsigned)K}};
            int ok = ae_cu_launch(&k, ptx, kname, fx, 6, P, env, (unsigned)((N + 15) / 16), (unsigned)((M + 15) / 16), 16, 16);
            free(ptx);
            if (!ok) return 0;
        }
        out->kind = 2; out->buf = ob; out->ndim = 2; out->shape[0] = M; out->shape[1] = N; out->size = M * N;
        return 1;
    }
    ae_gval* x = first->arg[0] >= 0 ? &env[first->arg[0]] : NULL;
    if (kind >= 3 && kind <= 5 && (!x || x->kind != 2)) return AE_GPU_UNSUPPORTED;
    if (kind == 4) {                                       /* sum / mean */
        double total = 0;
        if (D->kind == 2) {
            int groups = 64, local = 256;
            void* part = D->alloc(groups); if (!part) return 0;
            ae_clarg args[4] = {{2, 0, 0, x->buf, 0}, {2, 0, 0, part, 0}, {0, (int)x->size, 0, NULL, 0}, {3, 0, 0, NULL, (size_t)local * 4}};
            size_t g[1] = {(size_t)groups * local}, l[1] = {(size_t)local};
            int ok = ae_cl_launch(AE_CL_REDUCE, "reduce_sum", args, 4, 1, g, l);
            float pv[64];
            if (ok) ok = D->download(part, pv, groups);
            D->release(part);
            if (!ok) return 0;
            for (int i = 0; i < groups; i++) total += (double)pv[i];     /* Python's sum(), in order */
        } else {
            ae_ptxk k; memset(&k, 0, sizeof k);
            ae_px_reduce(&k, ae_gop_name(first->op));
            char* ptx = ae_px_render(&k, kname);
            void* acc = D->alloc(1);
            if (!acc) { free(ptx); return 0; }
            ae_cu.MemsetD32((unsigned long long)(uintptr_t)acc, 0, 1);
            ae_cufixed fx[3] = {{"p_X", 1, x->buf, 0}, {"p_Out", 1, acc, 0}, {"p_count", 0, NULL, (unsigned)x->size}};
            int ok = ae_cu_launch(&k, ptx, kname, fx, 3, P, env, (unsigned)((x->size + 255) / 256), 1, 256, 1);
            float t = 0;
            if (ok) ok = D->download(acc, &t, 1);
            D->release(acc); free(ptx);
            if (!ok) return 0;
            total = (double)t;
        }
        double val = first->op == AE_GOP_MEAN ? total / (double)x->size : total;
        env[first->target].kind = 1; env[first->target].s = val;
        for (int o = 1; o < nops; o++) {                   /* the rest of the group on the host */
            const ae_gprim* p = &P->prims[ops[o]];
            double v[2];
            for (int a2 = 0; a2 < p->nargs; a2++) v[a2] = p->arg[a2] < 0 ? p->cval[a2] : env[p->arg[a2]].s;
            env[p->target].kind = 1; env[p->target].s = ae_gpu_host_op(p->op, v[0], p->nargs > 1 ? v[1] : 0);
        }
        return 1;
    }
    if (kind == 3 || kind == 5) {                          /* softmax rows / transpose */
        if (kind == 3 && x->ndim > 2) return AE_GPU_UNSUPPORTED;
        if (kind == 5 && x->ndim != 2) return AE_GPU_UNSUPPORTED;
        int64_t R = x->ndim == 2 ? x->shape[0] : 1, C = x->ndim == 2 ? x->shape[1] : x->shape[0];
        void* ob = D->alloc(R * C); if (!ob) return 0;
        ae_own(owned, ob);
        int ok;
        if (D->kind == 2) {
            ae_clarg args[4] = {{2, 0, 0, x->buf, 0}, {2, 0, 0, ob, 0}, {0, (int)R, 0, NULL, 0}, {0, (int)C, 0, NULL, 0}};
            if (kind == 3) { size_t g[1] = {ae_round_up(R, 64)}; ok = ae_cl_launch(AE_CL_SOFTMAX, "softmax_rows", args, 4, 1, g, NULL); }
            else { size_t g[2] = {ae_round_up(C, 16), ae_round_up(R, 16)}, l[2] = {16, 16}; ok = ae_cl_launch(AE_CL_TRANSPOSE, "transpose2d", args, 4, 2, g, l); }
        } else {
            ae_ptxk k; memset(&k, 0, sizeof k);
            if (kind == 3) ae_px_softmax(&k); else ae_px_transpose(&k);
            char* ptx = ae_px_render(&k, kname);
            ae_cufixed fx[4] = {{"p_X", 1, x->buf, 0}, {"p_Out", 1, ob, 0}, {"p_R", 0, NULL, (unsigned)R}, {"p_C", 0, NULL, (unsigned)C}};
            ok = kind == 3 ? ae_cu_launch(&k, ptx, kname, fx, 4, P, env, (unsigned)((R + 63) / 64), 1, 64, 1)
                           : ae_cu_launch(&k, ptx, kname, fx, 4, P, env, (unsigned)((C + 15) / 16), (unsigned)((R + 15) / 16), 16, 16);
            free(ptx);
        }
        if (!ok) return 0;
        out->kind = 2; out->buf = ob;
        if (kind == 3) { out->ndim = x->ndim; memcpy(out->shape, x->shape, sizeof(int64_t) * x->ndim); }
        else { out->ndim = 2; out->shape[0] = C; out->shape[1] = R; }
        out->size = R * C;
        return 1;
    }
    /* element-wise map: the largest operand's shape */
    int64_t osh[AE_TMAXDIM]; int ond = 0; int64_t osize = 0;
    for (int o = 0; o < nops; o++)
        for (int a = 0; a < P->prims[ops[o]].nargs; a++) {
            int s = P->prims[ops[o]].arg[a];
            if (s >= 0 && env[s].kind == 2 && (D->kind == 2 ? env[s].ndim > ond : env[s].size > osize)) {
                ond = env[s].ndim; osize = env[s].size; memcpy(osh, env[s].shape, sizeof(int64_t) * ond);
            }
        }
    osize = ae_gsize(osh, ond);
    void* ob = D->alloc(osize); if (!ob) return 0;
    ae_own(owned, ob);
    int ok;
    if (D->kind == 2) {
        ae_epi_io io = {{0}, 0, {0}, 0}; char* expr = NULL;
        if (!ae_cl_epilogue(P, ops, nops, -2, NULL, osh, ond, env, &io, &expr)) return AE_GPU_UNSUPPORTED;
        /* expr.replace("row * N", "row * COLS") */
        ae_sb e = {0}; ae_sb_put(&e, "");
        for (const char* q = expr; *q; ) {
            if (!strncmp(q, "row * N", 7)) { ae_sb_put(&e, "row * COLS"); q += 7; }
            else { char c[2] = {*q, 0}; ae_sb_put(&e, c); q++; }
        }
        ae_sb pb = {0}; ae_sb_put(&pb, ""); ae_cl_params(&pb, P, &io);
        ae_sb src = {0};
        ae_sb_fmt(&src, "\n__kernel void fused_map(__global float* Out, const int N, const int COLS%s) {\n", pb.p);
        ae_sb_put(&src, "    const int i = get_global_id(0);\n    if (i >= N) return;\n    const int row = i / COLS, col = i % COLS;\n");
        ae_sb_put(&src, "    Out[i] = "); ae_sb_put(&src, e.p); ae_sb_put(&src, ";\n}\n");
        ae_clarg args[40]; int na = 0;
        args[na++] = (ae_clarg){2, 0, 0, ob, 0}; args[na++] = (ae_clarg){0, (int)osize, 0, NULL, 0};
        args[na++] = (ae_clarg){0, (int)(ond ? osh[ond - 1] : 1), 0, NULL, 0};
        for (int i = 0; i < io.ntensors; i++) args[na++] = (ae_clarg){2, 0, 0, env[io.tensors[i]].buf, 0};
        for (int i = 0; i < io.nscalars; i++) args[na++] = (ae_clarg){1, 0, (float)env[io.scalars[i]].s, NULL, 0};
        size_t g[1] = {ae_round_up(osize, 256)}, l[1] = {256};
        ok = ae_cl_launch(src.p, "fused_map", args, na, 1, g, l);
        free(expr); free(e.p); free(pb.p); free(src.p);
    } else {
        for (int o = 0; o < nops; o++)                     /* operands must broadcast as a row-major suffix */
            for (int a = 0; a < P->prims[ops[o]].nargs; a++) {
                int s = P->prims[ops[o]].arg[a];
                if (s < 0 || env[s].kind != 2) continue;
                ae_gval* v = &env[s];
                int okb = ae_shape_eq(v->shape, v->ndim, osh, ond);
                if (!okb && v->ndim <= ond) { okb = 1; for (int d = 0; d < v->ndim; d++) if (v->shape[d] != osh[ond - v->ndim + d]) okb = 0; }
                if (!okb) return AE_GPU_UNSUPPORTED;
            }
        ae_ptxk k; memset(&k, 0, sizeof k);
        ae_px_map(P, ops, nops, env, osh, ond, &k);
        char* ptx = ae_px_render(&k, kname);
        ae_cufixed fx[2] = {{"p_Out", 1, ob, 0}, {"p_count", 0, NULL, (unsigned)osize}};
        ok = ae_cu_launch(&k, ptx, kname, fx, 2, P, env, (unsigned)((osize + 255) / 256), 1, 256, 1);
        free(ptx);
    }
    if (!ok) return 0;
    out->kind = 2; out->buf = ob; out->ndim = ond; memcpy(out->shape, osh, sizeof(int64_t) * ond); out->size = osize;
    return 1;
}
/* run the whole plan on one backend: 1 ok (*result set), 0 driver failure, AE_GPU_UNSUPPORTED */
static int ae_gpu_run_on(const ae_gdev* D, const ae_gplan* P, int argc, ae_val* argv, ae_val* result) {
    ae_gval* env = (ae_gval*)calloc((size_t)P->nslots, sizeof(ae_gval));
    void** uploads = (void**)calloc((size_t)argc + 1, sizeof(void*));
    ae_owned owned = {{0}, 0};
    const char* dtype = NULL;
    int rc = 1;
    for (int i = 0; i < argc && i < P->nparams; i++) {
        ae_val v = argv[i];
        ae_gval* g = &env[P->param_slot[i]];
        if (v.tag == AE_TENSOR) {
            ae_tensorobj* t = AS_TENSOR(v);
            if (!dtype) dtype = t->dtype;
            float* f = (float*)malloc(sizeof(float) * (size_t)(t->size ? t->size : 1));
            for (int64_t j = 0; j < t->size; j++) f[j] = (float)ae_tget(t, j);
            g->buf = D->upload(f, t->size);
            free(f);
            if (!g->buf) { rc = 0; goto done; }
            uploads[i] = g->buf;
            g->kind = 2; g->ndim = t->ndim; memcpy(g->shape, t->shape, sizeof(int64_t) * t->ndim); g->size = t->size;
        } else if (v.tag == AE_INT || v.tag == AE_FLOAT) {
            g->kind = 1; g->s = ae_as_float(v);
        } else { rc = AE_GPU_UNSUPPORTED; goto done; }
    }
    {
        char* done_t = (char*)calloc((size_t)P->nslots, 1);
        for (int pi = 0; pi < P->nprims && rc == 1; pi++) {
            const ae_gprim* p = &P->prims[pi];
            if (done_t[p->target]) continue;
            if (p->op == AE_GOP_CONST) { env[p->target].kind = 1; env[p->target].s = p->cval[0]; continue; }
            int gi = -1;
            for (int g = 0; g < P->ngroups && gi < 0; g++)
                for (int j = 0; j < P->glen[g]; j++) if (P->gprims[P->gstart[g] + j] == pi) { gi = g; break; }
            const int* ops; int nops; int single[1] = {pi};
            if (gi >= 0) { ops = P->gprims + P->gstart[gi]; nops = P->glen[gi]; } else { ops = single; nops = 1; }
            for (int o = 0; o < nops; o++)                 /* an operand computed inside another kernel's registers */
                for (int a = 0; a < P->prims[ops[o]].nargs; a++) {
                    int s = P->prims[ops[o]].arg[a];
                    if (s >= 0 && !env[s].kind) { int internal = 0; for (int q = 0; q < nops; q++) if (P->prims[ops[q]].target == s) internal = 1;
                        if (!internal) rc = AE_GPU_UNSUPPORTED; }
                }
            if (rc != 1) break;
            rc = ae_gpu_group(D, P, ops, nops, env, &owned, gi < 0 ? 0 : gi);
            for (int o = 0; o < nops; o++) done_t[P->prims[ops[o]].target] = 1;
        }
        free(done_t);
    }
    if (rc == 1) {
        ae_gval* r = &env[P->ret_slot];
        if (r->kind == 2) {
            float* f = (float*)malloc(sizeof(float) * (size_t)(r->size ? r->size : 1));
            if (!D->download(r->buf, f, r->size)) { free(f); rc = 0; goto done; }
            const char* dt = dtype ? dtype : "f32";
            ae_val t = ae_tensor_alloc(dt, r->shape, r->ndim, "GPU");
            ae_tensorobj* T = AS_TENSOR(t);
            int keep = !strcmp(dt, "f32") || !strcmp(dt, "f64") || !strcmp(dt, "Float");
            for (int64_t j = 0; j < r->size; j++) {
                double x = (double)f[j];
                if (T->isint) T->n[j] = ae_tensor_int_of(dt, x); else T->d[j] = keep ? x : ae_round_dtype(dt, x);
            }
            free(f);
            *result = t;
        } else if (r->kind == 1) *result = ae_float(r->s);
        else rc = AE_GPU_UNSUPPORTED;
    }
done:
    for (int i = 0; i < owned.n; i++) D->release(owned.bufs[i]);
    for (int i = 0; i < argc; i++) if (uploads[i]) D->release(uploads[i]);
    free(uploads); free(env);
    return rc;
}
#endif /* AE_GPU */

/* A call of a @gpu function from CPU code. 1 = *result holds the device result; 0 = run the CPU body. */
static int ae_gpu_warned = 0;
static int ae_gpu_call(const ae_gplan* P, int argc, ae_val* argv, ae_val* result) {
    ae_tm_add(AE_TM_GPU_LAUNCHES, 1);
    if (!P) return 0;                                  /* no GPU lowering: the CPU body, as on the AVM */
#ifdef AE_GPU
    const char* off = getenv("AETHER_GPU");
    const char* be = getenv("AETHER_GPU_BACKEND");
    if (P && !(off && !strcmp(off, "0"))) {
        int want_cuda = !be || !strcmp(be, "auto") || !strcmp(be, "cuda");
        int want_cl = !be || !strcmp(be, "auto") || !strcmp(be, "opencl");
        for (int b = 0; b < 2; b++) {
            const ae_gdev* D = NULL;
            if (b == 0 && want_cuda && ae_cuda_open()) { ae_cu.CtxSetCurrent(ae_cu.ctx); D = &ae_cuda_dev; }
            if (b == 1 && want_cl && ae_opencl_open()) D = &ae_opencl_dev;
            if (!D) continue;
            ae_gpu_failed = 0; ae_gpu_err[0] = 0;
            int rc = ae_gpu_run_on(D, P, argc, argv, result);
            if (rc == 1) {
                ae_tm_add(AE_TM_GPU_OFFLOADED, 1);
                ae_tm_add(D->kind == 1 ? AE_TM_GPU_CUDA_CALLS : AE_TM_GPU_OPENCL_CALLS, 1);
                return 1;
            }
            if (rc == 0) {                                 /* a driver failure is reported once, never hidden */
                ae_tm_add(AE_TM_GPU_ERRORS, 1);
                if (!ae_gpu_warned) {
                    ae_gpu_warned = 1;
                    fprintf(stderr, "aether: GPU execution failed, falling back: %s\n", ae_gpu_err[0] ? ae_gpu_err : "driver error");
                }
            }
        }
    }
#else
    (void)P; (void)argc; (void)argv; (void)result;
#endif
    ae_tm_add(AE_TM_GPU_CPU_FALLBACKS, 1);
    return 0;
}

/* max(A @ B, 0) on the CPU: the AVM's fused matmul + ReLU (same values, counted as a fused kernel) */
static ae_val ae_tensor_matmul_relu(ae_val a, ae_val b) {
    ae_tm_add(AE_TM_FUSED_KERNELS, 1);
    ae_val m = ae_tensor_matmul(a, b);
    ae_tensorobj* t = AS_TENSOR(m);
    for (int64_t i = 0; i < t->size; i++) {
        if (t->isint) { if (!(t->n[i] > 0)) t->n[i] = 0; }
        else if (!(t->d[i] > 0)) t->d[i] = 0.0;
    }
    return m;
}

/* ==========================================================================
 * Aether native runtime: `import py "module"` -- CPython embedded in a native program.
 *
 * The program loads the Python library the compiler ran with (its path, home and module search path are
 * recorded at build time; $AETHER_PYTHON_LIB / $PYTHONHOME override them), imports modules on first use
 * and converts values exactly as the AVM does (aether.builtins.to_python / from_python): numbers, strings,
 * Bool, null, lists, tuples, maps, dec128 <-> decimal.Decimal, structs -> dicts, tensors -> nested lists,
 * numpy arrays -> f64 tensors. Any other Python object stays a Python object on the Aether side: its
 * attributes, methods, calls and iteration go to Python. Every call holds the GIL (fibers run on many
 * threads); a Python exception becomes the AVM's panic "python error in f: Type: message".
 * ========================================================================== */
#if !defined(__wasm__) && !defined(AE_NO_THREADS)
#  define AE_PY 1
#endif

static const char* ae_py_lib_path = NULL;        /* set by the program (build-time Python) */
static const char* ae_py_home = NULL;
static const char* ae_py_paths = NULL;           /* os.pathsep-joined sys.path of the build-time Python */

#ifdef AE_PY
typedef void* PyO;
static struct {
    int ready, ok; void* lib;
    void (*InitializeEx)(int); int (*IsInitialized)(void); void* (*SaveThread)(void);
    int (*GILEnsure)(void); void (*GILRelease)(int);
    PyO (*ImportModule)(const char*); PyO (*GetAttrString)(PyO, const char*); int (*SetAttrString)(PyO, const char*, PyO);
    PyO (*Call)(PyO, PyO, PyO); PyO (*Repr)(PyO); PyO (*Str)(PyO); int (*IsInstance)(PyO, PyO); PyO (*GetIter)(PyO); PyO (*IterNext)(PyO);
    PyO (*LongFromLongLong)(long long); long long (*LongAsLongLongAndOverflow)(PyO, int*);
    PyO (*FloatFromDouble)(double); double (*FloatAsDouble)(PyO);
    PyO (*UnicodeFromStringAndSize)(const char*, ssize_t); const char* (*UnicodeAsUTF8AndSize)(PyO, ssize_t*);
    PyO (*BoolFromLong)(long);
    PyO (*ListNew)(ssize_t); ssize_t (*ListSize)(PyO); PyO (*ListGetItem)(PyO, ssize_t); int (*ListSetItem)(PyO, ssize_t, PyO);
    PyO (*TupleNew)(ssize_t); ssize_t (*TupleSize)(PyO); PyO (*TupleGetItem)(PyO, ssize_t); int (*TupleSetItem)(PyO, ssize_t, PyO);
    PyO (*DictNew)(void); int (*DictSetItem)(PyO, PyO, PyO); int (*DictNext)(PyO, ssize_t*, PyO*, PyO*);
    void (*ErrFetch)(PyO*, PyO*, PyO*); void (*ErrNormalize)(PyO*, PyO*, PyO*); PyO (*ErrOccurred)(void); void (*ErrClear)(void);
    void (*IncRef)(PyO); void (*DecRef)(PyO); int (*RunSimpleString)(const char*); PyO (*ObjectType)(PyO);
    PyO None, True_, False_, LongType, FloatType, UnicodeType, BoolType, ListType, TupleType, DictType;
    PyO helpers;                                   /* the __aether__ helper module */
} ae_pyr;
#  ifdef _WIN32
#    include <io.h>
#    include <fcntl.h>
#    define AE_PY_OPEN(p) ((void*)LoadLibraryA(p))
#    define AE_PY_SYM(h, s) ((void*)GetProcAddress((HMODULE)(h), s))
#  else
#    include <dlfcn.h>
#    define AE_PY_OPEN(p) dlopen(p, RTLD_NOW | RTLD_GLOBAL)
#    define AE_PY_SYM(h, s) dlsym(h, s)
#  endif
static ae_mutex ae_py_init_lock;
static int ae_py_lock_ready = 0;
static void ae_py_setup(void) { ae_mutex_init(&ae_py_init_lock); ae_py_lock_ready = 1; }   /* at program start */
static void ae_py_fail(const char* why) {
    char m[600]; snprintf(m, sizeof m, "import py: %s", why); ae_panic(ae_strn(m, strlen(m)));
}
/* Python -> plain structures (numpy / Decimal handled in Python, like aether.builtins.from_python) */
static const char* AE_PY_HELPERS =
    "import decimal as _d\n"
    "def plain(v):\n"
    "    if isinstance(v, _d.Decimal):\n"
    "        return ('__dec__', str(v.quantize(_d.Decimal('0.0001'))))\n"
    "    t = type(v)\n"
    "    if t.__module__ == 'numpy':\n"
    "        if t.__name__ == 'ndarray':\n"
    "            return ('__tensor__', tuple(int(d) for d in v.shape), v.astype(float).ravel().tolist())\n"
    "        if hasattr(v, 'item'):\n"
    "            return v.item()\n"
    "    return v\n"
    "def dec(s):\n"
    "    return _d.Decimal(s)\n"
    "def fail(e):\n"
    "    return type(e).__name__ + ': ' + str(e)\n"
    "def name(f):\n"
    "    return getattr(f, '__name__', 'call')\n"
    "def tname(v):\n"
    "    return type(v).__name__\n"
    "import operator as _op\n"
    "_OPS = {'+': _op.add, '-': _op.sub, '*': _op.mul, '/': _op.truediv, '//': _op.floordiv, '%': _op.mod,\n"
    "        '**': _op.pow, '<': _op.lt, '<=': _op.le, '>': _op.gt, '>=': _op.ge, '==': _op.eq}\n"
    "def binop(op, a, b):\n"
    "    if op == 'neg':\n"
    "        return -a\n"
    "    return _OPS[op](a, b)\n";
static void ae_py_init(void) {
    if (ae_pyr.ready) { if (!ae_pyr.ok) ae_py_fail("Python could not be loaded"); return; }
    if (!ae_py_lock_ready) ae_py_setup();
    ae_lock(&ae_py_init_lock);
    if (ae_pyr.ready) { ae_unlock(&ae_py_init_lock); if (!ae_pyr.ok) ae_py_fail("Python could not be loaded"); return; }
    ae_pyr.ready = 1;
    const char* path = getenv("AETHER_PYTHON_LIB");
    if (!path) path = ae_py_lib_path;
    if (!path || !(ae_pyr.lib = AE_PY_OPEN(path))) {
        ae_unlock(&ae_py_init_lock);
        char m[400]; snprintf(m, sizeof m, "cannot load the Python library %s (set AETHER_PYTHON_LIB)", path ? path : "(none recorded)");
        ae_py_fail(m);
    }
    void* L = ae_pyr.lib;
#  define PYF(f, s) if (!(*(void**)&ae_pyr.f = AE_PY_SYM(L, s))) { ae_unlock(&ae_py_init_lock); ae_py_fail("missing symbol " s); }
    PYF(InitializeEx, "Py_InitializeEx") PYF(IsInitialized, "Py_IsInitialized") PYF(SaveThread, "PyEval_SaveThread")
    PYF(GILEnsure, "PyGILState_Ensure") PYF(GILRelease, "PyGILState_Release") PYF(ImportModule, "PyImport_ImportModule")
    PYF(GetAttrString, "PyObject_GetAttrString") PYF(SetAttrString, "PyObject_SetAttrString") PYF(Call, "PyObject_Call")
    PYF(Repr, "PyObject_Repr") PYF(Str, "PyObject_Str") PYF(IsInstance, "PyObject_IsInstance") PYF(GetIter, "PyObject_GetIter")
    PYF(IterNext, "PyIter_Next") PYF(LongFromLongLong, "PyLong_FromLongLong") PYF(LongAsLongLongAndOverflow, "PyLong_AsLongLongAndOverflow")
    PYF(FloatFromDouble, "PyFloat_FromDouble") PYF(FloatAsDouble, "PyFloat_AsDouble")
    PYF(UnicodeFromStringAndSize, "PyUnicode_FromStringAndSize") PYF(UnicodeAsUTF8AndSize, "PyUnicode_AsUTF8AndSize")
    PYF(BoolFromLong, "PyBool_FromLong") PYF(ListNew, "PyList_New") PYF(ListSize, "PyList_Size") PYF(ListGetItem, "PyList_GetItem")
    PYF(ListSetItem, "PyList_SetItem") PYF(TupleNew, "PyTuple_New") PYF(TupleSize, "PyTuple_Size") PYF(TupleGetItem, "PyTuple_GetItem")
    PYF(TupleSetItem, "PyTuple_SetItem") PYF(DictNew, "PyDict_New") PYF(DictSetItem, "PyDict_SetItem") PYF(DictNext, "PyDict_Next")
    PYF(ErrFetch, "PyErr_Fetch") PYF(ErrNormalize, "PyErr_NormalizeException") PYF(ErrOccurred, "PyErr_Occurred") PYF(ErrClear, "PyErr_Clear")
    PYF(IncRef, "Py_IncRef") PYF(DecRef, "Py_DecRef") PYF(RunSimpleString, "PyRun_SimpleString") PYF(ObjectType, "PyObject_Type")
    PYF(None, "_Py_NoneStruct") PYF(True_, "_Py_TrueStruct") PYF(False_, "_Py_FalseStruct")
    PYF(LongType, "PyLong_Type") PYF(FloatType, "PyFloat_Type") PYF(UnicodeType, "PyUnicode_Type") PYF(BoolType, "PyBool_Type")
    PYF(ListType, "PyList_Type") PYF(TupleType, "PyTuple_Type") PYF(DictType, "PyDict_Type")
#  undef PYF
    if (!getenv("PYTHONHOME") && ae_py_home && *ae_py_home) {
#  ifdef _WIN32
        _putenv_s("PYTHONHOME", ae_py_home);
#  else
        setenv("PYTHONHOME", ae_py_home, 0);
#  endif
    }
    fflush(stdout); fflush(stderr);
    if (!ae_pyr.IsInitialized()) ae_pyr.InitializeEx(0);
#  ifdef _WIN32
    /* CPython puts the standard streams in binary mode; the program's own output keeps text mode */
    _setmode(_fileno(stdout), _O_TEXT);
    _setmode(_fileno(stderr), _O_TEXT);
#  endif
    if (ae_py_paths && *ae_py_paths) {                 /* the build-time sys.path (venv site-packages etc.) */
        ae_buf b = {0};
        ae_buf_puts(&b, "import sys\nfor _p in reversed(");
        ae_val r = ae_reprv(ae_strv(ae_py_paths)); ae_buf_put(&b, AS_STR(r)->data, AS_STR(r)->len); ae_drop(r);
        ae_buf_puts(&b, ".split(__import__('os').pathsep)):\n    if _p and _p not in sys.path: sys.path.insert(0, _p)\n");
        ae_val code = ae_buf_take(&b);
        ae_pyr.RunSimpleString(AS_STR(code)->data);
        ae_drop(code);
    }
    {   /* the helper module */
        ae_buf b = {0};
        ae_buf_puts(&b, "import sys, types\n__aether__ = types.ModuleType('__aether__')\nexec(");
        ae_val r = ae_reprv(ae_strv(AE_PY_HELPERS)); ae_buf_put(&b, AS_STR(r)->data, AS_STR(r)->len); ae_drop(r);
        ae_buf_puts(&b, ", __aether__.__dict__)\nsys.modules['__aether__'] = __aether__\n");
        ae_val code = ae_buf_take(&b);
        ae_pyr.RunSimpleString(AS_STR(code)->data);
        ae_drop(code);
        ae_pyr.helpers = ae_pyr.ImportModule("__aether__");
    }
    ae_pyr.ok = ae_pyr.helpers != NULL;
    ae_pyr.SaveThread();                               /* release the GIL: every call takes it */
    ae_unlock(&ae_py_init_lock);
    if (!ae_pyr.ok) ae_py_fail("the embedded Python failed to start");
}

/* a Python object held by Aether: an AE_CBLOB-like heap value with its own release */
typedef struct { ae_obj h; PyO o; } ae_pyobj;
static void ae_pyobj_release(ae_obj* o) {
    ae_pyobj* p = (ae_pyobj*)o;
    if (p->o && ae_pyr.ok) { int g = ae_pyr.GILEnsure(); ae_pyr.DecRef(p->o); ae_pyr.GILRelease(g); }
}
static ae_val ae_py_wrap(PyO o) {                       /* steals the reference */
    ae_pyobj* p = (ae_pyobj*)ae_new_obj(sizeof *p, AE_PYOBJ);
    p->o = o;
    return ae_obj_val(p, AE_PYOBJ);
}
static PyO ae_py_helper(const char* name) { return ae_pyr.GetAttrString(ae_pyr.helpers, name); }
static PyO ae_py_call1(PyO f, PyO arg) {               /* f(arg), new reference or NULL */
    PyO t = ae_pyr.TupleNew(1);
    ae_pyr.IncRef(arg); ae_pyr.TupleSetItem(t, 0, arg);
    PyO r = ae_pyr.Call(f, t, NULL);
    ae_pyr.DecRef(t);
    return r;
}
static ae_val ae_py_str_of(PyO s) {                     /* a Python str -> Str */
    ssize_t n = 0; const char* p = ae_pyr.UnicodeAsUTF8AndSize(s, &n);
    return p ? ae_strv_n(p, (int64_t)n) : ae_strv("");
}
static void ae_py_raise_fetched(const char* what, PyO v) {   /* a fetched exception value -> panic (GIL held) */
    char m[700];
    snprintf(m, sizeof m, "python error in %s", what);
    PyO f = ae_py_helper("fail");
    PyO s = (f && v) ? ae_py_call1(f, v) : NULL;
    if (s) { ae_val sv = ae_py_str_of(s); snprintf(m, sizeof m, "python error in %s: %s", what, AS_STR(sv)->data); ae_drop(sv); ae_pyr.DecRef(s); }
    else ae_pyr.ErrClear();
    if (f) ae_pyr.DecRef(f);
    ae_panic(ae_strn(m, strlen(m)));
}
static void ae_py_raise(const char* what) {             /* the pending Python exception -> panic (GIL held) */
    PyO t = NULL, v = NULL, tb = NULL;
    ae_pyr.ErrFetch(&t, &v, &tb);
    ae_pyr.ErrNormalize(&t, &v, &tb);
    ae_py_raise_fetched(what, v);
}

/* ------------------------------------------------------------------ conversions (GIL held) */
static PyO ae_to_py(ae_val v);
static ae_val ae_from_py(PyO o);
static PyO ae_to_py(ae_val v) {                         /* new reference */
    switch (v.tag) {
    case AE_NULL: ae_pyr.IncRef(ae_pyr.None); return ae_pyr.None;
    case AE_BOOL: return ae_pyr.BoolFromLong(v.u.b);
    case AE_INT: return ae_pyr.LongFromLongLong(v.u.i);
    case AE_FLOAT: return ae_pyr.FloatFromDouble(v.u.f);
    case AE_STR: return ae_pyr.UnicodeFromStringAndSize(AS_STR(v)->data, (ssize_t)AS_STR(v)->len);
    case AE_DEC: {
        ae_val s = ae_to_strv(v);
        PyO f = ae_py_helper("dec"), str = ae_pyr.UnicodeFromStringAndSize(AS_STR(s)->data, (ssize_t)AS_STR(s)->len);
        PyO r = ae_py_call1(f, str);
        ae_pyr.DecRef(f); ae_pyr.DecRef(str); ae_drop(s);
        return r;
    }
    case AE_LIST: {
        ae_listobj* l = AS_LIST(v); PyO r = ae_pyr.ListNew((ssize_t)l->len);
        for (int64_t i = 0; i < l->len; i++) ae_pyr.ListSetItem(r, (ssize_t)i, ae_to_py(l->items[i]));
        return r;
    }
    case AE_TUPLE: {
        ae_tupleobj* t = AS_TUPLE(v); PyO r = ae_pyr.TupleNew((ssize_t)t->n);
        for (int64_t i = 0; i < t->n; i++) ae_pyr.TupleSetItem(r, (ssize_t)i, ae_to_py(t->items[i]));
        return r;
    }
    case AE_MAP: {
        ae_mapobj* m = AS_MAP(v); PyO r = ae_pyr.DictNew();
        for (int64_t i = 0; i < m->nent; i++) if (m->ent[i].live) {
            PyO k = ae_to_py(m->ent[i].k), x = ae_to_py(m->ent[i].v);
            ae_pyr.DictSetItem(r, k, x); ae_pyr.DecRef(k); ae_pyr.DecRef(x);
        }
        return r;
    }
    case AE_STRUCT: {
        ae_structobj* s = AS_STRUCT(v); PyO r = ae_pyr.DictNew();
        for (int i = 0; i < s->t->nfields; i++) {
            PyO k = ae_pyr.UnicodeFromStringAndSize(s->t->fields[i], (ssize_t)strlen(s->t->fields[i])), x = ae_to_py(s->f[i]);
            ae_pyr.DictSetItem(r, k, x); ae_pyr.DecRef(k); ae_pyr.DecRef(x);
        }
        return r;
    }
    case AE_TENSOR: { ae_val l = ae_tensor_to_list(v); PyO r = ae_to_py(l); ae_drop(l); return r; }
    case AE_PYOBJ: ae_pyr.IncRef(((ae_pyobj*)v.u.o)->o); return ((ae_pyobj*)v.u.o)->o;
    default: { char m[160]; snprintf(m, sizeof m, "cannot pass a %s to Python", ae_tag_name(v)); ae_panic(ae_strn(m, strlen(m))); return NULL; }
    }
}
static ae_val ae_from_py_plain(PyO o) {
    if (o == ae_pyr.None) return AE_NULLV;
    if (ae_pyr.IsInstance(o, ae_pyr.BoolType) == 1) return ae_bool(o == ae_pyr.True_);
    if (ae_pyr.IsInstance(o, ae_pyr.LongType) == 1) {
        int ovf = 0; long long x = ae_pyr.LongAsLongLongAndOverflow(o, &ovf);
        if (ovf) ae_panic("Int overflow (Int is 64-bit)");
        return ae_int(x);
    }
    if (ae_pyr.IsInstance(o, ae_pyr.FloatType) == 1) return ae_float(ae_pyr.FloatAsDouble(o));
    if (ae_pyr.IsInstance(o, ae_pyr.UnicodeType) == 1) return ae_py_str_of(o);
    if (ae_pyr.IsInstance(o, ae_pyr.ListType) == 1) {
        ssize_t n = ae_pyr.ListSize(o); ae_val l = ae_list_newv(n);
        for (ssize_t i = 0; i < n; i++) ae_list_append(l, ae_from_py(ae_pyr.ListGetItem(o, i)));
        return l;
    }
    if (ae_pyr.IsInstance(o, ae_pyr.TupleType) == 1) {
        ssize_t n = ae_pyr.TupleSize(o);
        if (n >= 2) {                                   /* the helper's tagged forms */
            PyO tag = ae_pyr.TupleGetItem(o, 0);
            if (ae_pyr.IsInstance(tag, ae_pyr.UnicodeType) == 1) {
                ssize_t tl = 0; const char* tp = ae_pyr.UnicodeAsUTF8AndSize(tag, &tl);
                if (tp && !strcmp(tp, "__dec__")) { ae_val s = ae_py_str_of(ae_pyr.TupleGetItem(o, 1)); ae_val d = ae_decv(ae_s_to_dec(s)); ae_drop(s); return d; }
                if (tp && !strcmp(tp, "__tensor__") && n == 3) {
                    PyO sh = ae_pyr.TupleGetItem(o, 1), fl = ae_pyr.TupleGetItem(o, 2);
                    int64_t shape[AE_TMAXDIM]; int nd = (int)ae_pyr.TupleSize(sh);
                    for (int i = 0; i < nd && i < AE_TMAXDIM; i++) { int ov; shape[i] = ae_pyr.LongAsLongLongAndOverflow(ae_pyr.TupleGetItem(sh, i), &ov); }
                    ae_val t = ae_tensor_alloc("f64", shape, nd, NULL);
                    for (int64_t i = 0; i < AS_TENSOR(t)->size; i++) AS_TENSOR(t)->d[i] = ae_pyr.FloatAsDouble(ae_pyr.ListGetItem(fl, (ssize_t)i));
                    return t;
                }
            }
        }
        ae_val t = ae_tuple_newv(n);
        for (ssize_t i = 0; i < n; i++) AS_TUPLE(t)->items[i] = ae_from_py(ae_pyr.TupleGetItem(o, i));
        return t;
    }
    if (ae_pyr.IsInstance(o, ae_pyr.DictType) == 1) {
        ae_val m = ae_map_newv(); ssize_t pos = 0; PyO k, x;
        while (ae_pyr.DictNext(o, &pos, &k, &x)) ae_map_put(m, ae_from_py(k), ae_from_py(x));
        return m;
    }
    ae_pyr.IncRef(o);
    return ae_py_wrap(o);
}
static ae_val ae_from_py(PyO o) {                      /* borrowed o */
    PyO f = ae_py_helper("plain");
    PyO p = f ? ae_py_call1(f, o) : NULL;
    if (f) ae_pyr.DecRef(f);
    if (!p) { ae_pyr.ErrClear(); return ae_from_py_plain(o); }
    ae_val r = ae_from_py_plain(p);
    ae_pyr.DecRef(p);
    return r;
}

/* ------------------------------------------------------------------ operations */
static ae_val ae_py_import(const char* name) {
    ae_py_init();
    int g = ae_pyr.GILEnsure();
    PyO m = ae_pyr.ImportModule(name);
    if (!m) {
        PyO t = NULL, v = NULL, tb = NULL; ae_pyr.ErrFetch(&t, &v, &tb); ae_pyr.ErrNormalize(&t, &v, &tb);
        char msg[600]; snprintf(msg, sizeof msg, "import py '%s': ", name);
        PyO f = ae_py_helper("fail"); PyO s = (f && v) ? ae_py_call1(f, v) : NULL;
        if (s) { ae_val sv = ae_py_str_of(s); strncat(msg, AS_STR(sv)->data, sizeof msg - strlen(msg) - 1); ae_drop(sv); ae_pyr.DecRef(s); }
        ae_pyr.GILRelease(g);
        ae_panic(ae_strn(msg, strlen(msg)));
    }
    ae_pyr.GILRelease(g);
    return ae_py_wrap(m);
}
static ae_val ae_py_getattr(ae_val obj, const char* name) {      /* borrowed obj */
    int g = ae_pyr.GILEnsure();
    PyO a = ae_pyr.GetAttrString(((ae_pyobj*)obj.u.o)->o, name);
    if (!a) {
        ae_pyr.ErrClear();
        PyO f = ae_py_helper("tname"); PyO s = f ? ae_py_call1(f, ((ae_pyobj*)obj.u.o)->o) : NULL;
        char m[300]; ae_val sv = s ? ae_py_str_of(s) : ae_strv("object");
        snprintf(m, sizeof m, "foreign object %s has no attribute '%s'", AS_STR(sv)->data, name);
        ae_drop(sv); if (s) ae_pyr.DecRef(s); if (f) ae_pyr.DecRef(f);
        ae_pyr.GILRelease(g);
        ae_panic(ae_strn(m, strlen(m)));
    }
    ae_val r = ae_from_py(a);
    ae_pyr.DecRef(a);
    ae_pyr.GILRelease(g);
    return r;
}
static void ae_py_setattr(ae_val obj, const char* name, ae_val v) {
    int g = ae_pyr.GILEnsure();
    PyO x = ae_to_py(v);
    ae_pyr.SetAttrString(((ae_pyobj*)obj.u.o)->o, name, x);
    ae_pyr.DecRef(x);
    ae_pyr.GILRelease(g);
}
/* f(*args, **kwargs) for a Python callable (GIL held), new Aether value */
static ae_val ae_py_invoke(PyO f, int argc, ae_val* argv, int nkw, const char* const* kwn, ae_val* kwv) {
    PyO t = ae_pyr.TupleNew(argc);
    for (int i = 0; i < argc; i++) ae_pyr.TupleSetItem(t, i, ae_to_py(argv[i]));
    PyO kw = NULL;
    if (nkw) {
        kw = ae_pyr.DictNew();
        for (int i = 0; i < nkw; i++) {
            PyO k = ae_pyr.UnicodeFromStringAndSize(kwn[i], (ssize_t)strlen(kwn[i])), x = ae_to_py(kwv[i]);
            ae_pyr.DictSetItem(kw, k, x); ae_pyr.DecRef(k); ae_pyr.DecRef(x);
        }
    }
    PyO r = ae_pyr.Call(f, t, kw);
    ae_pyr.DecRef(t); if (kw) ae_pyr.DecRef(kw);
    if (!r) {
        PyO et = NULL, ev = NULL, etb = NULL;            /* take the exception before calling Python again */
        ae_pyr.ErrFetch(&et, &ev, &etb);
        ae_pyr.ErrNormalize(&et, &ev, &etb);
        PyO nf = ae_py_helper("name"); PyO ns = nf ? ae_py_call1(nf, f) : NULL;
        char what[200] = "call";
        if (ns) { ae_val sv = ae_py_str_of(ns); snprintf(what, sizeof what, "%s", AS_STR(sv)->data); ae_drop(sv); ae_pyr.DecRef(ns); }
        else ae_pyr.ErrClear();
        if (nf) ae_pyr.DecRef(nf);
        ae_py_raise_fetched(what, ev);
    }
    ae_val out = ae_from_py(r);
    ae_pyr.DecRef(r);
    return out;
}
/* obj.name(args, kw...) -- argv/kwv owned (dropped here) */
static ae_val ae_py_call_attr(ae_val obj, const char* name, int argc, ae_val* argv, int nkw, const char* const* kwn, ae_val* kwv) {
    int g = ae_pyr.GILEnsure();
    PyO f = ae_pyr.GetAttrString(((ae_pyobj*)obj.u.o)->o, name);
    if (!f) { ae_pyr.GILRelease(g); ae_val r = ae_py_getattr(obj, name); ae_drop(r); return AE_NULLV; }
    ae_val r = ae_py_invoke(f, argc, argv, nkw, kwn, kwv);
    ae_pyr.DecRef(f);
    ae_pyr.GILRelease(g);
    for (int i = 0; i < argc; i++) ae_drop(argv[i]);
    for (int i = 0; i < nkw; i++) ae_drop(kwv[i]);
    return r;
}
static ae_val ae_py_call_value(ae_val f, int argc, ae_val* argv) {    /* calling a Python callable value; argv borrowed */
    int g = ae_pyr.GILEnsure();
    ae_val r = ae_py_invoke(((ae_pyobj*)f.u.o)->o, argc, argv, 0, NULL, NULL);
    ae_pyr.GILRelease(g);
    return r;
}
/* an operator with a Python object operand: Python's own operator (a, b borrowed) */
static ae_val ae_py_binop(const char* op, ae_val a, ae_val b) {
    ae_py_init();
    int g = ae_pyr.GILEnsure();
    PyO f = ae_py_helper("binop");
    PyO t = ae_pyr.TupleNew(3);
    ae_pyr.TupleSetItem(t, 0, ae_pyr.UnicodeFromStringAndSize(op, (ssize_t)strlen(op)));
    ae_pyr.TupleSetItem(t, 1, ae_to_py(a));
    ae_pyr.TupleSetItem(t, 2, ae_to_py(b));
    PyO r = ae_pyr.Call(f, t, NULL);
    ae_pyr.DecRef(t); ae_pyr.DecRef(f);
    if (!r) { char w[16]; snprintf(w, sizeof w, "'%s'", strcmp(op, "neg") ? op : "-"); ae_py_raise(w); }
    ae_val out = ae_from_py(r);
    ae_pyr.DecRef(r);
    ae_pyr.GILRelease(g);
    return out;
}
static bool ae_py_truth(ae_val v) {                     /* a comparison's result as a Bool (owned in) */
    bool r = v.tag == AE_BOOL ? v.u.b : v.tag == AE_INT ? v.u.i != 0 : v.tag != AE_NULL;
    ae_drop(v); return r;
}
static void ae_py_repr_into(ae_buf* b, ae_val v) {
    int g = ae_pyr.GILEnsure();
    PyO s = ae_pyr.Repr(((ae_pyobj*)v.u.o)->o);
    if (s) { ae_val sv = ae_py_str_of(s); ae_buf_put(b, AS_STR(sv)->data, AS_STR(sv)->len); ae_drop(sv); ae_pyr.DecRef(s); }
    else { ae_pyr.ErrClear(); ae_buf_puts(b, "<python object>"); }
    ae_pyr.GILRelease(g);
}
static _Thread_local char ae_py_tname[128];
static const char* ae_py_type_name(ae_val v) {        /* type(v).__name__, like the AVM's type_name */
    int g = ae_pyr.GILEnsure();
    PyO f = ae_py_helper("tname"); PyO s = f ? ae_py_call1(f, ((ae_pyobj*)v.u.o)->o) : NULL;
    snprintf(ae_py_tname, sizeof ae_py_tname, "object");
    if (s) { ae_val sv = ae_py_str_of(s); snprintf(ae_py_tname, sizeof ae_py_tname, "%s", AS_STR(sv)->data); ae_drop(sv); ae_pyr.DecRef(s); }
    else ae_pyr.ErrClear();
    if (f) ae_pyr.DecRef(f);
    ae_pyr.GILRelease(g);
    return ae_py_tname;
}
static ae_val ae_py_iter_list(ae_val v) {              /* iterating a Python object: its items, converted */
    int g = ae_pyr.GILEnsure();
    PyO it = ae_pyr.GetIter(((ae_pyobj*)v.u.o)->o);
    if (!it) { ae_pyr.ErrClear(); ae_pyr.GILRelease(g); ae_type_panic("value is not iterable", v); }
    ae_val l = ae_list_newv(4); PyO x;
    while ((x = ae_pyr.IterNext(it))) { ae_list_append(l, ae_from_py(x)); ae_pyr.DecRef(x); }
    ae_pyr.DecRef(it);
    if (ae_pyr.ErrOccurred()) ae_py_raise("iteration");
    ae_pyr.GILRelease(g);
    return l;
}
#else
static void ae_py_setup(void) {}
static ae_val ae_py_import(const char* name) { (void)name; ae_panic("import py is not available on this target"); return AE_NULLV; }
static ae_val ae_py_getattr(ae_val o, const char* n) { (void)o; (void)n; return AE_NULLV; }
static void ae_py_setattr(ae_val o, const char* n, ae_val v) { (void)o; (void)n; (void)v; }
static ae_val ae_py_call_attr(ae_val o, const char* n, int c, ae_val* a, int k, const char* const* kn, ae_val* kv) {
    (void)o; (void)n; (void)c; (void)a; (void)k; (void)kn; (void)kv; return AE_NULLV; }
static ae_val ae_py_call_value(ae_val f, int c, ae_val* a) { (void)f; (void)c; (void)a; return AE_NULLV; }
static void ae_py_repr_into(ae_buf* b, ae_val v) { (void)v; ae_buf_puts(b, "<python object>"); }
static ae_val ae_py_binop(const char* op, ae_val a, ae_val b) { (void)op; (void)a; (void)b; return AE_NULLV; }
static bool ae_py_truth(ae_val v) { (void)v; return false; }
static ae_val ae_py_iter_list(ae_val v) { (void)v; return ae_list_newv(0); }
static void ae_pyobj_release(ae_obj* o) { (void)o; }
static const char* ae_py_type_name(ae_val v) { (void)v; return "object"; }
#endif
/* `for x in v`: a Python object iterates as the list of its items */
static ae_val ae_iter_source(ae_val v) {                /* owned in, owned out */
    if (v.tag != AE_PYOBJ) return v;
    ae_val l = ae_py_iter_list(v); ae_drop(v); return l;
}
/* obj.name(args, k=v): Python objects get the keyword arguments; other values the AVM methods */
static ae_val ae_call_method_kw(ae_val recv, const char* name, int argc, ae_val* argv, int nkw, const char* const* kwn, ae_val* kwv) {
    if (recv.tag == AE_PYOBJ) return ae_py_call_attr(recv, name, argc, argv, nkw, kwn, kwv);
    for (int i = 0; i < nkw; i++) ae_drop(kwv[i]);
    return ae_call_method(recv, name, argc, argv, AE_NULLV, false);
}

/* ==========================================================================
 * Aether native runtime: the operating-system layer under the standard library (std.fs, std.process,
 * std.time, std.crypto). Same primitives, results and error messages as aether/osprims.py:
 * "<operation> '<path>': <reason>" with reasons from one errno table on every OS. Paths are UTF-8
 * (UTF-16 on Windows underneath), directory listings are sorted, processes are started with their
 * standard streams captured, exactly like Python's subprocess.run(argv, input=..., capture_output=True).
 * ========================================================================== */
#include <errno.h>
#ifdef _WIN32
#  include <direct.h>
#  include <io.h>
#elif defined(__wasm__) || defined(ESP_PLATFORM) || defined(AE_NO_THREADS)
#  include <dirent.h>
#  include <sys/stat.h>
#  include <unistd.h>
#  include <fcntl.h>
#else
#  include <dirent.h>
#  include <sys/stat.h>
#  include <sys/wait.h>
#  include <poll.h>
#  include <fcntl.h>
#endif

static const char* ae_os_reason(int e, char* buf, size_t cap) {
    switch (e) {
    case ENOENT: return "no such file or directory";
    case EACCES: case EPERM: return "permission denied";
    case EEXIST: return "file exists";
    case ENOTDIR: return "not a directory";
    case EISDIR: return "is a directory";
    case ENOTEMPTY: return "directory not empty";
    case EXDEV: return "cross-device link";
    case EBUSY: return "resource busy";
    case ENOSPC: return "no space left on device";
    case EINVAL: return "invalid argument";
    case ENAMETOOLONG: return "file name too long";
    }
    snprintf(buf, cap, "os error %d", e);
    return buf;
}
static ae_val ae_os_err(const char* op, const char* path, int e) {
    char rb[32], m[1200];
    snprintf(m, sizeof m, "%s '%s': %s", op, path, ae_os_reason(e, rb, sizeof rb));
    return ae_result(false, ae_error(ae_strv(m)));
}
static ae_val ae_os_errtext(const char* op, const char* path, const char* why) {
    char m[1200]; snprintf(m, sizeof m, "%s '%s': %s", op, path, why);
    return ae_result(false, ae_error(ae_strv(m)));
}

#ifdef _WIN32
/* UTF-8 <-> UTF-16 and Win32 error codes -> errno (CPython's table for the codes that matter) */
static wchar_t* ae_w(const char* s) {
    int n = MultiByteToWideChar(CP_UTF8, 0, s, -1, NULL, 0);
    wchar_t* w = (wchar_t*)malloc(sizeof(wchar_t) * (n > 0 ? n : 1));
    if (n > 0) MultiByteToWideChar(CP_UTF8, 0, s, -1, w, n); else w[0] = 0;
    return w;
}
static ae_val ae_u8(const wchar_t* w) {
    int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, NULL, 0, NULL, NULL);
    char* s = (char*)malloc(n > 0 ? n : 1);
    if (n > 0) WideCharToMultiByte(CP_UTF8, 0, w, -1, s, n, NULL, NULL); else s[0] = 0;
    ae_val v = ae_strv(s); free(s); return v;
}
static int ae_winerr_errno(DWORD e) {
    switch (e) {
    case ERROR_FILE_NOT_FOUND: case ERROR_PATH_NOT_FOUND: case ERROR_INVALID_DRIVE: case ERROR_BAD_NETPATH: return ENOENT;
    case ERROR_ACCESS_DENIED: case ERROR_SHARING_VIOLATION: case ERROR_LOCK_VIOLATION: return EACCES;
    case ERROR_ALREADY_EXISTS: case ERROR_FILE_EXISTS: return EEXIST;
    case ERROR_DIR_NOT_EMPTY: return ENOTEMPTY;
    case ERROR_NOT_SAME_DEVICE: return EXDEV;
    case ERROR_DIRECTORY: return ENOTDIR;
    case ERROR_DISK_FULL: return ENOSPC;
    case ERROR_INVALID_NAME: case ERROR_INVALID_PARAMETER: return EINVAL;
    case ERROR_FILENAME_EXCED_RANGE: return ENAMETOOLONG;
    }
    return (int)e;
}
#endif

/* ------------------------------------------------------------------ files */
static ae_val ae_fs_read(ae_val path) {
    const char* p = ae_sdata(path);
#ifdef _WIN32
    wchar_t* w = ae_w(p); FILE* f = _wfopen(w, L"rb"); free(w);
#else
    FILE* f = fopen(p, "rb");
#endif
    if (!f) return ae_os_err("read", p, errno);
#ifndef _WIN32
    struct stat st;
    if (fstat(fileno(f), &st) == 0 && S_ISDIR(st.st_mode)) { fclose(f); return ae_os_err("read", p, EISDIR); }
#endif
    ae_buf b = {0}; char chunk[65536]; size_t n;
    while ((n = fread(chunk, 1, sizeof chunk, f)) > 0) ae_buf_put(&b, chunk, (int64_t)n);
    fclose(f);
    if (!b.p) ae_buf_put(&b, "", 0);
    return ae_result(true, ae_buf_take(&b));
}
static ae_val ae_fs_write(ae_val path, ae_val text, bool append) {
    const char* p = ae_sdata(path);
#ifdef _WIN32
    wchar_t* w = ae_w(p); FILE* f = _wfopen(w, append ? L"ab" : L"wb"); free(w);
#else
    FILE* f = fopen(p, append ? "ab" : "wb");
#endif
    if (!f) return ae_os_err("write", p, errno);
    size_t n = (size_t)AS_STR(text)->len;
    int ok = fwrite(AS_STR(text)->data, 1, n, f) == n;
    int e = errno;
    if (fclose(f) != 0 && ok) { ok = 0; e = errno; }
    if (!ok) return ae_os_err("write", p, e);
    return ae_result(true, AE_NULLV);
}
/* (kind, size, mtime): kind 0 missing, 1 file, 2 directory, 3 other */
static ae_val ae_fs_stat(ae_val path) {
    int64_t kind = 0, size = 0; double mtime = 0.0;
#ifdef _WIN32
    wchar_t* w = ae_w(ae_sdata(path));
    WIN32_FILE_ATTRIBUTE_DATA d;
    if (GetFileAttributesExW(w, GetFileExInfoStandard, &d)) {
        kind = (d.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) ? 2 : 1;
        size = kind == 1 ? (int64_t)(((uint64_t)d.nFileSizeHigh << 32) | d.nFileSizeLow) : 0;
        uint64_t t = ((uint64_t)d.ftLastWriteTime.dwHighDateTime << 32) | d.ftLastWriteTime.dwLowDateTime;
        int64_t ns = (int64_t)(t - 116444736000000000ULL) * 100;
        mtime = (double)(ns / 1000000000) + (double)(ns % 1000000000) * 1e-9;
    }
    free(w);
#else
    struct stat st;
    if (stat(ae_sdata(path), &st) == 0) {
        kind = S_ISREG(st.st_mode) ? 1 : S_ISDIR(st.st_mode) ? 2 : 3;
        size = (int64_t)st.st_size;
#  if defined(__APPLE__)
        mtime = (double)st.st_mtimespec.tv_sec + (double)st.st_mtimespec.tv_nsec * 1e-9;
#  else
        mtime = (double)st.st_mtim.tv_sec + (double)st.st_mtim.tv_nsec * 1e-9;
#  endif
    }
#endif
    ae_val t = ae_tuple_newv(3);
    AS_TUPLE(t)->items[0] = ae_int(kind); AS_TUPLE(t)->items[1] = ae_int(size); AS_TUPLE(t)->items[2] = ae_float(mtime);
    return t;
}
static int ae_cmp_strv(const void* a, const void* b) {
    const ae_val* x = (const ae_val*)a; const ae_val* y = (const ae_val*)b;
    return strcmp(AS_STR(*x)->data, AS_STR(*y)->data);          /* UTF-8 byte order = code point order */
}
static ae_val ae_fs_list(ae_val path) {
    const char* p = ae_sdata(path);
    ae_val l = ae_list_newv(16);
#ifdef _WIN32
    ae_val st = ae_fs_stat(path);
    int64_t kind = AS_TUPLE(st)->items[0].u.i; ae_drop(st);
    if (kind == 0) { ae_drop(l); return ae_os_err("list", p, ENOENT); }
    if (kind != 2) { ae_drop(l); return ae_os_err("list", p, ENOTDIR); }
    size_t n = strlen(p);
    char* pat = (char*)malloc(n + 3);
    memcpy(pat, p, n);
    if (n && p[n - 1] != '/' && p[n - 1] != '\\') pat[n++] = '\\';
    pat[n++] = '*'; pat[n] = 0;
    wchar_t* w = ae_w(pat); free(pat);
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW(w, &fd);
    free(w);
    if (h == INVALID_HANDLE_VALUE) {
        DWORD e = GetLastError();
        if (e != ERROR_FILE_NOT_FOUND) { ae_drop(l); return ae_os_err("list", p, ae_winerr_errno(e)); }
    } else {
        do {
            if (!wcscmp(fd.cFileName, L".") || !wcscmp(fd.cFileName, L"..")) continue;
            ae_list_append(l, ae_u8(fd.cFileName));
        } while (FindNextFileW(h, &fd));
        FindClose(h);
    }
#else
    DIR* d = opendir(p);
    if (!d) { ae_drop(l); return ae_os_err("list", p, errno); }
    struct dirent* e;
    while ((e = readdir(d))) {
        if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, "..")) continue;
        ae_list_append(l, ae_strv(e->d_name));
    }
    closedir(d);
#endif
    qsort(AS_LIST(l)->items, (size_t)AS_LIST(l)->len, sizeof(ae_val), ae_cmp_strv);
    return ae_result(true, l);
}
static ae_val ae_fs_mkdir(ae_val path) {
    const char* p = ae_sdata(path);
#ifdef _WIN32
    wchar_t* w = ae_w(p); int r = _wmkdir(w); free(w);
#else
    int r = mkdir(p, 0777);
#endif
    if (r != 0) return ae_os_err("mkdir", p, errno);
    return ae_result(true, AE_NULLV);
}
static ae_val ae_fs_remove(ae_val path) {
    const char* p = ae_sdata(path);
    ae_val st = ae_fs_stat(path);
    int64_t kind = AS_TUPLE(st)->items[0].u.i; ae_drop(st);
#ifdef _WIN32
    wchar_t* w = ae_w(p);
    int r = kind == 2 ? _wrmdir(w) : _wremove(w);
    free(w);
#else
    int r = kind == 2 ? rmdir(p) : unlink(p);
#endif
    if (r != 0) return ae_os_err("remove", p, errno);
    return ae_result(true, AE_NULLV);
}
static ae_val ae_fs_rename(ae_val src, ae_val dst) {
    const char* p = ae_sdata(src);
#ifdef _WIN32
    wchar_t* a = ae_w(p); wchar_t* b = ae_w(ae_sdata(dst));
    BOOL ok = MoveFileExW(a, b, MOVEFILE_REPLACE_EXISTING);
    DWORD e = ok ? 0 : GetLastError();
    free(a); free(b);
    if (!ok) return ae_os_err("rename", p, ae_winerr_errno(e));
#else
    if (rename(p, ae_sdata(dst)) != 0) return ae_os_err("rename", p, errno);
#endif
    return ae_result(true, AE_NULLV);
}
static ae_val ae_fs_cwd(void) {
#ifdef _WIN32
    wchar_t buf[4096];
    if (!_wgetcwd(buf, 4096)) return ae_strv(".");
    for (wchar_t* q = buf; *q; q++) if (*q == L'\\') *q = L'/';
    return ae_u8(buf);
#else
    char buf[4096];
    if (!getcwd(buf, sizeof buf)) return ae_strv(".");
    return ae_strv(buf);
#endif
}

/* ------------------------------------------------------------------ process */
static int ae_argc_saved = 0;
static char** ae_argv_saved = NULL;
static void ae_os_set_args(int argc, char** argv) { ae_argc_saved = argc; ae_argv_saved = argv; }
static ae_val ae_os_args(void) {
    ae_val l = ae_list_newv(ae_argc_saved);
#ifdef _WIN32
    int n = 0;
    LPWSTR* w = CommandLineToArgvW(GetCommandLineW(), &n);     /* UTF-8 arguments, whatever the code page */
    if (w) { for (int i = 1; i < n; i++) ae_list_append(l, ae_u8(w[i])); LocalFree(w); return l; }
#endif
    for (int i = 1; i < ae_argc_saved; i++) ae_list_append(l, ae_strv(ae_argv_saved[i]));
    return l;
}
static ae_val ae_os_env(ae_val name) {
    ae_val t = ae_tuple_newv(2);
#ifdef _WIN32
    wchar_t* w = ae_w(ae_sdata(name));
    DWORD n = GetEnvironmentVariableW(w, NULL, 0);
    if (n) {
        wchar_t* v = (wchar_t*)malloc(sizeof(wchar_t) * n);
        GetEnvironmentVariableW(w, v, n);
        AS_TUPLE(t)->items[0] = ae_bool(true); AS_TUPLE(t)->items[1] = ae_u8(v);
        free(v);
    } else { AS_TUPLE(t)->items[0] = ae_bool(GetLastError() != ERROR_ENVVAR_NOT_FOUND); AS_TUPLE(t)->items[1] = ae_strv(""); }
    free(w);
#else
    const char* v = getenv(ae_sdata(name));
    AS_TUPLE(t)->items[0] = ae_bool(v != NULL); AS_TUPLE(t)->items[1] = ae_strv(v ? v : "");
#endif
    return t;
}
static void ae_crlf_to_lf(ae_buf* b) {
    int64_t j = 0;
    for (int64_t i = 0; i < b->n; i++) { if (b->p[i] == '\r' && i + 1 < b->n && b->p[i + 1] == '\n') continue; b->p[j++] = b->p[i]; }
    b->n = j;
}
#ifdef _WIN32
typedef struct { HANDLE h; ae_buf out; } ae_pipe_reader;
static DWORD WINAPI ae_pipe_read_thread(LPVOID arg) {
    ae_pipe_reader* r = (ae_pipe_reader*)arg; char chunk[65536]; DWORD n;
    while (ReadFile(r->h, chunk, sizeof chunk, &n, NULL) && n) ae_buf_put(&r->out, chunk, n);
    return 0;
}
/* subprocess.list2cmdline: the quoting the C runtime's argument parser undoes */
static void ae_list2cmdline(ae_buf* b, ae_listobj* argv) {
    for (int64_t i = 0; i < argv->len; i++) {
        const char* a = ae_sdata(argv->items[i]);
        if (i) ae_buf_put(b, " ", 1);
        int quote = !*a || strchr(a, ' ') || strchr(a, '\t');
        if (quote) ae_buf_put(b, "\"", 1);
        int bs = 0;
        for (const char* c = a; *c; c++) {
            if (*c == '\\') { bs++; continue; }
            if (*c == '"') { for (int k = 0; k < bs * 2 + 1; k++) ae_buf_put(b, "\\", 1); ae_buf_put(b, "\"", 1); bs = 0; continue; }
            for (int k = 0; k < bs; k++) ae_buf_put(b, "\\", 1);
            bs = 0;
            ae_buf_put(b, c, 1);
        }
        for (int k = 0; k < (quote ? bs * 2 : bs); k++) ae_buf_put(b, "\\", 1);
        if (quote) ae_buf_put(b, "\"", 1);
    }
}
#endif
/* run argv[0] with argv[1:], feeding `input`: (exit code, stdout, stderr) */
static ae_val ae_os_run(ae_val argv, ae_val input) {
    ae_listobj* a = AS_LIST(argv);
    if (!a->len) return ae_os_errtext("run", "", "empty command");
    const char* prog = ae_sdata(a->items[0]);
    ae_buf out = {0}, err = {0};
    int code = 0;
    const char* in = AS_STR(input)->data; int64_t inlen = AS_STR(input)->len;
#if defined(__wasm__) || defined(ESP_PLATFORM) || defined(AE_NO_THREADS)
    (void)out; (void)err; (void)code; (void)in; (void)inlen;
    return ae_os_errtext("run", prog, "processes are not available on this target");
#elif defined(_WIN32)
    SECURITY_ATTRIBUTES sa = {sizeof sa, NULL, TRUE};
    HANDLE inr, inw, outr, outw, errr, errw;
    CreatePipe(&inr, &inw, &sa, 0); CreatePipe(&outr, &outw, &sa, 0); CreatePipe(&errr, &errw, &sa, 0);
    SetHandleInformation(inw, HANDLE_FLAG_INHERIT, 0); SetHandleInformation(outr, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(errr, HANDLE_FLAG_INHERIT, 0);
    ae_buf cmd = {0}; ae_list2cmdline(&cmd, a); ae_buf_put(&cmd, "", 1); cmd.p[cmd.n] = 0;
    wchar_t* wcmd = ae_w(cmd.p); free(cmd.p);
    STARTUPINFOW si; memset(&si, 0, sizeof si); si.cb = sizeof si;
    si.dwFlags = STARTF_USESTDHANDLES; si.hStdInput = inr; si.hStdOutput = outw; si.hStdError = errw;
    PROCESS_INFORMATION pi;
    BOOL ok = CreateProcessW(NULL, wcmd, NULL, NULL, TRUE, 0, NULL, NULL, &si, &pi);
    DWORD e = ok ? 0 : GetLastError();
    free(wcmd);
    CloseHandle(inr); CloseHandle(outw); CloseHandle(errw);
    if (!ok) { CloseHandle(inw); CloseHandle(outr); CloseHandle(errr); return ae_os_err("run", prog, ae_winerr_errno(e)); }
    ae_pipe_reader ro = {outr, {0}}, re = {errr, {0}};
    HANDLE t1 = CreateThread(NULL, 0, ae_pipe_read_thread, &ro, 0, NULL), t2 = CreateThread(NULL, 0, ae_pipe_read_thread, &re, 0, NULL);
    DWORD wn; int64_t off = 0;
    while (off < inlen && WriteFile(inw, in + off, (DWORD)(inlen - off > 65536 ? 65536 : inlen - off), &wn, NULL) && wn) off += wn;
    CloseHandle(inw);
    WaitForSingleObject(t1, INFINITE); WaitForSingleObject(t2, INFINITE); CloseHandle(t1); CloseHandle(t2);
    WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD ec = 0; GetExitCodeProcess(pi.hProcess, &ec); code = (int)ec;
    CloseHandle(pi.hProcess); CloseHandle(pi.hThread); CloseHandle(outr); CloseHandle(errr);
    out = ro.out; err = re.out;
#else
    int pin[2], pout[2], perr[2], pexec[2];
    if (pipe(pin) || pipe(pout) || pipe(perr) || pipe(pexec)) return ae_os_err("run", prog, errno);
    fcntl(pexec[1], F_SETFD, FD_CLOEXEC);
    char** cargv = (char**)malloc(sizeof(char*) * (size_t)(a->len + 1));
    for (int64_t i = 0; i < a->len; i++) cargv[i] = (char*)ae_sdata(a->items[i]);
    cargv[a->len] = NULL;
    pid_t pid = fork();
    if (pid == 0) {
        dup2(pin[0], 0); dup2(pout[1], 1); dup2(perr[1], 2);
        close(pin[1]); close(pout[0]); close(perr[0]); close(pexec[0]);
        execvp(cargv[0], cargv);
        int e = errno; ssize_t w = write(pexec[1], &e, sizeof e); (void)w;
        _exit(127);
    }
    free(cargv);
    close(pin[0]); close(pout[1]); close(perr[1]); close(pexec[1]);
    if (pid < 0) { int e = errno; close(pin[1]); close(pout[0]); close(perr[0]); close(pexec[0]); return ae_os_err("run", prog, e); }
    int ce = 0;
    if (read(pexec[0], &ce, sizeof ce) == (ssize_t)sizeof ce) {          /* exec failed in the child */
        close(pexec[0]); close(pin[1]); close(pout[0]); close(perr[0]); waitpid(pid, NULL, 0);
        return ae_os_err("run", prog, ce);
    }
    close(pexec[0]);
    int64_t off = 0;
    if (!inlen) { close(pin[1]); pin[1] = -1; }
    struct pollfd fds[3];
    int open_out = 1, open_err = 1;
    char chunk[65536];
    while (open_out || open_err || pin[1] >= 0) {
        int n = 0;
        if (open_out) { fds[n].fd = pout[0]; fds[n].events = POLLIN; n++; }
        if (open_err) { fds[n].fd = perr[0]; fds[n].events = POLLIN; n++; }
        if (pin[1] >= 0) { fds[n].fd = pin[1]; fds[n].events = POLLOUT; n++; }
        if (poll(fds, (nfds_t)n, -1) < 0) { if (errno == EINTR) continue; break; }
        for (int i = 0; i < n; i++) {
            if (!fds[i].revents) continue;
            if (fds[i].fd == pin[1]) {
                ssize_t w = write(pin[1], in + off, (size_t)(inlen - off > 65536 ? 65536 : inlen - off));
                if (w > 0) off += w;
                if (w <= 0 || off >= inlen) { close(pin[1]); pin[1] = -1; }
                continue;
            }
            ssize_t r = read(fds[i].fd, chunk, sizeof chunk);
            if (r > 0) ae_buf_put(fds[i].fd == pout[0] ? &out : &err, chunk, r);
            else { if (fds[i].fd == pout[0]) open_out = 0; else open_err = 0; }
        }
    }
    close(pout[0]); close(perr[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    code = WIFEXITED(status) ? WEXITSTATUS(status) : -WTERMSIG(status);
#endif
    ae_crlf_to_lf(&out); ae_crlf_to_lf(&err);
    if (!out.p) ae_buf_put(&out, "", 0);
    if (!err.p) ae_buf_put(&err, "", 0);
    ae_val t = ae_tuple_newv(3);
    AS_TUPLE(t)->items[0] = ae_int(code); AS_TUPLE(t)->items[1] = ae_buf_take(&out); AS_TUPLE(t)->items[2] = ae_buf_take(&err);
    return ae_result(true, t);
}

/* ------------------------------------------------------------------ time */
#if defined(AE_NO_THREADS)
static double ae_time_mono(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }
#else
static double ae_time_mono(void) { return (double)ae_mono_ns() / 1e9; }
#endif
/* [year, month, day, hour, minute, second, weekday (0 = Monday), yearday (1-based), utc offset seconds] */
static ae_val ae_time_parts(double ts, bool utc) {
    time_t t = (time_t)floor(ts);
    struct tm tm; int64_t off = 0;
#ifdef _WIN32
    if (utc) gmtime_s(&tm, &t);
    else { localtime_s(&tm, &t); struct tm c = tm; off = (int64_t)_mkgmtime(&c) - (int64_t)t; }
#elif defined(ESP_PLATFORM) || defined(__newlib__)
    if (utc) gmtime_r(&t, &tm);
    else { localtime_r(&t, &tm); off = 0; }
#else
    if (utc) gmtime_r(&t, &tm);
    else { localtime_r(&t, &tm); off = tm.tm_gmtoff; }
#endif
    int64_t v[9] = {tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec,
                    (tm.tm_wday + 6) % 7, tm.tm_yday + 1, off};
    ae_val l = ae_list_newv(9);
    for (int i = 0; i < 9; i++) ae_list_append(l, ae_int(v[i]));
    return l;
}

/* ------------------------------------------------------------------ SHA-256 */
static const uint32_t ae_sha_k[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01,
    0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
    0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
    0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08,
    0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
#define AE_ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
static void ae_sha_block(uint32_t* h, const unsigned char* p) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++) w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 | (uint32_t)p[4 * i + 2] << 8 | p[4 * i + 3];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = AE_ROR(w[i - 15], 7) ^ AE_ROR(w[i - 15], 18) ^ (w[i - 15] >> 3);
        uint32_t s1 = AE_ROR(w[i - 2], 17) ^ AE_ROR(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t t1 = hh + (AE_ROR(e, 6) ^ AE_ROR(e, 11) ^ AE_ROR(e, 25)) + ((e & f) ^ (~e & g)) + ae_sha_k[i] + w[i];
        uint32_t t2 = (AE_ROR(a, 2) ^ AE_ROR(a, 13) ^ AE_ROR(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
}
static ae_val ae_sha256_bytes(const unsigned char* data, uint64_t n) {
    uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    uint64_t i = 0;
    for (; i + 64 <= n; i += 64) ae_sha_block(h, data + i);
    unsigned char tail[128]; uint64_t rest = n - i;
    memcpy(tail, data + i, (size_t)rest);
    tail[rest] = 0x80;
    uint64_t len = rest + 1 <= 56 ? 64 : 128;
    memset(tail + rest + 1, 0, (size_t)(len - rest - 1));
    uint64_t bits = n * 8;
    for (int k = 0; k < 8; k++) tail[len - 1 - k] = (unsigned char)(bits >> (8 * k));
    ae_sha_block(h, tail);
    if (len == 128) ae_sha_block(h, tail + 64);
    char hex[65];
    for (int k = 0; k < 8; k++) snprintf(hex + 8 * k, 9, "%08x", (unsigned int)h[k]);
    return ae_strv(hex);
}
static ae_val ae_sha256(ae_val v) {                    /* Str (UTF-8 bytes) or List of byte values */
    if (v.tag == AE_STR) return ae_sha256_bytes((const unsigned char*)AS_STR(v)->data, (uint64_t)AS_STR(v)->len);
    ae_listobj* l = ae_list_of(v);
    unsigned char* b = (unsigned char*)malloc((size_t)(l->len ? l->len : 1));
    for (int64_t i = 0; i < l->len; i++) b[i] = (unsigned char)(ae_as_int(l->items[i]) & 0xFF);
    ae_val r = ae_sha256_bytes(b, (uint64_t)l->len);
    free(b);
    return r;
}

/* ------------------------------------------------------------------ code points and bytes */
static int64_t ae_ord(ae_val s) {
    if (s.tag != AE_STR || ae_str_cps(s) != 1) {
        char m[120];
        if (s.tag == AE_STR) snprintf(m, sizeof m, "ord() expects a 1-character Str, got %lld", (long long)ae_str_cps(s));
        else snprintf(m, sizeof m, "ord() expects a 1-character Str, got a non-Str");
        ae_panic(ae_strn(m, strlen(m)));
    }
    const unsigned char* p = (const unsigned char*)AS_STR(s)->data;
    if (p[0] < 0x80) return p[0];
    if ((p[0] & 0xE0) == 0xC0) return ((p[0] & 0x1F) << 6) | (p[1] & 0x3F);
    if ((p[0] & 0xF0) == 0xE0) return ((p[0] & 0x0F) << 12) | ((p[1] & 0x3F) << 6) | (p[2] & 0x3F);
    return ((p[0] & 0x07) << 18) | ((p[1] & 0x3F) << 12) | ((p[2] & 0x3F) << 6) | (p[3] & 0x3F);
}
static ae_val ae_chr(int64_t n) {
    if (n < 0 || n > 0x10FFFF || (n >= 0xD800 && n <= 0xDFFF)) {
        char m[100]; snprintf(m, sizeof m, "chr() code point out of range: %lld", (long long)n); ae_panic(ae_strn(m, strlen(m)));
    }
    char b[4]; int k;
    if (n < 0x80) { b[0] = (char)n; k = 1; }
    else if (n < 0x800) { b[0] = (char)(0xC0 | (n >> 6)); b[1] = (char)(0x80 | (n & 0x3F)); k = 2; }
    else if (n < 0x10000) { b[0] = (char)(0xE0 | (n >> 12)); b[1] = (char)(0x80 | ((n >> 6) & 0x3F)); b[2] = (char)(0x80 | (n & 0x3F)); k = 3; }
    else { b[0] = (char)(0xF0 | (n >> 18)); b[1] = (char)(0x80 | ((n >> 12) & 0x3F)); b[2] = (char)(0x80 | ((n >> 6) & 0x3F)); b[3] = (char)(0x80 | (n & 0x3F)); k = 4; }
    return ae_strv_n(b, k);
}
/* UTF-8 decoding with U+FFFD for each invalid sequence (Python's errors="replace") */
static ae_val ae_from_bytes(ae_val list) {
    ae_listobj* l = ae_list_of(list);
    ae_buf b = {0};
    int64_t i = 0, n = l->len;
    unsigned char* s = (unsigned char*)malloc((size_t)(n ? n : 1));
    for (int64_t k = 0; k < n; k++) s[k] = (unsigned char)(ae_as_int(l->items[k]) & 0xFF);
    static const char repl[3] = {(char)0xEF, (char)0xBF, (char)0xBD};
    while (i < n) {
        unsigned char c = s[i];
        int need = c < 0x80 ? 0 : (c >= 0xC2 && c <= 0xDF) ? 1 : (c >= 0xE0 && c <= 0xEF) ? 2 : (c >= 0xF0 && c <= 0xF4) ? 3 : -1;
        if (need < 0) { ae_buf_put(&b, repl, 3); i++; continue; }
        int ok = 1, k;
        for (k = 1; k <= need; k++) {
            if (i + k >= n) { ok = 0; break; }
            unsigned char d = s[i + k];
            unsigned char lo = 0x80, hi = 0xBF;
            if (k == 1) {
                if (c == 0xE0) lo = 0xA0; else if (c == 0xED) hi = 0x9F; else if (c == 0xF0) lo = 0x90; else if (c == 0xF4) hi = 0x8F;
            }
            if (d < lo || d > hi) { ok = 0; break; }
        }
        if (!ok) { ae_buf_put(&b, repl, 3); i += k > 1 ? k : 1; continue; }
        ae_buf_put(&b, (const char*)s + i, need + 1);
        i += need + 1;
    }
    free(s);
    if (!b.p) ae_buf_put(&b, "", 0);
    return ae_buf_take(&b);
}

/* ------------------------------------------------------------------ secure randomness */
#ifdef _WIN32
#  include <bcrypt.h>
#elif defined(__linux__) && !defined(__wasm__)
#  include <sys/random.h>
#endif
static ae_val ae_os_random(int64_t n) {
    if (n < 0) ae_panic("random byte count must be >= 0");
    unsigned char* b = (unsigned char*)malloc((size_t)(n ? n : 1));
    int ok = 1;
#ifdef _WIN32
    ok = BCryptGenRandom(NULL, b, (ULONG)n, BCRYPT_USE_SYSTEM_PREFERRED_RNG) == 0;
#elif defined(__wasm__)
    for (int64_t got = 0; got < n; got += 256) if (getentropy(b + got, (size_t)(n - got > 256 ? 256 : n - got)) != 0) { ok = 0; break; }
#elif defined(__linux__)
    for (int64_t got = 0; got < n; ) { ssize_t r = getrandom(b + got, (size_t)(n - got), 0); if (r < 0) { if (errno == EINTR) continue; ok = 0; break; } got += r; }
#else
    arc4random_buf(b, (size_t)n);
#endif
    if (!ok) { free(b); ae_panic("the operating system's random source failed"); }
    ae_val l = ae_list_newv(n);
    for (int64_t i = 0; i < n; i++) ae_list_append(l, ae_int(b[i]));
    free(b);
    return l;
}

/* ==========================================================================
 * Aether native runtime: to_json / from_json -- byte-for-byte what the AVM produces through Python's json
 * module: ", " and ": " separators, ASCII output with \uXXXX escapes (lowercase hex, surrogate pairs above
 * U+FFFF), repr() floats, NaN / Infinity, and the same error messages with line, column and character
 * positions ("Expecting ',' delimiter: line 1 column 9 (char 8)").
 * ========================================================================== */
static void ae_json_str(ae_buf* b, const char* s, int64_t n) {
    static const char hex[] = "0123456789abcdef";
    ae_buf_put(b, "\"", 1);
    int64_t i = 0;
    while (i < n) {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x80) {
            char e[8];
            switch (c) {
            case '"': ae_buf_put(b, "\\\"", 2); break;
            case '\\': ae_buf_put(b, "\\\\", 2); break;
            case '\n': ae_buf_put(b, "\\n", 2); break;
            case '\r': ae_buf_put(b, "\\r", 2); break;
            case '\t': ae_buf_put(b, "\\t", 2); break;
            case '\b': ae_buf_put(b, "\\b", 2); break;
            case '\f': ae_buf_put(b, "\\f", 2); break;
            default:
                if (c < 0x20) { e[0] = '\\'; e[1] = 'u'; e[2] = '0'; e[3] = '0'; e[4] = hex[c >> 4]; e[5] = hex[c & 15]; ae_buf_put(b, e, 6); }
                else ae_buf_put(b, (const char*)&c, 1);
            }
            i++;
            continue;
        }
        int len = (c & 0xE0) == 0xC0 ? 2 : (c & 0xF0) == 0xE0 ? 3 : 4;
        uint32_t cp = len == 2 ? (c & 0x1Fu) : len == 3 ? (c & 0x0Fu) : (c & 0x07u);
        for (int k = 1; k < len && i + k < n; k++) cp = (cp << 6) | ((unsigned char)s[i + k] & 0x3Fu);
        i += len;
        uint32_t units[2]; int nu = 0;
        if (cp >= 0x10000) { cp -= 0x10000; units[nu++] = 0xD800 + (cp >> 10); units[nu++] = 0xDC00 + (cp & 0x3FF); }
        else units[nu++] = cp;
        for (int u = 0; u < nu; u++) {
            char e[6] = {'\\', 'u', hex[(units[u] >> 12) & 15], hex[(units[u] >> 8) & 15], hex[(units[u] >> 4) & 15], hex[units[u] & 15]};
            ae_buf_put(b, e, 6);
        }
    }
    ae_buf_put(b, "\"", 1);
}
static void ae_json_enc(ae_buf* b, ae_val v, int depth) {
    if (depth > 1000) ae_panic("to_json: value nested too deeply");
    switch (v.tag) {
    case AE_NULL: ae_buf_puts(b, "null"); return;
    case AE_BOOL: ae_buf_puts(b, v.u.b ? "true" : "false"); return;
    case AE_INT: { char t[32]; snprintf(t, sizeof t, "%lld", (long long)v.u.i); ae_buf_puts(b, t); return; }
    case AE_FLOAT:
        if (isnan(v.u.f)) ae_buf_puts(b, "NaN");
        else if (isinf(v.u.f)) ae_buf_puts(b, v.u.f > 0 ? "Infinity" : "-Infinity");
        else ae_buf_puts(b, ae_f64_str(v.u.f));
        return;
    case AE_STR: ae_json_str(b, AS_STR(v)->data, AS_STR(v)->len); return;
    case AE_DEC: { ae_val s = ae_to_strv(v); ae_json_str(b, AS_STR(s)->data, AS_STR(s)->len); ae_drop(s); return; }
    case AE_LIST: case AE_TUPLE: {
        int64_t n = v.tag == AE_LIST ? AS_LIST(v)->len : AS_TUPLE(v)->n;
        ae_buf_puts(b, "[");
        for (int64_t i = 0; i < n; i++) {
            if (i) ae_buf_puts(b, ", ");
            ae_json_enc(b, v.tag == AE_LIST ? AS_LIST(v)->items[i] : AS_TUPLE(v)->items[i], depth + 1);
        }
        ae_buf_puts(b, "]");
        return;
    }
    case AE_MAP: {
        ae_mapobj* m = AS_MAP(v); int first = 1;
        ae_buf_puts(b, "{");
        for (int64_t i = 0; i < m->nent; i++) if (m->ent[i].live) {
            if (!first) ae_buf_puts(b, ", ");
            first = 0;
            ae_val k = ae_to_strv(m->ent[i].k);          /* keys as Aether prints them */
            ae_json_str(b, AS_STR(k)->data, AS_STR(k)->len); ae_drop(k);
            ae_buf_puts(b, ": ");
            ae_json_enc(b, m->ent[i].v, depth + 1);
        }
        ae_buf_puts(b, "}");
        return;
    }
    case AE_STRUCT: {
        ae_structobj* s = AS_STRUCT(v);
        ae_buf_puts(b, "{");
        for (int i = 0; i < s->t->nfields; i++) {
            if (i) ae_buf_puts(b, ", ");
            ae_json_str(b, s->t->fields[i], (int64_t)strlen(s->t->fields[i]));
            ae_buf_puts(b, ": ");
            ae_json_enc(b, s->f[i], depth + 1);
        }
        ae_buf_puts(b, "}");
        return;
    }
    case AE_TENSOR: { ae_val l = ae_tensor_to_list(v); ae_json_enc(b, l, depth + 1); ae_drop(l); return; }
    default: {
        char m[160]; snprintf(m, sizeof m, "to_json: cannot encode a value of type %s", ae_tag_name(v));
        ae_panic(ae_strn(m, strlen(m)));
    }
    }
}
static ae_val ae_to_json(ae_val v) { ae_buf b = {0}; ae_json_enc(&b, v, 0); return ae_buf_take(&b); }

/* ------------------------------------------------------------------ parsing */
typedef struct { const char* s; int64_t n, i; char err[300]; int64_t errpos; } ae_jp;
static int ae_jp_fail(ae_jp* p, const char* msg, int64_t pos) {
    if (!p->err[0]) { snprintf(p->err, sizeof p->err, "%s", msg); p->errpos = pos; }
    return 0;
}
static void ae_jp_ws(ae_jp* p) { while (p->i < p->n && (p->s[p->i] == ' ' || p->s[p->i] == '\t' || p->s[p->i] == '\n' || p->s[p->i] == '\r')) p->i++; }
static int ae_jp_value(ae_jp* p, ae_val* out, int depth);
static int ae_jp_hex4(ae_jp* p, int64_t at, uint32_t* out) {
    if (at + 4 > p->n) return 0;
    uint32_t v = 0;
    for (int k = 0; k < 4; k++) {
        char c = p->s[at + k]; v <<= 4;
        if (c >= '0' && c <= '9') v |= (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') v |= (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') v |= (uint32_t)(c - 'A' + 10);
        else return 0;
    }
    *out = v;
    return 1;
}
static void ae_put_cp(ae_buf* b, uint32_t cp) {
    char t[4]; int k;
    if (cp >= 0xD800 && cp <= 0xDFFF) cp = 0xFFFD;            /* a lone surrogate cannot be UTF-8 */
    if (cp < 0x80) { t[0] = (char)cp; k = 1; }
    else if (cp < 0x800) { t[0] = (char)(0xC0 | (cp >> 6)); t[1] = (char)(0x80 | (cp & 0x3F)); k = 2; }
    else if (cp < 0x10000) { t[0] = (char)(0xE0 | (cp >> 12)); t[1] = (char)(0x80 | ((cp >> 6) & 0x3F)); t[2] = (char)(0x80 | (cp & 0x3F)); k = 3; }
    else { t[0] = (char)(0xF0 | (cp >> 18)); t[1] = (char)(0x80 | ((cp >> 12) & 0x3F)); t[2] = (char)(0x80 | ((cp >> 6) & 0x3F)); t[3] = (char)(0x80 | (cp & 0x3F)); k = 4; }
    ae_buf_put(b, t, k);
}
static int ae_jp_string(ae_jp* p, ae_val* out) {            /* p->i at the opening quote */
    int64_t start = p->i++;
    ae_buf b = {0};
    for (;;) {
        if (p->i >= p->n) { free(b.p); return ae_jp_fail(p, "Unterminated string starting at", start); }
        unsigned char c = (unsigned char)p->s[p->i];
        if (c == '"') { p->i++; break; }
        if (c < 0x20) { free(b.p); return ae_jp_fail(p, "Invalid control character at", p->i); }
        if (c != '\\') { ae_buf_put(&b, (const char*)&c, 1); p->i++; continue; }
        if (p->i + 1 >= p->n) { free(b.p); return ae_jp_fail(p, "Unterminated string starting at", start); }
        char e = p->s[p->i + 1];
        switch (e) {
        case '"': ae_buf_put(&b, "\"", 1); break; case '\\': ae_buf_put(&b, "\\", 1); break; case '/': ae_buf_put(&b, "/", 1); break;
        case 'b': ae_buf_put(&b, "\b", 1); break; case 'f': ae_buf_put(&b, "\f", 1); break; case 'n': ae_buf_put(&b, "\n", 1); break;
        case 'r': ae_buf_put(&b, "\r", 1); break; case 't': ae_buf_put(&b, "\t", 1); break;
        case 'u': {
            uint32_t cp;
            if (!ae_jp_hex4(p, p->i + 2, &cp)) { free(b.p); return ae_jp_fail(p, "Invalid \\uXXXX escape", p->i + 1); }
            p->i += 6;
            if (cp >= 0xD800 && cp <= 0xDBFF && p->i + 1 < p->n && p->s[p->i] == '\\' && p->s[p->i + 1] == 'u') {
                uint32_t lo;
                if (ae_jp_hex4(p, p->i + 2, &lo) && lo >= 0xDC00 && lo <= 0xDFFF) { cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00); p->i += 6; }
            }
            ae_put_cp(&b, cp);
            continue;
        }
        default: free(b.p); return ae_jp_fail(p, "Invalid \\escape", p->i);
        }
        p->i += 2;
    }
    if (!b.p) ae_buf_put(&b, "", 0);
    *out = ae_buf_take(&b);
    return 1;
}
static int ae_jp_number(ae_jp* p, ae_val* out) {
    int64_t st = p->i, i = p->i;
    if (i < p->n && p->s[i] == '-') i++;
    if (i >= p->n || p->s[i] < '0' || p->s[i] > '9') return ae_jp_fail(p, "Expecting value", st);
    if (p->s[i] == '0') i++; else while (i < p->n && p->s[i] >= '0' && p->s[i] <= '9') i++;
    int isfloat = 0;
    if (i + 1 < p->n && p->s[i] == '.' && p->s[i + 1] >= '0' && p->s[i + 1] <= '9') {
        isfloat = 1; i++;
        while (i < p->n && p->s[i] >= '0' && p->s[i] <= '9') i++;
    }
    if (i < p->n && (p->s[i] == 'e' || p->s[i] == 'E')) {
        int64_t j = i + 1;
        if (j < p->n && (p->s[j] == '+' || p->s[j] == '-')) j++;
        if (j < p->n && p->s[j] >= '0' && p->s[j] <= '9') { isfloat = 1; i = j; while (i < p->n && p->s[i] >= '0' && p->s[i] <= '9') i++; }
    }
    char* t = (char*)malloc((size_t)(i - st + 1)); memcpy(t, p->s + st, (size_t)(i - st)); t[i - st] = 0;
    p->i = i;
    if (isfloat) { *out = ae_float(strtod(t, NULL)); free(t); return 1; }
    errno = 0;
    long long v = strtoll(t, NULL, 10);
    free(t);
    if (errno == ERANGE) { snprintf(p->err, sizeof p->err, "integer out of range (Int is 64-bit)"); p->errpos = -1; return 0; }
    *out = ae_int(v);
    return 1;
}
static int ae_jp_lit(ae_jp* p, const char* w) { size_t l = strlen(w); if ((int64_t)l <= p->n - p->i && !memcmp(p->s + p->i, w, l)) { p->i += (int64_t)l; return 1; } return 0; }
static int ae_jp_value(ae_jp* p, ae_val* out, int depth) {
    if (depth > 1000) { snprintf(p->err, sizeof p->err, "maximum recursion depth exceeded while decoding a JSON document"); p->errpos = -1; return 0; }
    if (p->i >= p->n) return ae_jp_fail(p, "Expecting value", p->i);
    char c = p->s[p->i];
    if (c == '"') return ae_jp_string(p, out);
    if (c == '{') {
        int64_t at = ++p->i;
        (void)at;
        ae_val m = ae_map_newv();
        ae_jp_ws(p);
        if (p->i < p->n && p->s[p->i] == '}') { p->i++; *out = m; return 1; }
        for (;;) {
            if (p->i >= p->n || p->s[p->i] != '"') { ae_drop(m); return ae_jp_fail(p, "Expecting property name enclosed in double quotes", p->i); }
            ae_val k, v;
            if (!ae_jp_string(p, &k)) { ae_drop(m); return 0; }
            ae_jp_ws(p);
            if (p->i >= p->n || p->s[p->i] != ':') { ae_drop(k); ae_drop(m); return ae_jp_fail(p, "Expecting ':' delimiter", p->i); }
            p->i++;
            ae_jp_ws(p);
            if (!ae_jp_value(p, &v, depth + 1)) { ae_drop(k); ae_drop(m); return 0; }
            ae_map_put(m, k, v);
            ae_jp_ws(p);
            if (p->i < p->n && p->s[p->i] == '}') { p->i++; *out = m; return 1; }
            if (p->i >= p->n || p->s[p->i] != ',') { ae_drop(m); return ae_jp_fail(p, "Expecting ',' delimiter", p->i); }
            p->i++;
            ae_jp_ws(p);
        }
    }
    if (c == '[') {
        p->i++;
        ae_val l = ae_list_newv(4);
        ae_jp_ws(p);
        if (p->i < p->n && p->s[p->i] == ']') { p->i++; *out = l; return 1; }
        for (;;) {
            ae_val v;
            if (!ae_jp_value(p, &v, depth + 1)) { ae_drop(l); return 0; }
            ae_list_append(l, v);
            ae_jp_ws(p);
            if (p->i < p->n && p->s[p->i] == ']') { p->i++; *out = l; return 1; }
            if (p->i >= p->n || p->s[p->i] != ',') { ae_drop(l); return ae_jp_fail(p, "Expecting ',' delimiter", p->i); }
            p->i++;
            ae_jp_ws(p);
        }
    }
    if (ae_jp_lit(p, "null")) { *out = AE_NULLV; return 1; }
    if (ae_jp_lit(p, "true")) { *out = ae_bool(true); return 1; }
    if (ae_jp_lit(p, "false")) { *out = ae_bool(false); return 1; }
    if (ae_jp_lit(p, "NaN")) { *out = ae_float(NAN); return 1; }
    if (ae_jp_lit(p, "Infinity")) { *out = ae_float(INFINITY); return 1; }
    if (ae_jp_lit(p, "-Infinity")) { *out = ae_float(-INFINITY); return 1; }
    if (c == '-' || (c >= '0' && c <= '9')) return ae_jp_number(p, out);
    return ae_jp_fail(p, "Expecting value", p->i);
}
static int64_t ae_cp_index(const char* s, int64_t byte) {      /* code points before a byte offset */
    int64_t n = 0;
    for (int64_t i = 0; i < byte; i++) if (((unsigned char)s[i] & 0xC0) != 0x80) n++;
    return n;
}
static ae_val ae_from_json(ae_val text) {
    ae_jp p; memset(&p, 0, sizeof p);
    p.s = AS_STR(text)->data; p.n = AS_STR(text)->len;
    ae_val v = AE_NULLV;
    ae_jp_ws(&p);
    int ok = ae_jp_value(&p, &v, 0);
    if (ok) {
        ae_jp_ws(&p);
        if (p.i != p.n) { ae_drop(v); ok = 0; ae_jp_fail(&p, "Extra data", p.i); }
    }
    if (ok) return ae_result(true, v);
    char m[500];
    if (p.errpos < 0) snprintf(m, sizeof m, "%s", p.err);
    else {
        /* Python's JSONDecodeError: line, column and character positions in code points */
        int64_t pos = ae_cp_index(p.s, p.errpos), line = 1, lastnl = -1;
        for (int64_t i = 0, cp = 0; i < p.errpos; i++) {
            if (((unsigned char)p.s[i] & 0xC0) == 0x80) continue;
            if (p.s[i] == '\n') { line++; lastnl = cp; }
            cp++;
        }
        snprintf(m, sizeof m, "%s: line %lld column %lld (char %lld)", p.err, (long long)line, (long long)(pos - lastnl), (long long)pos);
    }
    return ae_result(false, ae_error(ae_strv(m)));
}

/* ==========================================================================
 * Aether native runtime: TCP sockets for fibers (std.net) -- the AVM's semantics (aether/net.py).
 *
 * Sockets are non-blocking. An operation that would block parks the calling fiber on a netpoller: one
 * thread waiting in poll() (WSAPoll on Windows) for every socket fibers are waiting on, which wakes each
 * fiber when its socket is ready. No worker thread ever blocks on the network. Code that is not running
 * in a fiber (main) simply waits on its own socket. recv() returns the bytes as a Str of code points
 * 0-255 and send() takes such a Str (or a List of byte values), exactly like the AVM.
 * ========================================================================== */
#ifndef AE_NO_THREADS
#  ifdef _WIN32
#    include <winsock2.h>
#    include <ws2tcpip.h>
typedef SOCKET ae_sock_t;
#    define AE_BAD_SOCK INVALID_SOCKET
#    define ae_sock_close closesocket
#    define ae_sock_errno() WSAGetLastError()
#    define AE_EWOULDBLOCK WSAEWOULDBLOCK
#    define AE_EINPROGRESS WSAEWOULDBLOCK
#    define ae_poll WSAPoll
typedef WSAPOLLFD ae_pollfd;
#  else
#    include <sys/socket.h>
#    include <netinet/in.h>
#    include <netinet/tcp.h>
#    include <arpa/inet.h>
#    include <netdb.h>
#    include <fcntl.h>
#    include <poll.h>
#    include <signal.h>
typedef int ae_sock_t;
#    define AE_BAD_SOCK (-1)
#    define ae_sock_close close
#    define ae_sock_errno() errno
#    define AE_EWOULDBLOCK EAGAIN
#    define AE_EINPROGRESS EINPROGRESS
#    define ae_poll poll
typedef struct pollfd ae_pollfd;
#  endif

/* `tls`: the connection's SSL*, or a tls_listen listener's SSL_CTX* (aether_tls.h); NULL for plain TCP */
typedef struct { ae_obj h; ae_sock_t fd; int listener; int64_t port; char peer[96]; int closed; void* tls; } ae_sockobj;
static inline ae_sockobj* AS_SOCK(ae_val v) { return (ae_sockobj*)v.u.o; }
static int ae_tls_accept(ae_sockobj* listener, ae_sockobj* conn);
static int64_t ae_tls_recv(ae_sockobj* s, char* buf, int64_t max);
static int ae_tls_send(ae_sockobj* s, const unsigned char* p, int64_t n);
static void ae_tls_free(ae_sockobj* s);
static void ae_tls_setup(void);

static void ae_net_init(void) {
    static volatile long done = 0;
    if (__atomic_exchange_n(&done, 1, __ATOMIC_ACQ_REL)) return;
#  ifdef _WIN32
    WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
#  else
    signal(SIGPIPE, SIG_IGN);                 /* a closed peer is a send error, not a dead process */
#  endif
}
static void ae_sock_nonblock(ae_sock_t s) {
#  ifdef _WIN32
    u_long one = 1; ioctlsocket(s, FIONBIO, &one);
#  else
    fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK);
#  endif
}
static int ae_sock_would_block(int e) {
#  ifdef _WIN32
    return e == WSAEWOULDBLOCK || e == WSAEINPROGRESS || e == WSAEALREADY;
#  else
    return e == EAGAIN || e == EWOULDBLOCK || e == EINPROGRESS || e == EALREADY;
#  endif
}
static const char* ae_net_reason(int e, char* buf, size_t cap) {
#  ifdef _WIN32
    switch (e) {
    case WSAECONNREFUSED: return "connection refused"; case WSAETIMEDOUT: return "timed out";
    case WSAEHOSTUNREACH: return "host unreachable"; case WSAENETUNREACH: return "network unreachable";
    case WSAECONNRESET: return "connection reset"; case WSAEADDRINUSE: return "address in use";
    case WSAEACCES: return "permission denied"; case WSAEADDRNOTAVAIL: return "address not available";
    }
#  else
    switch (e) {
    case ECONNREFUSED: return "connection refused"; case ETIMEDOUT: return "timed out";
    case EHOSTUNREACH: return "host unreachable"; case ENETUNREACH: return "network unreachable";
    case ECONNRESET: return "connection reset"; case EADDRINUSE: return "address in use";
    case EACCES: return "permission denied"; case EADDRNOTAVAIL: return "address not available";
    }
#  endif
    snprintf(buf, cap, "socket error %d", e);
    return buf;
}

/* ------------------------------------------------------------------ the netpoller */
typedef struct ae_npwait { ae_sock_t fd; short events; ae_fiber* f; struct ae_npwait* next; } ae_npwait;
static ae_mutex ae_np_lock;
static ae_npwait* ae_np_waiting = NULL;
static int ae_np_started = 0;
static ae_sock_t ae_np_wake_r = AE_BAD_SOCK, ae_np_wake_w = AE_BAD_SOCK;
static void ae_np_setup(void) { ae_mutex_init(&ae_np_lock); ae_tls_setup(); }   /* at program start */
static void ae_np_kick(void) {
    char b = 1;
#  ifdef _WIN32
    send(ae_np_wake_w, &b, 1, 0);
#  else
    ssize_t w = write(ae_np_wake_w, &b, 1); (void)w;
#  endif
}
static void ae_np_thread(void* arg) {
    (void)arg;
    ae_pollfd* fds = NULL; ae_npwait** who = NULL; int cap = 0;
    for (;;) {
        ae_lock(&ae_np_lock);
        int n = 1;
        for (ae_npwait* w = ae_np_waiting; w; w = w->next) n++;
        if (n > cap) { cap = n * 2; fds = (ae_pollfd*)realloc(fds, sizeof(ae_pollfd) * cap); who = (ae_npwait**)realloc(who, sizeof(ae_npwait*) * cap); }
        fds[0].fd = ae_np_wake_r; fds[0].events = POLLIN; fds[0].revents = 0;
        int k = 1;
        for (ae_npwait* w = ae_np_waiting; w; w = w->next) { fds[k].fd = w->fd; fds[k].events = w->events; fds[k].revents = 0; who[k] = w; k++; }
        ae_unlock(&ae_np_lock);
        int r = ae_poll(fds, (unsigned)n, 1000);
        if (r < 0) continue;
        if (fds[0].revents) {
            char drain[64];
#  ifdef _WIN32
            recv(ae_np_wake_r, drain, sizeof drain, 0);
#  else
            ssize_t g = read(ae_np_wake_r, drain, sizeof drain); (void)g;
#  endif
        }
        ae_lock(&ae_np_lock);
        for (int i = 1; i < n; i++) {
            if (!fds[i].revents) continue;
            ae_npwait** pp = &ae_np_waiting;           /* still waiting? (the list may have changed) */
            while (*pp && *pp != who[i]) pp = &(*pp)->next;
            if (!*pp) continue;
            ae_npwait* w = *pp; *pp = w->next;
            ae_fiber* f = w->f; free(w);
            ae_wake(f);
        }
        ae_unlock(&ae_np_lock);
    }
}
static void ae_np_start(void) {
    ae_lock(&ae_np_lock);
    if (!ae_np_started) {
        ae_np_started = 1;
#  ifdef _WIN32
        /* a loopback UDP socket that sends itself a byte to interrupt WSAPoll */
        ae_sock_t s = socket(AF_INET, SOCK_DGRAM, 0);
        struct sockaddr_in a; memset(&a, 0, sizeof a); a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        bind(s, (struct sockaddr*)&a, sizeof a);
        int al = sizeof a; getsockname(s, (struct sockaddr*)&a, &al);
        connect(s, (struct sockaddr*)&a, sizeof a);
        ae_sock_nonblock(s);
        ae_np_wake_r = ae_np_wake_w = s;
#  else
        int p[2];
        if (pipe(p) == 0) { ae_np_wake_r = p[0]; ae_np_wake_w = p[1]; fcntl(p[0], F_SETFL, O_NONBLOCK); fcntl(p[1], F_SETFL, O_NONBLOCK); }
#  endif
        ae_thread_spawn(ae_np_thread, NULL);
    }
    ae_unlock(&ae_np_lock);
}
/* wait until `fd` is ready for `events`: a fiber parks on the netpoller, other code waits in poll() */
static void ae_sock_wait(ae_sock_t fd, short events) {
    ae_out_flush();
#  if !defined(AE_NO_FIBERS)
    ae_fiber* f = ae_current_fiber();
    if (f) {
        if (!ae_np_started) ae_np_start();
        ae_npwait* w = (ae_npwait*)malloc(sizeof *w);
        w->fd = fd; w->events = events; w->f = f;
        ae_lock(&ae_np_lock);
        w->next = ae_np_waiting; ae_np_waiting = w;
        ae_np_kick();
        ae_park(&ae_np_lock);                         /* released once this fiber is saved */
        return;
    }
#  endif
    ae_pollfd p; p.fd = fd; p.events = events; p.revents = 0;
    while (ae_poll(&p, 1, -1) < 0) {}
}

/* ------------------------------------------------------------------ operations */
static ae_val ae_sock_val(ae_sock_t fd, int listener, int64_t port, const char* peer) {
    ae_sockobj* s = (ae_sockobj*)ae_new_obj(sizeof *s, AE_SOCK);
    s->fd = fd; s->listener = listener; s->port = port; s->closed = 0; s->tls = NULL;
    snprintf(s->peer, sizeof s->peer, "%s", peer ? peer : "");
    return ae_obj_val(s, AE_SOCK);
}
static void ae_sock_free(ae_obj* o) {
    ae_sockobj* s = (ae_sockobj*)o;
    ae_tls_free(s);
    if (!s->closed && s->fd != AE_BAD_SOCK) ae_sock_close(s->fd);
}
static ae_val ae_tcp_listen(int64_t port, ae_val host) {
    ae_net_init();
    const char* h = host.tag == AE_STR ? ae_sdata(host) : "127.0.0.1";
    ae_sock_t s = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
    struct sockaddr_in a; memset(&a, 0, sizeof a);
    a.sin_family = AF_INET; a.sin_port = htons((unsigned short)port);
    if (inet_pton(AF_INET, h, &a.sin_addr) != 1) {
        struct addrinfo hints, *res = NULL; memset(&hints, 0, sizeof hints); hints.ai_family = AF_INET;
        if (getaddrinfo(h, NULL, &hints, &res) != 0 || !res) { ae_sock_close(s); char m[300]; snprintf(m, sizeof m, "tcp_listen: unknown host %s", h); ae_panic(ae_strn(m, strlen(m))); }
        a.sin_addr = ((struct sockaddr_in*)res->ai_addr)->sin_addr; freeaddrinfo(res);
    }
    if (bind(s, (struct sockaddr*)&a, sizeof a) != 0 || listen(s, 128) != 0) {
        int e = ae_sock_errno(); char rb[40], m[300];
        ae_sock_close(s);
        snprintf(m, sizeof m, "tcp_listen: cannot listen on %s:%lld (%s)", h, (long long)port, ae_net_reason(e, rb, sizeof rb));
        ae_panic(ae_strn(m, strlen(m)));
    }
    ae_sock_nonblock(s);
    socklen_t al = sizeof a; getsockname(s, (struct sockaddr*)&a, &al);
    return ae_sock_val(s, 1, ntohs(a.sin_port), NULL);
}
static ae_val ae_tcp_connect(ae_val host, int64_t port) {
    ae_net_init();
    const char* h = ae_sdata(host);
    char m[400], rb[40];
    struct addrinfo hints, *res = NULL; memset(&hints, 0, sizeof hints); hints.ai_family = AF_INET; hints.ai_socktype = SOCK_STREAM;
    char ps[16]; snprintf(ps, sizeof ps, "%lld", (long long)port);
    if (getaddrinfo(h, ps, &hints, &res) != 0 || !res) {
        snprintf(m, sizeof m, "connect to %s:%lld failed (unknown host)", h, (long long)port);
        return ae_result(false, ae_error(ae_strv(m)));
    }
    ae_sock_t s = socket(AF_INET, SOCK_STREAM, 0);
    ae_sock_nonblock(s);
    int rc = connect(s, res->ai_addr, (int)res->ai_addrlen);
    freeaddrinfo(res);
    int e = rc == 0 ? 0 : ae_sock_errno();
    if (rc != 0 && ae_sock_would_block(e)) {
        ae_sock_wait(s, POLLOUT);
        int err = 0; socklen_t el = sizeof err;
        getsockopt(s, SOL_SOCKET, SO_ERROR, (char*)&err, &el);
        e = err;
    }
    if (e) {
        ae_sock_close(s);
        snprintf(m, sizeof m, "connect to %s:%lld failed (%s)", h, (long long)port, ae_net_reason(e, rb, sizeof rb));
        return ae_result(false, ae_error(ae_strv(m)));
    }
    int one = 1; setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof one);
    char peer[96]; snprintf(peer, sizeof peer, "%s:%lld", h, (long long)port);
    return ae_result(true, ae_sock_val(s, 0, 0, peer));
}
static ae_val ae_sock_accept(ae_val l) {
    ae_sockobj* L = AS_SOCK(l);
    for (;;) {
        struct sockaddr_in a; socklen_t al = sizeof a;
        ae_sock_t c = accept(L->fd, (struct sockaddr*)&a, &al);
        if (c != AE_BAD_SOCK) {
            ae_sock_nonblock(c);
            char ip[64], peer[96]; inet_ntop(AF_INET, &a.sin_addr, ip, sizeof ip);
            snprintf(peer, sizeof peer, "%s:%d", ip, (int)ntohs(a.sin_port));
            ae_val conn = ae_sock_val(c, 0, 0, peer);
            if (L->tls && !ae_tls_accept(L, AS_SOCK(conn))) { ae_drop(conn); continue; }  /* failed handshake: next client */
            return conn;
        }
        int e = ae_sock_errno();
        if (!ae_sock_would_block(e)) { char rb[40], m[200]; snprintf(m, sizeof m, "accept failed (%s)", ae_net_reason(e, rb, sizeof rb)); ae_panic(ae_strn(m, strlen(m))); }
        ae_sock_wait(L->fd, POLLIN);
    }
}
static ae_val ae_sock_recv(ae_val c, int64_t max) {             /* "" at end of stream (or on a reset) */
    ae_sockobj* C = AS_SOCK(c);
    if (max <= 0) max = 65536;
    char* buf = (char*)malloc((size_t)max);
    for (;;) {
        int n = C->tls ? (int)ae_tls_recv(C, buf, max) : (int)recv(C->fd, buf, (int)max, 0);
        if (C->tls && n < 0) n = 0;                              /* end of a TLS stream */
        if (n >= 0) {
            ae_buf b = {0};                                      /* bytes as code points 0-255 (latin-1) */
            for (int i = 0; i < n; i++) {
                unsigned char x = (unsigned char)buf[i];
                if (x < 0x80) ae_buf_put(&b, (const char*)&x, 1);
                else { char t[2] = {(char)(0xC0 | (x >> 6)), (char)(0x80 | (x & 0x3F))}; ae_buf_put(&b, t, 2); }
            }
            free(buf);
            if (!b.p) ae_buf_put(&b, "", 0);
            return ae_buf_take(&b);
        }
        int e = ae_sock_errno();
        if (!ae_sock_would_block(e)) { free(buf); return ae_strv(""); }
        ae_sock_wait(C->fd, POLLIN);
    }
}
static int64_t ae_sock_send(ae_val c, ae_val data) {
    ae_sockobj* C = AS_SOCK(c);
    unsigned char* raw; int64_t n = 0;
    if (data.tag == AE_STR) {
        ae_strobj* s = AS_STR(data);
        raw = (unsigned char*)malloc((size_t)(s->len ? s->len : 1));
        for (int64_t i = 0; i < s->len; ) {
            unsigned char x = (unsigned char)s->data[i];
            uint32_t cp; int l = ae_cp_len(x);
            if (l == 1) cp = x;
            else if (l == 2) cp = ((x & 0x1Fu) << 6) | ((unsigned char)s->data[i + 1] & 0x3Fu);
            else cp = 0x100;
            if (cp > 0xFF) {
                free(raw);
                ae_panic("send: the text has characters above U+00FF; send text.bytes() (UTF-8) instead");
            }
            raw[n++] = (unsigned char)cp; i += l;
        }
    } else {
        ae_listobj* l = ae_list_of(data);
        raw = (unsigned char*)malloc((size_t)(l->len ? l->len : 1));
        for (int64_t i = 0; i < l->len; i++) raw[n++] = (unsigned char)(ae_as_int(l->items[i]) & 0xFF);
    }
    int64_t off = C->tls ? (ae_tls_send(C, raw, n), n) : 0;
    while (off < n) {
        int w = (int)send(C->fd, (const char*)raw + off, (int)(n - off > 1 << 20 ? 1 << 20 : n - off), 0);
        if (w > 0) { off += w; continue; }
        int e = ae_sock_errno();
        if (!ae_sock_would_block(e)) break;                     /* the peer went away: like the AVM, stop quietly */
        ae_sock_wait(C->fd, POLLOUT);
    }
    free(raw);
    return n;
}
static void ae_sock_close_v(ae_val c) {
    ae_sockobj* C = AS_SOCK(c);
    if (C->closed) return;
    C->closed = 1;
    if (!C->listener) ae_tls_free(C);                          /* sends close_notify */
    if (!C->listener) {
#  ifdef _WIN32
        shutdown(C->fd, SD_SEND);
#  else
        shutdown(C->fd, SHUT_WR);
#  endif
    }
    ae_sock_close(C->fd);
}
static int ae_sock_member(ae_val v, const char* name, ae_val* out) {
    ae_sockobj* s = AS_SOCK(v);
    if (s->listener && !strcmp(name, "port")) { *out = ae_int(s->port); return 1; }
    if (!s->listener && !strcmp(name, "peer")) { *out = ae_strv(s->peer); return 1; }
    return 0;
}
static ae_val ae_sock_method(ae_val v, const char* name, int argc, ae_val* argv, int* handled) {
    ae_sockobj* s = AS_SOCK(v);
    *handled = 1;
    if (s->listener) {
        if (!strcmp(name, "accept")) return ae_sock_accept(v);
        if (!strcmp(name, "close")) { ae_sock_close_v(v); return AE_NULLV; }
    } else {
        if (!strcmp(name, "recv")) return ae_sock_recv(v, argc ? ae_as_int(argv[0]) : 65536);
        if (!strcmp(name, "send")) return ae_int(ae_sock_send(v, argc ? argv[0] : ae_strv("")));
        if (!strcmp(name, "close")) { ae_sock_close_v(v); return AE_NULLV; }
    }
    *handled = 0;
    return AE_NULLV;
}
static const char* ae_sock_type_name(ae_val v) { return AS_SOCK(v)->listener ? "Listener" : "Conn"; }
static void ae_sock_repr_into(ae_buf* b, ae_val v) {
    ae_sockobj* s = AS_SOCK(v); char t[160];
    if (s->listener) snprintf(t, sizeof t, "<listener :%lld>", (long long)s->port); else snprintf(t, sizeof t, "<conn %s>", s->peer);
    ae_buf_puts(b, t);
}
#else
static void ae_np_setup(void) {}
static void ae_sock_free(ae_obj* o) { (void)o; }
static int ae_sock_member(ae_val v, const char* name, ae_val* out) { (void)v; (void)name; (void)out; return 0; }
static ae_val ae_sock_method(ae_val v, const char* n, int c, ae_val* a, int* h) { (void)v; (void)n; (void)c; (void)a; *h = 0; return AE_NULLV; }
static void ae_sock_repr_into(ae_buf* b, ae_val v) { (void)v; ae_buf_puts(b, "<socket>"); }
static const char* ae_sock_type_name(ae_val v) { (void)v; return "Socket"; }
#endif

/* ==========================================================================
 * Aether native runtime: TLS for std.net / std.http (tls_connect, tls_listen) -- the AVM's semantics
 * (aether/net.py, Python's ssl module).
 *
 * OpenSSL (1.1 or 3) is loaded when a program first uses TLS, so programs that do not use it have no
 * dependency on it. Sockets stay non-blocking: a handshake, read or write that wants the network parks the
 * fiber on the netpoller (ae_sock_wait), exactly like plain TCP. Clients verify the certificate chain and
 * the host name; trust comes from the system's store (on Windows the "ROOT" certificate store), or only
 * from `ca_file` when one is given. Error messages are the AVM's.
 *
 * Shared libraries are found through, in order: an explicit path in an environment variable
 * (AETHER_SSL_LIB / AETHER_CRYPTO_LIB, AETHER_SQLITE_LIB), the directories in AETHER_LIB_PATH (`ae run`
 * adds Python's own DLL directory on Windows, which ships OpenSSL and SQLite), and the system's search.
 * ========================================================================== */
#ifndef AE_NO_THREADS
#  ifdef _WIN32
#    define AE_LIB_OPEN(p) ((void*)LoadLibraryExA(p, NULL, strchr(p, '\\') || strchr(p, '/') ? 0x00000008 /* LOAD_WITH_ALTERED_SEARCH_PATH */ : 0))
#    define AE_LIB_SYM(h, s) ((void*)GetProcAddress((HMODULE)(h), s))
#    define AE_PATH_SEP ';'
#  else
#    include <dlfcn.h>
#    define AE_LIB_OPEN(p) dlopen(p, RTLD_NOW | RTLD_GLOBAL)
#    define AE_LIB_SYM(h, s) dlsym(h, s)
#    define AE_PATH_SEP ':'
#  endif

/* open the first of `names` found (see above); NULL if none */
static void* ae_lib_load(const char* env, const char* const* names) {
    const char* e = env ? getenv(env) : NULL;
    if (e && *e) { void* h = AE_LIB_OPEN(e); if (h) return h; }
    const char* dirs = getenv("AETHER_LIB_PATH");
    char path[1024];
    for (int i = 0; names[i]; i++) {
        for (const char* d = dirs; d && *d; ) {
            const char* end = strchr(d, AE_PATH_SEP); size_t n = end ? (size_t)(end - d) : strlen(d);
            if (n && n + strlen(names[i]) + 2 < sizeof path) {
                memcpy(path, d, n); path[n] = '/'; strcpy(path + n + 1, names[i]);
                void* h = AE_LIB_OPEN(path); if (h) return h;
            }
            d = end ? end + 1 : NULL;
        }
    }
    for (int i = 0; names[i]; i++) { void* h = AE_LIB_OPEN(names[i]); if (h) return h; }
    return NULL;
}

/* ------------------------------------------------------------------ OpenSSL, loaded on first use */
typedef struct {
    int state;                  /* 0 not tried, 1 loaded, -1 unavailable */
    void* (*TLS_client_method)(void); void* (*TLS_server_method)(void);
    void* (*SSL_CTX_new)(const void*); void (*SSL_CTX_free)(void*);
    int (*SSL_CTX_set_default_verify_paths)(void*);
    int (*SSL_CTX_load_verify_locations)(void*, const char*, const char*);
    void (*SSL_CTX_set_verify)(void*, int, void*);
    int (*SSL_CTX_use_certificate_chain_file)(void*, const char*);
    int (*SSL_CTX_use_PrivateKey_file)(void*, const char*, int);
    void* (*SSL_CTX_get_cert_store)(const void*);
    void* (*SSL_new)(void*); void (*SSL_free)(void*);
    int (*SSL_set_fd)(void*, int);
    long (*SSL_ctrl)(void*, int, long, void*);
    int (*SSL_set1_host)(void*, const char*);
    void* (*SSL_get0_param)(void*);
    int (*SSL_connect)(void*); int (*SSL_accept)(void*);
    int (*SSL_read)(void*, void*, int); int (*SSL_write)(void*, const void*, int);
    int (*SSL_get_error)(const void*, int); int (*SSL_shutdown)(void*);
    long (*SSL_get_verify_result)(const void*);
    const char* (*X509_verify_cert_error_string)(long);
    void* (*d2i_X509)(void**, const unsigned char**, long);
    int (*X509_STORE_add_cert)(void*, void*); void (*X509_free)(void*);
    int (*X509_VERIFY_PARAM_set1_ip_asc)(void*, const char*);
    void (*ERR_clear_error)(void);
} ae_ssl_api;
static ae_ssl_api ae_ssl;
static ae_mutex ae_ssl_lock;
static void* ae_tls_default = NULL;                     /* the client context with the system's trust store */
static void ae_db_setup(void);
static void ae_tls_setup(void) { ae_mutex_init(&ae_ssl_lock); ae_db_setup(); }  /* at program start (ae_np_setup) */

static const char* const ae_ssl_names[] = {
#  if defined(_WIN32)
    "libssl-3-x64.dll", "libssl-3.dll", "libssl-1_1-x64.dll",
#  elif defined(__APPLE__)
    "libssl.3.dylib", "/opt/homebrew/opt/openssl@3/lib/libssl.3.dylib", "/usr/local/opt/openssl@3/lib/libssl.3.dylib",
#  else
    "libssl.so.3", "libssl.so.1.1", "libssl.so",
#  endif
    NULL};
static const char* const ae_crypto_names[] = {
#  if defined(_WIN32)
    "libcrypto-3-x64.dll", "libcrypto-3.dll", "libcrypto-1_1-x64.dll",
#  elif defined(__APPLE__)
    "libcrypto.3.dylib", "/opt/homebrew/opt/openssl@3/lib/libcrypto.3.dylib", "/usr/local/opt/openssl@3/lib/libcrypto.3.dylib",
#  else
    "libcrypto.so.3", "libcrypto.so.1.1", "libcrypto.so",
#  endif
    NULL};

#  if defined(_WIN32)
#    include <wincrypt.h>
/* OpenSSL on Windows has no system trust store of its own: copy the "ROOT" store's certificates in */
static void ae_tls_windows_roots(void* ctx) {
    HMODULE c32 = LoadLibraryA("crypt32.dll");
    if (!c32) return;
    HCERTSTORE (WINAPI *open_)(HCRYPTPROV_LEGACY, LPCSTR) = (HCERTSTORE (WINAPI *)(HCRYPTPROV_LEGACY, LPCSTR))GetProcAddress(c32, "CertOpenSystemStoreA");
    PCCERT_CONTEXT (WINAPI *next_)(HCERTSTORE, PCCERT_CONTEXT) = (PCCERT_CONTEXT (WINAPI *)(HCERTSTORE, PCCERT_CONTEXT))GetProcAddress(c32, "CertEnumCertificatesInStore");
    BOOL (WINAPI *close_)(HCERTSTORE, DWORD) = (BOOL (WINAPI *)(HCERTSTORE, DWORD))GetProcAddress(c32, "CertCloseStore");
    if (!open_ || !next_ || !close_) return;
    HCERTSTORE st = open_(0, "ROOT");
    if (!st) return;
    void* store = ae_ssl.SSL_CTX_get_cert_store(ctx);
    for (PCCERT_CONTEXT c = next_(st, NULL); c; c = next_(st, c)) {
        const unsigned char* p = c->pbCertEncoded;
        void* x = ae_ssl.d2i_X509(NULL, &p, (long)c->cbCertEncoded);
        if (x) { ae_ssl.X509_STORE_add_cert(store, x); ae_ssl.X509_free(x); }
    }
    close_(st, 0);
}
#  endif

static int ae_ssl_load(void) {
    if (ae_ssl.state) return ae_ssl.state > 0;
    ae_lock(&ae_ssl_lock);
    if (!ae_ssl.state) {
        void* crypto = ae_lib_load("AETHER_CRYPTO_LIB", ae_crypto_names);   /* first, so libssl finds it */
        void* lib = ae_lib_load("AETHER_SSL_LIB", ae_ssl_names);
        int ok = lib != NULL && crypto != NULL;
#  define AE_SSL_SYM(h, n) if (ok) { *(void**)&ae_ssl.n = AE_LIB_SYM(h, #n); ok = ae_ssl.n != NULL; }
        AE_SSL_SYM(lib, TLS_client_method) AE_SSL_SYM(lib, TLS_server_method) AE_SSL_SYM(lib, SSL_CTX_new)
        AE_SSL_SYM(lib, SSL_CTX_free) AE_SSL_SYM(lib, SSL_CTX_set_default_verify_paths)
        AE_SSL_SYM(lib, SSL_CTX_load_verify_locations) AE_SSL_SYM(lib, SSL_CTX_set_verify)
        AE_SSL_SYM(lib, SSL_CTX_use_certificate_chain_file) AE_SSL_SYM(lib, SSL_CTX_use_PrivateKey_file)
        AE_SSL_SYM(lib, SSL_CTX_get_cert_store) AE_SSL_SYM(lib, SSL_new) AE_SSL_SYM(lib, SSL_free)
        AE_SSL_SYM(lib, SSL_set_fd) AE_SSL_SYM(lib, SSL_ctrl) AE_SSL_SYM(lib, SSL_set1_host)
        AE_SSL_SYM(lib, SSL_get0_param) AE_SSL_SYM(lib, SSL_connect) AE_SSL_SYM(lib, SSL_accept)
        AE_SSL_SYM(lib, SSL_read) AE_SSL_SYM(lib, SSL_write) AE_SSL_SYM(lib, SSL_get_error)
        AE_SSL_SYM(lib, SSL_shutdown) AE_SSL_SYM(lib, SSL_get_verify_result)
        AE_SSL_SYM(crypto, X509_verify_cert_error_string) AE_SSL_SYM(crypto, d2i_X509)
        AE_SSL_SYM(crypto, X509_STORE_add_cert) AE_SSL_SYM(crypto, X509_free)
        AE_SSL_SYM(crypto, X509_VERIFY_PARAM_set1_ip_asc) AE_SSL_SYM(crypto, ERR_clear_error)
#  undef AE_SSL_SYM
        ae_ssl.state = ok ? 1 : -1;
    }
    ae_unlock(&ae_ssl_lock);
    return ae_ssl.state > 0;
}
#  define AE_TLS_MISSING "the TLS library (OpenSSL) was not found; set AETHER_SSL_LIB and AETHER_CRYPTO_LIB"

/* a client context: the system's trust store (shared), or just `ca_file` (owned by the caller) */
static void* ae_tls_client_ctx(const char* ca_file) {
    if (!ca_file || !*ca_file) {
        ae_lock(&ae_ssl_lock);
        if (!ae_tls_default) {
            void* c = ae_ssl.SSL_CTX_new(ae_ssl.TLS_client_method());
            if (c) {
                ae_ssl.SSL_CTX_set_verify(c, 1 /* SSL_VERIFY_PEER */, NULL);
                ae_ssl.SSL_CTX_set_default_verify_paths(c);       /* also honours SSL_CERT_FILE / SSL_CERT_DIR */
#  if defined(_WIN32)
                ae_tls_windows_roots(c);
#  endif
            }
            ae_tls_default = c;
        }
        ae_unlock(&ae_ssl_lock);
        return ae_tls_default;
    }
    void* c = ae_ssl.SSL_CTX_new(ae_ssl.TLS_client_method());
    if (!c) return NULL;
    ae_ssl.SSL_CTX_set_verify(c, 1, NULL);
    if (ae_ssl.SSL_CTX_load_verify_locations(c, ca_file, NULL) != 1) { ae_ssl.SSL_CTX_free(c); return NULL; }
    return c;
}

static int ae_is_ip_literal(const char* h) {
    unsigned char buf[16];
    return inet_pton(AF_INET, h, buf) == 1 || inet_pton(AF_INET6, h, buf) == 1;
}

/* run SSL_connect / SSL_accept to completion on a non-blocking socket: 1 done, 0 failed */
static int ae_tls_handshake(void* ssl, ae_sock_t fd, int server) {
    for (;;) {
        ae_ssl.ERR_clear_error();
        int r = server ? ae_ssl.SSL_accept(ssl) : ae_ssl.SSL_connect(ssl);
        if (r == 1) return 1;
        int e = ae_ssl.SSL_get_error(ssl, r);
        if (e == 2 /* WANT_READ */) ae_sock_wait(fd, POLLIN);
        else if (e == 3 /* WANT_WRITE */) ae_sock_wait(fd, POLLOUT);
        else return 0;
    }
}

static ae_val ae_tls_connect(ae_val host, int64_t port, ae_val ca) {
    const char* h = ae_sdata(host);
    char m[600];
    if (!ae_ssl_load()) {
        snprintf(m, sizeof m, "TLS handshake with %s:%lld failed (%s)", h, (long long)port, AE_TLS_MISSING);
        return ae_result(false, ae_error(ae_strv(m)));
    }
    const char* ca_file = ca.tag == AE_STR ? ae_sdata(ca) : "";
    void* ctx = ae_tls_client_ctx(ca_file);
    if (!ctx) {
        snprintf(m, sizeof m, "TLS handshake with %s:%lld failed (cannot load CA file %s)", h, (long long)port, ca_file);
        return ae_result(false, ae_error(ae_strv(m)));
    }
    ae_val r = ae_tcp_connect(host, port);
    if (!AS_RESULT(r)->ok) { if (*ca_file) ae_ssl.SSL_CTX_free(ctx); return r; }
    ae_val conn = ae_dup(AS_RESULT(r)->v);
    ae_drop(r);
    ae_sockobj* s = AS_SOCK(conn);
    void* ssl = ae_ssl.SSL_new(ctx);
    if (*ca_file) ae_ssl.SSL_CTX_free(ctx);                /* the connection keeps its own reference */
    ae_ssl.SSL_set_fd(ssl, (int)s->fd);
    if (ae_is_ip_literal(h)) ae_ssl.X509_VERIFY_PARAM_set1_ip_asc(ae_ssl.SSL_get0_param(ssl), h);
    else {
        ae_ssl.SSL_ctrl(ssl, 55 /* SSL_CTRL_SET_TLSEXT_HOSTNAME */, 0 /* host_name */, (void*)h);
        ae_ssl.SSL_set1_host(ssl, h);
    }
    if (!ae_tls_handshake(ssl, s->fd, 0)) {
        long v = ae_ssl.SSL_get_verify_result(ssl);
        if (v != 0)
            snprintf(m, sizeof m, "TLS handshake with %s:%lld failed (certificate verify failed: %s)", h, (long long)port,
                     ae_ssl.X509_verify_cert_error_string(v));
        else snprintf(m, sizeof m, "TLS handshake with %s:%lld failed (handshake failed)", h, (long long)port);
        ae_ssl.SSL_free(ssl);
        ae_drop(conn);
        return ae_result(false, ae_error(ae_strv(m)));
    }
    s->tls = ssl;
    return ae_result(true, conn);
}

static ae_val ae_tls_listen(int64_t port, ae_val cert, ae_val key, ae_val host) {
    if (!ae_ssl_load()) { char m[300]; snprintf(m, sizeof m, "tls_listen: %s", AE_TLS_MISSING); ae_panic(ae_strn(m, strlen(m))); }
    void* ctx = ae_ssl.SSL_CTX_new(ae_ssl.TLS_server_method());
    if (!ctx || ae_ssl.SSL_CTX_use_certificate_chain_file(ctx, ae_sdata(cert)) != 1 ||
        ae_ssl.SSL_CTX_use_PrivateKey_file(ctx, ae_sdata(key), 1 /* PEM */) != 1) {
        if (ctx) ae_ssl.SSL_CTX_free(ctx);
        char m[600]; snprintf(m, sizeof m, "tls_listen: cannot load certificate %s with key %s", ae_sdata(cert), ae_sdata(key));
        ae_panic(ae_strn(m, strlen(m)));
    }
    ae_val l = ae_tcp_listen(port, host);
    AS_SOCK(l)->tls = ctx;
    return l;
}

/* hooks used by aether_net.h */
static int ae_tls_accept(ae_sockobj* listener, ae_sockobj* conn) {
    void* ssl = ae_ssl.SSL_new(listener->tls);
    ae_ssl.SSL_set_fd(ssl, (int)conn->fd);
    if (!ae_tls_handshake(ssl, conn->fd, 1)) { ae_ssl.SSL_free(ssl); return 0; }
    conn->tls = ssl;
    return 1;
}
static int64_t ae_tls_recv(ae_sockobj* s, char* buf, int64_t max) {      /* -1: end of stream */
    for (;;) {
        ae_ssl.ERR_clear_error();
        int n = ae_ssl.SSL_read(s->tls, buf, (int)max);
        if (n > 0) return n;
        int e = ae_ssl.SSL_get_error(s->tls, n);
        if (e == 2) ae_sock_wait(s->fd, POLLIN);
        else if (e == 3) ae_sock_wait(s->fd, POLLOUT);
        else return -1;                                    /* close_notify, a reset or a protocol error */
    }
}
static int ae_tls_send(ae_sockobj* s, const unsigned char* p, int64_t n) {  /* 0: the peer went away */
    int64_t off = 0;
    while (off < n) {
        int chunk = (int)(n - off > 1 << 20 ? 1 << 20 : n - off);
        ae_ssl.ERR_clear_error();
        int w = ae_ssl.SSL_write(s->tls, p + off, chunk);
        if (w > 0) { off += w; continue; }
        int e = ae_ssl.SSL_get_error(s->tls, w);
        if (e == 2) ae_sock_wait(s->fd, POLLIN);
        else if (e == 3) ae_sock_wait(s->fd, POLLOUT);
        else return 0;
    }
    return 1;
}
static void ae_tls_free(ae_sockobj* s) {
    if (!s->tls) return;
    if (s->listener) ae_ssl.SSL_CTX_free(s->tls);
    else { ae_ssl.SSL_shutdown(s->tls); ae_ssl.SSL_free(s->tls); }
    s->tls = NULL;
}
#endif

/* ==========================================================================
 * Aether native runtime: SQLite for std.sqlite -- the AVM runs the same algorithm on the same C library
 * through ctypes (aether/sqlite_prims.py), so results and error messages are identical.
 *
 * The library is loaded on first use (AETHER_SQLITE_LIB, AETHER_LIB_PATH, then the system: Python's
 * sqlite3.dll on Windows, libsqlite3 elsewhere). A database is an Int handle. __db_run executes every
 * statement in the SQL text, binding the parameters in order, and returns (changes, columns, rows) of the
 * last statement that produced a result (or of the last statement). Values: INTEGER -> Int, REAL -> Float,
 * TEXT -> Str, BLOB -> List[Int], NULL -> null; parameters may be Int, Float, Str, Bool, null or a List of
 * byte values.
 * ========================================================================== */
#ifndef AE_NO_THREADS
typedef struct {
    int state;
    int (*open_v2)(const char*, void**, int, const char*);
    int (*close_v2)(void*);
    const char* (*errmsg)(void*);
    int (*busy_timeout)(void*, int);
    int (*prepare_v2)(void*, const char*, int, void**, const char**);
    int (*bind_parameter_count)(void*);
    int (*bind_int64)(void*, int, long long);
    int (*bind_double)(void*, int, double);
    int (*bind_text)(void*, int, const char*, int, void*);
    int (*bind_blob)(void*, int, const void*, int, void*);
    int (*bind_null)(void*, int);
    int (*step)(void*);
    int (*column_count)(void*);
    const char* (*column_name)(void*, int);
    int (*column_type)(void*, int);
    long long (*column_int64)(void*, int);
    double (*column_double)(void*, int);
    const unsigned char* (*column_text)(void*, int);
    const void* (*column_blob)(void*, int);
    int (*column_bytes)(void*, int);
    int (*finalize)(void*);
    int (*changes)(void*);
    long long (*last_insert_rowid)(void*);
} ae_sqlite_api;
static ae_sqlite_api ae_sq;
static ae_mutex ae_sq_lock;
static void** ae_sq_dbs = NULL;                 /* handle - 1 -> sqlite3*, NULL once closed */
static int64_t ae_sq_n = 0, ae_sq_cap = 0;

static const char* const ae_sqlite_names[] = {
#  if defined(_WIN32)
    "sqlite3.dll", "winsqlite3.dll",
#  elif defined(__APPLE__)
    "libsqlite3.dylib", "/usr/lib/libsqlite3.dylib",
#  else
    "libsqlite3.so.0", "libsqlite3.so",
#  endif
    NULL};

static void ae_db_setup(void) { ae_mutex_init(&ae_sq_lock); }

static int ae_sq_load(void) {
    if (ae_sq.state) return ae_sq.state > 0;
    ae_lock(&ae_sq_lock);
    if (!ae_sq.state) {
        void* lib = ae_lib_load("AETHER_SQLITE_LIB", ae_sqlite_names);
        int ok = lib != NULL;
#  define AE_SQ_SYM(field, name) if (ok) { *(void**)&ae_sq.field = AE_LIB_SYM(lib, name); ok = ae_sq.field != NULL; }
        AE_SQ_SYM(open_v2, "sqlite3_open_v2") AE_SQ_SYM(close_v2, "sqlite3_close_v2") AE_SQ_SYM(errmsg, "sqlite3_errmsg")
        AE_SQ_SYM(busy_timeout, "sqlite3_busy_timeout") AE_SQ_SYM(prepare_v2, "sqlite3_prepare_v2")
        AE_SQ_SYM(bind_parameter_count, "sqlite3_bind_parameter_count") AE_SQ_SYM(bind_int64, "sqlite3_bind_int64")
        AE_SQ_SYM(bind_double, "sqlite3_bind_double") AE_SQ_SYM(bind_text, "sqlite3_bind_text")
        AE_SQ_SYM(bind_blob, "sqlite3_bind_blob") AE_SQ_SYM(bind_null, "sqlite3_bind_null") AE_SQ_SYM(step, "sqlite3_step")
        AE_SQ_SYM(column_count, "sqlite3_column_count") AE_SQ_SYM(column_name, "sqlite3_column_name")
        AE_SQ_SYM(column_type, "sqlite3_column_type") AE_SQ_SYM(column_int64, "sqlite3_column_int64")
        AE_SQ_SYM(column_double, "sqlite3_column_double") AE_SQ_SYM(column_text, "sqlite3_column_text")
        AE_SQ_SYM(column_blob, "sqlite3_column_blob") AE_SQ_SYM(column_bytes, "sqlite3_column_bytes")
        AE_SQ_SYM(finalize, "sqlite3_finalize") AE_SQ_SYM(changes, "sqlite3_changes")
        AE_SQ_SYM(last_insert_rowid, "sqlite3_last_insert_rowid")
#  undef AE_SQ_SYM
        int (*init)(void) = ok ? (int (*)(void))AE_LIB_SYM(lib, "sqlite3_initialize") : NULL;
        if (init) init();               /* required by builds with SQLITE_OMIT_AUTOINIT (Python's sqlite3.dll) */
        ae_sq.state = ok ? 1 : -1;
    }
    ae_unlock(&ae_sq_lock);
    return ae_sq.state > 0;
}
static ae_val ae_sq_err(const char* msg) {
    char m[600]; snprintf(m, sizeof m, "sqlite: %s", msg);
    return ae_result(false, ae_error(ae_strv(m)));
}
static void* ae_sq_db(int64_t h) {
    void* db = NULL;
    ae_lock(&ae_sq_lock);
    if (h >= 1 && h <= ae_sq_n) db = ae_sq_dbs[h - 1];
    ae_unlock(&ae_sq_lock);
    if (!db) ae_panic("sqlite: the database is closed");
    return db;
}

static ae_val ae_db_open(ae_val path) {
    if (!ae_sq_load()) return ae_sq_err("the SQLite library was not found; set AETHER_SQLITE_LIB");
    void* db = NULL;
    int rc = ae_sq.open_v2(ae_sdata(path), &db, 0x02 | 0x04 /* READWRITE | CREATE */, NULL);
    if (rc != 0) {
        ae_val e = ae_sq_err(db ? ae_sq.errmsg(db) : "out of memory");
        if (db) ae_sq.close_v2(db);
        return e;
    }
    ae_sq.busy_timeout(db, 5000);
    ae_lock(&ae_sq_lock);
    if (ae_sq_n == ae_sq_cap) { ae_sq_cap = ae_sq_cap ? ae_sq_cap * 2 : 8; ae_sq_dbs = (void**)realloc(ae_sq_dbs, sizeof(void*) * ae_sq_cap); }
    ae_sq_dbs[ae_sq_n++] = db;
    int64_t h = ae_sq_n;
    ae_unlock(&ae_sq_lock);
    return ae_result(true, ae_int(h));
}
static void ae_db_close(int64_t h) {
    void* db = NULL;
    ae_lock(&ae_sq_lock);
    if (h >= 1 && h <= ae_sq_n) { db = ae_sq_dbs[h - 1]; ae_sq_dbs[h - 1] = NULL; }
    ae_unlock(&ae_sq_lock);
    if (db) ae_sq.close_v2(db);
}
static int64_t ae_db_last_id(int64_t h) { return (int64_t)ae_sq.last_insert_rowid(ae_sq_db(h)); }

/* bind params[*next ...] to the statement's parameters; NULL on success, else an error message */
static const char* ae_sq_bind(void* st, ae_listobj* ps, int64_t* next, char* why, size_t wn) {
    int n = ae_sq.bind_parameter_count(st);
    for (int i = 1; i <= n; i++) {
        if (*next >= ps->len) { snprintf(why, wn, "the SQL has more parameters than the %lld given", (long long)ps->len); return why; }
        ae_val v = ps->items[(*next)++];
        switch (v.tag) {
        case AE_NULL: ae_sq.bind_null(st, i); break;
        case AE_BOOL: ae_sq.bind_int64(st, i, v.u.b ? 1 : 0); break;
        case AE_INT: ae_sq.bind_int64(st, i, (long long)v.u.i); break;
        case AE_FLOAT: ae_sq.bind_double(st, i, v.u.f); break;
        case AE_STR: ae_sq.bind_text(st, i, ae_sdata(v), (int)AS_STR(v)->len, (void*)(intptr_t)-1 /* TRANSIENT */); break;
        case AE_LIST: {
            ae_listobj* l = AS_LIST(v);
            unsigned char* b = (unsigned char*)malloc((size_t)(l->len ? l->len : 1));
            for (int64_t k = 0; k < l->len; k++) b[k] = (unsigned char)(ae_as_int(l->items[k]) & 0xFF);
            ae_sq.bind_blob(st, i, b, (int)l->len, (void*)(intptr_t)-1);
            free(b);
            break;
        }
        default:
            snprintf(why, wn, "cannot bind a value of type %s", ae_tag_name(v));
            return why;
        }
    }
    return NULL;
}
static ae_val ae_sq_column(void* st, int c) {
    switch (ae_sq.column_type(st, c)) {
    case 1: return ae_int((int64_t)ae_sq.column_int64(st, c));
    case 2: return ae_float(ae_sq.column_double(st, c));
    case 3: { const unsigned char* t = ae_sq.column_text(st, c); return ae_strv_n((const char*)t, ae_sq.column_bytes(st, c)); }
    case 4: {
        const unsigned char* b = (const unsigned char*)ae_sq.column_blob(st, c); int n = ae_sq.column_bytes(st, c);
        ae_val l = ae_list_newv(n);
        for (int k = 0; k < n; k++) ae_list_append(l, ae_int(b[k]));
        return l;
    }
    default: return AE_NULLV;
    }
}

static ae_val ae_db_run(int64_t h, ae_val sql, ae_val params) {
    void* db = ae_sq_db(h);
    ae_listobj* ps = ae_list_of(params);
    const char* p = ae_sdata(sql);
    const char* end = p + AS_STR(sql)->len;
    int64_t next = 0, changes = 0;
    ae_val cols = ae_list_newv(0), rows = ae_list_newv(0);
    char why[300];
    while (p < end) {
        void* st = NULL; const char* tail = NULL;
        if (ae_sq.prepare_v2(db, p, (int)(end - p), &st, &tail) != 0) {
            ae_drop(cols); ae_drop(rows);
            return ae_sq_err(ae_sq.errmsg(db));
        }
        p = tail;
        if (!st) continue;                          /* whitespace or a comment */
        const char* bad = ae_sq_bind(st, ps, &next, why, sizeof why);
        if (bad) { ae_sq.finalize(st); ae_drop(cols); ae_drop(rows); return ae_sq_err(bad); }
        int nc = ae_sq.column_count(st);
        if (nc > 0) {                               /* this statement's result replaces any earlier one */
            ae_drop(cols); ae_drop(rows);
            cols = ae_list_newv(nc); rows = ae_list_newv(0);
            for (int c = 0; c < nc; c++) ae_list_append(cols, ae_strv(ae_sq.column_name(st, c)));
        }
        int rc;
        while ((rc = ae_sq.step(st)) == 100 /* ROW */) {
            if (nc == 0) continue;
            ae_val row = ae_list_newv(nc);
            for (int c = 0; c < nc; c++) ae_list_append(row, ae_sq_column(st, c));
            ae_list_append(rows, row);
        }
        if (rc != 101 /* DONE */) {
            ae_val e = ae_sq_err(ae_sq.errmsg(db));
            ae_sq.finalize(st); ae_drop(cols); ae_drop(rows);
            return e;
        }
        changes = ae_sq.changes(db);
        ae_sq.finalize(st);
    }
    if (next != ps->len) {
        ae_drop(cols); ae_drop(rows);
        snprintf(why, sizeof why, "the SQL has %lld parameter%s but %lld were given", (long long)next, next == 1 ? "" : "s", (long long)ps->len);
        return ae_sq_err(why);
    }
    ae_val t = ae_tuple_newv(3);
    AS_TUPLE(t)->items[0] = ae_int(changes); AS_TUPLE(t)->items[1] = cols; AS_TUPLE(t)->items[2] = rows;
    return ae_result(true, t);
}
#endif

/* ------------------------------------------------------------------ sampling profiler (`ae profile`)
   Compiled in only with -DAE_PROFILE and active when $AETHER_PROFILE_OUT names the output file.
   A ticker thread sets ae_prof_tick to the number of intervals (default 1 ms, $AETHER_PROFILE_INTERVAL_US)
   since start. At the next function entry or loop iteration a thread that has not seen the latest tick
   records its own shadow stack (no cross-thread stack reads), weighted by the ticks since its last sample,
   so a long call into the runtime is charged to the Aether line that made it. Identical stacks are
   aggregated; at exit each is written as "weight<TAB>fn:line;fn:line..." (outermost first). */
#if defined(AE_PROFILE) && !defined(AE_NO_THREADS)
#define AE_PROF_MAXD 128
#define AE_PROF_BUCKETS 4096
typedef struct ae_prof_ent {
    uint64_t h; int n, trunc; long w;
    const char** fn; int* line;
    struct ae_prof_ent* next;
} ae_prof_ent;
static ae_prof_ent* ae_prof_tab[AE_PROF_BUCKETS];
static ae_mutex ae_prof_lock;
static int64_t ae_prof_interval_ns = 1000000;
static int ae_prof_on = 0;

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static void ae_prof_sample(void) {
    long now = ae_prof_tick;
    long w = now - ae_prof_seen;
    ae_prof_seen = now;
    if (w <= 0 || !ae_prof_on) return;
    const char* fn[AE_PROF_MAXD]; int line[AE_PROF_MAXD]; int n = 0;
    ae_frame* f = AE_TOPF;
    for (; f && n < AE_PROF_MAXD; f = f->prev) { fn[n] = f->fn; line[n] = f->line; n++; }
    int trunc = f != NULL;                              /* deeper than AE_PROF_MAXD: keep the innermost frames */
    uint64_t h = 1469598103934665603ULL ^ (uint64_t)trunc;
    for (int i = 0; i < n; i++) {
        h = (h ^ (uint64_t)(uintptr_t)fn[i]) * 1099511628211ULL;
        h = (h ^ (uint64_t)(uint32_t)line[i]) * 1099511628211ULL;
    }
    ae_lock(&ae_prof_lock);
    ae_prof_ent** b = &ae_prof_tab[h % AE_PROF_BUCKETS];
    for (ae_prof_ent* e = *b; e; e = e->next)
        if (e->h == h && e->n == n && e->trunc == trunc && !memcmp(e->fn, fn, n * sizeof *fn) &&
            !memcmp(e->line, line, n * sizeof *line)) {
            e->w += w;
            ae_unlock(&ae_prof_lock);
            return;
        }
    ae_prof_ent* e = (ae_prof_ent*)malloc(sizeof *e);
    e->h = h; e->n = n; e->trunc = trunc; e->w = w;
    e->fn = (const char**)malloc((n ? n : 1) * sizeof *fn); memcpy(e->fn, fn, n * sizeof *fn);
    e->line = (int*)malloc((n ? n : 1) * sizeof *line); memcpy(e->line, line, n * sizeof *line);
    e->next = *b; *b = e;
    ae_unlock(&ae_prof_lock);
}

static void ae_prof_ticker(void* arg) {
    (void)arg;
    int64_t start = ae_mono_ns();
#  ifdef _WIN32
    /* Sleep(1) can take a whole 15.6 ms scheduler tick; a high-resolution waitable timer keeps 1 ms */
    HANDLE t = CreateWaitableTimerExW(NULL, NULL, 0x00000002 /* CREATE_WAITABLE_TIMER_HIGH_RESOLUTION */, TIMER_ALL_ACCESS);
    if (!t) t = CreateWaitableTimerExW(NULL, NULL, 0, TIMER_ALL_ACCESS);
#  endif
    for (;;) {
#  ifdef _WIN32
        LARGE_INTEGER due; due.QuadPart = -(LONGLONG)(ae_prof_interval_ns / 100);
        SetWaitableTimer(t, &due, 0, NULL, NULL, FALSE);
        WaitForSingleObject(t, INFINITE);
#  else
        struct timespec ts; ts.tv_sec = (time_t)(ae_prof_interval_ns / 1000000000LL);
        ts.tv_nsec = (long)(ae_prof_interval_ns % 1000000000LL);
        nanosleep(&ts, NULL);
#  endif
        ae_prof_tick = (long)((ae_mono_ns() - start) / ae_prof_interval_ns);   /* time-accurate even if a sleep overshoots */
    }
}

static void ae_prof_write(void) {
    const char* path = getenv("AETHER_PROFILE_OUT");
    FILE* fp = path ? fopen(path, "w") : NULL;
    if (!fp) return;
    ae_lock(&ae_prof_lock);
    ae_prof_on = 0;
    fprintf(fp, "# aether-profile 1 engine=native interval_ns=%lld\n", (long long)ae_prof_interval_ns);
    for (int b = 0; b < AE_PROF_BUCKETS; b++)
        for (ae_prof_ent* e = ae_prof_tab[b]; e; e = e->next) {
            fprintf(fp, "%ld\t", e->w);
            if (e->trunc) fputs("...;", fp);
            for (int i = e->n - 1; i >= 0; i--) fprintf(fp, "%s:%d%s", e->fn[i], e->line[i], i ? ";" : "");
            fputc('\n', fp);
        }
    ae_unlock(&ae_prof_lock);
    fclose(fp);
}

static void ae_prof_setup(void) {
    const char* path = getenv("AETHER_PROFILE_OUT");
    if (!path || !*path) return;
    const char* iv = getenv("AETHER_PROFILE_INTERVAL_US");
    if (iv && atol(iv) >= 50) ae_prof_interval_ns = (int64_t)atol(iv) * 1000;
    ae_mutex_init(&ae_prof_lock);
    ae_prof_on = 1;
    atexit(ae_prof_write);
    ae_thread_spawn(ae_prof_ticker, NULL);
}
#endif


/* ---- program types ---- */
static ae_val L_3ca67918c71f;
static ae_val L_1e74b23dedeb;
static ae_val L_3376e933b266;
static ae_val L_92b1d1546418;
static ae_val L_e7c7d758022b;
static ae_val L_797d26de380d;
static ae_val L_31b3b1aa7a5c;
static ae_val L_e182d5b6cdcd;
static ae_val L_89c0b84b2377;
static ae_val L_c5cf45d24c41;
static ae_val L_39ff45e59aad;
static ae_val L_d758f91dc8d1;
static ae_val L_09ed1153e97f;
static ae_val L_07d9c0f0586c;
static ae_val L_5df12e8e6397;
static ae_val L_e108a88e1aab;
static ae_val L_a2e9855cfed4;
static ae_val L_a6d6b9fbd8a1;
static ae_val L_fcca7fea5dca;
/* ---- functions ---- */
ae_val f_ae_kernel_version(void);
ae_val fw_ae_kernel_version(ae_closure* self, int argc, ae_val* argv);
ae_val f_ae_kernel_banner(void);
ae_val fw_ae_kernel_banner(ae_closure* self, int argc, ae_val* argv);
int64_t f_ae_fib(int64_t v_n);
ae_val fw_ae_fib(ae_closure* self, int argc, ae_val* argv);
ae_val f_ae_cas_hash(ae_val v_data);
ae_val fw_ae_cas_hash(ae_closure* self, int argc, ae_val* argv);
ae_val f_ae_format_telemetry(int64_t v_heap_free, int64_t v_uptime_s, int64_t v_fibers);
ae_val fw_ae_format_telemetry(ae_closure* self, int argc, ae_val* argv);
ae_val f_ae_daemon_tick(int64_t v_tick);
ae_val fw_ae_daemon_tick(ae_closure* self, int argc, ae_val* argv);
ae_val f_ae_cmd_dispatch(ae_val v_cmd, ae_val v_arg);
ae_val fw_ae_cmd_dispatch(ae_closure* self, int argc, ae_val* argv);
/* fn ae_kernel_version */
ae_val f_ae_kernel_version(void) {
    ae_frame __fr = {"ae_kernel_version", 4, AE_TOPF}; AE_TOPF = &__fr; AE_PROF_POINT();
    __fr.line = 5;
    { ae_val __ret = L_3ca67918c71f; AE_TOPF = __fr.prev; return __ret; }
}
ae_val fw_ae_kernel_version(ae_closure* self, int argc, ae_val* argv) {
    (void)self;
    if (argc < 0 || argc > 0) { char __m[160]; snprintf(__m, sizeof __m, "ae_kernel_version() takes 0 argument(s), %d given", argc); for (int __i = 0; __i < argc; __i++) ae_drop(argv[__i]); ae_panic(ae_strn(__m, strlen(__m))); }
    return f_ae_kernel_version();
}
/* fn ae_kernel_banner */
ae_val f_ae_kernel_banner(void) {
    ae_frame __fr = {"ae_kernel_banner", 7, AE_TOPF}; AE_TOPF = &__fr; AE_PROF_POINT();
    __fr.line = 8;
    { ae_val __ret = L_1e74b23dedeb; AE_TOPF = __fr.prev; return __ret; }
}
ae_val fw_ae_kernel_banner(ae_closure* self, int argc, ae_val* argv) {
    (void)self;
    if (argc < 0 || argc > 0) { char __m[160]; snprintf(__m, sizeof __m, "ae_kernel_banner() takes 0 argument(s), %d given", argc); for (int __i = 0; __i < argc; __i++) ae_drop(argv[__i]); ae_panic(ae_strn(__m, strlen(__m))); }
    return f_ae_kernel_banner();
}
/* fn ae_fib */
int64_t f_ae_fib(int64_t v_n) {
    ae_frame __fr = {"ae_fib", 10, AE_TOPF}; AE_TOPF = &__fr; AE_PROF_POINT();
    int64_t v_a = 0;
    int64_t v_b = 0;
    int64_t v_i = 0;
    int64_t v_c = 0;
    __fr.line = 11;
    if ((v_n < 2)) {
        __fr.line = 12;
        { int64_t __ret = v_n; AE_TOPF = __fr.prev; return __ret; }
    }
    __fr.line = 13;
    v_a = 0;
    __fr.line = 14;
    v_b = 1;
    __fr.line = 15;
    { int64_t __i1 = 2; int64_t __end2 = ae_add(v_n, 1);
    for (; __i1 < __end2; __i1++) {
        AE_SAFEPOINT();
        v_i = __i1;
        __fr.line = 16;
        v_c = ae_add(v_a, v_b);
        __fr.line = 17;
        v_a = v_b;
        __fr.line = 18;
        v_b = v_c;
    } }
    __fr.line = 19;
    { int64_t __ret = v_b; AE_TOPF = __fr.prev; return __ret; }
}
ae_val fw_ae_fib(ae_closure* self, int argc, ae_val* argv) {
    (void)self;
    if (argc < 1 || argc > 1) { char __m[160]; snprintf(__m, sizeof __m, "ae_fib() takes 1 argument(s), %d given", argc); for (int __i = 0; __i < argc; __i++) ae_drop(argv[__i]); ae_panic(ae_strn(__m, strlen(__m))); }
    int64_t __a0 = ae_take_int(argv[0]);
    return ae_int(f_ae_fib(__a0));
}
/* fn ae_cas_hash */
ae_val f_ae_cas_hash(ae_val v_data) {
    ae_frame __fr = {"ae_cas_hash", 21, AE_TOPF}; AE_TOPF = &__fr; AE_PROF_POINT();
    int64_t v_h = 0;
    int64_t v_i = 0;
    __fr.line = 22;
    v_h = 5381;
    __fr.line = 23;
    { int64_t __i4 = 0; int64_t __end5 = ae_str_cps(v_data);
    for (; __i4 < __end5; __i4++) {
        AE_SAFEPOINT();
        v_i = __i4;
        __fr.line = 24;
        v_h = ae_mod(ae_add(ae_mul(v_h, 33), 17), 2147483647);
    } }
    __fr.line = 25;
    { ae_val __ret = ({ ae_val __t7 = L_3376e933b266; ae_val __t8 = ae_i64_strv(v_h); ae_val __r9 = ae_str_concat(__t7, __t8); ae_drop(__t8); __r9; }); AE_TOPF = __fr.prev; ae_drop(v_data); return __ret; }
}
ae_val fw_ae_cas_hash(ae_closure* self, int argc, ae_val* argv) {
    (void)self;
    if (argc < 1 || argc > 1) { char __m[160]; snprintf(__m, sizeof __m, "ae_cas_hash() takes 1 argument(s), %d given", argc); for (int __i = 0; __i < argc; __i++) ae_drop(argv[__i]); ae_panic(ae_strn(__m, strlen(__m))); }
    ae_val __a0 = argv[0];
    return f_ae_cas_hash(__a0);
}
/* fn ae_format_telemetry */
ae_val f_ae_format_telemetry(int64_t v_heap_free, int64_t v_uptime_s, int64_t v_fibers) {
    ae_frame __fr = {"ae_format_telemetry", 27, AE_TOPF}; AE_TOPF = &__fr; AE_PROF_POINT();
    __fr.line = 28;
    { ae_val __ret = ({ ae_val __t25 = ({ ae_val __t22 = ({ ae_val __t19 = ({ ae_val __t16 = ({ ae_val __t13 = ({ ae_val __t10 = L_92b1d1546418; ae_val __t11 = ae_i64_strv(v_heap_free); ae_val __r12 = ae_str_concat(__t10, __t11); ae_drop(__t11); __r12; }); ae_val __t14 = L_e7c7d758022b; ae_val __r15 = ae_str_concat(__t13, __t14); ae_drop(__t13); __r15; }); ae_val __t17 = ae_i64_strv(v_uptime_s); ae_val __r18 = ae_str_concat(__t16, __t17); ae_drop(__t16); ae_drop(__t17); __r18; }); ae_val __t20 = L_797d26de380d; ae_val __r21 = ae_str_concat(__t19, __t20); ae_drop(__t19); __r21; }); ae_val __t23 = ae_i64_strv(v_fibers); ae_val __r24 = ae_str_concat(__t22, __t23); ae_drop(__t22); ae_drop(__t23); __r24; }); ae_val __t26 = L_31b3b1aa7a5c; ae_val __r27 = ae_str_concat(__t25, __t26); ae_drop(__t25); __r27; }); AE_TOPF = __fr.prev; return __ret; }
}
ae_val fw_ae_format_telemetry(ae_closure* self, int argc, ae_val* argv) {
    (void)self;
    if (argc < 3 || argc > 3) { char __m[160]; snprintf(__m, sizeof __m, "ae_format_telemetry() takes 3 argument(s), %d given", argc); for (int __i = 0; __i < argc; __i++) ae_drop(argv[__i]); ae_panic(ae_strn(__m, strlen(__m))); }
    int64_t __a0 = ae_take_int(argv[0]);
    int64_t __a1 = ae_take_int(argv[1]);
    int64_t __a2 = ae_take_int(argv[2]);
    return f_ae_format_telemetry(__a0, __a1, __a2);
}
/* fn ae_daemon_tick */
ae_val f_ae_daemon_tick(int64_t v_tick) {
    ae_frame __fr = {"ae_daemon_tick", 30, AE_TOPF}; AE_TOPF = &__fr; AE_PROF_POINT();
    __fr.line = 31;
    { ae_val __ret = ({ ae_val __t28 = L_e182d5b6cdcd; ae_val __t29 = ae_i64_strv(v_tick); ae_val __r30 = ae_str_concat(__t28, __t29); ae_drop(__t29); __r30; }); AE_TOPF = __fr.prev; return __ret; }
}
ae_val fw_ae_daemon_tick(ae_closure* self, int argc, ae_val* argv) {
    (void)self;
    if (argc < 1 || argc > 1) { char __m[160]; snprintf(__m, sizeof __m, "ae_daemon_tick() takes 1 argument(s), %d given", argc); for (int __i = 0; __i < argc; __i++) ae_drop(argv[__i]); ae_panic(ae_strn(__m, strlen(__m))); }
    int64_t __a0 = ae_take_int(argv[0]);
    return f_ae_daemon_tick(__a0);
}
/* fn ae_cmd_dispatch */
ae_val f_ae_cmd_dispatch(ae_val v_cmd, ae_val v_arg) {
    ae_frame __fr = {"ae_cmd_dispatch", 33, AE_TOPF}; AE_TOPF = &__fr; AE_PROF_POINT();
    __fr.line = 34;
    if (({ ae_val __t31 = v_cmd; ae_val __t32 = L_89c0b84b2377; bool __r33 = ae_eq(__t31, __t32);  __r33; })) {
        __fr.line = 35;
        { ae_val __ret = L_c5cf45d24c41; AE_TOPF = __fr.prev; ae_drop(v_cmd); ae_drop(v_arg); return __ret; }
    } else if (({ ae_val __t34 = v_cmd; ae_val __t35 = L_39ff45e59aad; bool __r36 = ae_eq(__t34, __t35);  __r36; })) {
        __fr.line = 37;
        { ae_val __ret = f_ae_kernel_version(); AE_TOPF = __fr.prev; ae_drop(v_cmd); ae_drop(v_arg); return __ret; }
    } else if (({ ae_val __t37 = v_cmd; ae_val __t38 = L_d758f91dc8d1; bool __r39 = ae_eq(__t37, __t38);  __r39; })) {
        __fr.line = 39;
        { ae_val __ret = L_09ed1153e97f; AE_TOPF = __fr.prev; ae_drop(v_cmd); ae_drop(v_arg); return __ret; }
    } else if (({ ae_val __t40 = v_cmd; ae_val __t41 = L_07d9c0f0586c; bool __r42 = ae_eq(__t40, __t41);  __r42; })) {
        __fr.line = 41;
        { ae_val __ret = ae_take(&v_arg); AE_TOPF = __fr.prev; ae_drop(v_cmd); ae_drop(v_arg); return __ret; }
    } else if (({ ae_val __t43 = v_cmd; ae_val __t44 = L_5df12e8e6397; bool __r45 = ae_eq(__t43, __t44);  __r45; })) {
        __fr.line = 43;
        { ae_val __ret = ({ ae_val __t46 = L_e108a88e1aab; ae_val __t47 = ae_i64_strv(f_ae_fib(20)); ae_val __r48 = ae_str_concat(__t46, __t47); ae_drop(__t47); __r48; }); AE_TOPF = __fr.prev; ae_drop(v_cmd); ae_drop(v_arg); return __ret; }
    } else if (({ ae_val __t49 = v_cmd; ae_val __t50 = L_a2e9855cfed4; bool __r51 = ae_eq(__t49, __t50);  __r51; })) {
        __fr.line = 45;
        { ae_val __ret = L_a6d6b9fbd8a1; AE_TOPF = __fr.prev; ae_drop(v_cmd); ae_drop(v_arg); return __ret; }
    } else {
        __fr.line = 47;
        { ae_val __ret = ({ ae_val __t52 = L_fcca7fea5dca; ae_val __t53 = v_cmd; ae_val __r54 = ae_str_concat(__t52, __t53);  __r54; }); AE_TOPF = __fr.prev; ae_drop(v_cmd); ae_drop(v_arg); return __ret; }
    }
    { AE_TOPF = __fr.prev; ae_drop(v_cmd); ae_drop(v_arg); return AE_NULLV; }
}
ae_val fw_ae_cmd_dispatch(ae_closure* self, int argc, ae_val* argv) {
    (void)self;
    if (argc < 2 || argc > 2) { char __m[160]; snprintf(__m, sizeof __m, "ae_cmd_dispatch() takes 2 argument(s), %d given", argc); for (int __i = 0; __i < argc; __i++) ae_drop(argv[__i]); ae_panic(ae_strn(__m, strlen(__m))); }
    ae_val __a0 = argv[0];
    ae_val __a1 = argv[1];
    return f_ae_cmd_dispatch(__a0, __a1);
}
static void ae_init_literals(void) {
    L_3ca67918c71f = ae_str_lit("AetherOS 2.0-esp32", 18);
    L_1e74b23dedeb = ae_str_lit("\342\234\246 AetherOS v2.0 (Xtensa ESP32 Dual-Core @ 240MHz | SIPs Protected | Flash CAS FS)", 83);
    L_3376e933b266 = ae_str_lit("cas_", 4);
    L_92b1d1546418 = ae_str_lit("{\"os\":\"AetherOS\",\"version\":\"2.0\",\"free_heap\":", 45);
    L_e7c7d758022b = ae_str_lit(",\"uptime_s\":", 12);
    L_797d26de380d = ae_str_lit(",\"fibers\":", 10);
    L_31b3b1aa7a5c = ae_str_lit(",\"status\":\"OPTIMAL\"}", 20);
    L_e182d5b6cdcd = ae_str_lit("[Aether Daemon] tick=", 21);
    L_89c0b84b2377 = ae_str_lit("uname", 5);
    L_c5cf45d24c41 = ae_str_lit("AetherOS Nano 2.0 (Xtensa LX6 @ 240MHz, Dual-Core ESP32)", 56);
    L_39ff45e59aad = ae_str_lit("version", 7);
    L_d758f91dc8d1 = ae_str_lit("help", 4);
    L_09ed1153e97f = ae_str_lit("AetherOS Commands: uname, version, help, free, top, ps, ls, cat <file>, rm <file>, cas <file>, reboot", 101);
    L_07d9c0f0586c = ae_str_lit("echo", 4);
    L_5df12e8e6397 = ae_str_lit("fib", 3);
    L_e108a88e1aab = ae_str_lit("fib(20) = ", 10);
    L_a2e9855cfed4 = ae_str_lit("health", 6);
    L_a6d6b9fbd8a1 = ae_str_lit("Kernel state: GREEN | Memory: STABLE | Filesystem: SPIFFS MOUNTED", 65);
    L_fcca7fea5dca = ae_str_lit("aether: command not recognized: ", 32);
}
static void ae_module_init(void) {
    ae_frame __fr = {"<module>", 1, AE_TOPF}; AE_TOPF = &__fr; AE_PROF_POINT();
    AE_TOPF = __fr.prev;
}
#ifdef _WIN32
#define AE_EXPORT __declspec(dllexport)
#else
#define AE_EXPORT __attribute__((visibility("default")))
#endif
static int ae_lib_ready = 0;
AE_EXPORT void aether_init(void) {
    if (ae_lib_ready) return; ae_lib_ready = 1;
    ae_runtime_init(); ae_val_init(); ae_init_literals(); ae_module_init();
}
AE_EXPORT const char* aether_error(void) { return ae_panic_msg; }
static _Thread_local ae_val ae_lib_str_result;
AE_EXPORT void aether_release(void) { ae_drop(ae_lib_str_result); ae_lib_str_result = AE_NULLV; }
AE_EXPORT int aether_fn_ae_kernel_version(const char** out) {
    jmp_buf jb; ae_panic_jmp = &jb;
    if (setjmp(jb)) return 1;
    aether_release(); ae_lib_str_result = f_ae_kernel_version(); *out = ae_sdata(ae_lib_str_result);
    ae_panic_jmp = NULL; return 0;
}
AE_EXPORT int aether_fn_ae_kernel_banner(const char** out) {
    jmp_buf jb; ae_panic_jmp = &jb;
    if (setjmp(jb)) return 1;
    aether_release(); ae_lib_str_result = f_ae_kernel_banner(); *out = ae_sdata(ae_lib_str_result);
    ae_panic_jmp = NULL; return 0;
}
AE_EXPORT int aether_fn_ae_fib(int64_t a_n, int64_t* out) {
    jmp_buf jb; ae_panic_jmp = &jb;
    if (setjmp(jb)) return 1;
    *out = f_ae_fib(a_n);
    ae_panic_jmp = NULL; return 0;
}
AE_EXPORT int aether_fn_ae_cas_hash(const char* a_data, const char** out) {
    jmp_buf jb; ae_panic_jmp = &jb;
    if (setjmp(jb)) return 1;
    aether_release(); ae_lib_str_result = f_ae_cas_hash(ae_strv(a_data)); *out = ae_sdata(ae_lib_str_result);
    ae_panic_jmp = NULL; return 0;
}
AE_EXPORT int aether_fn_ae_format_telemetry(int64_t a_heap_free, int64_t a_uptime_s, int64_t a_fibers, const char** out) {
    jmp_buf jb; ae_panic_jmp = &jb;
    if (setjmp(jb)) return 1;
    aether_release(); ae_lib_str_result = f_ae_format_telemetry(a_heap_free, a_uptime_s, a_fibers); *out = ae_sdata(ae_lib_str_result);
    ae_panic_jmp = NULL; return 0;
}
AE_EXPORT int aether_fn_ae_daemon_tick(int64_t a_tick, const char** out) {
    jmp_buf jb; ae_panic_jmp = &jb;
    if (setjmp(jb)) return 1;
    aether_release(); ae_lib_str_result = f_ae_daemon_tick(a_tick); *out = ae_sdata(ae_lib_str_result);
    ae_panic_jmp = NULL; return 0;
}
AE_EXPORT int aether_fn_ae_cmd_dispatch(const char* a_cmd, const char* a_arg, const char** out) {
    jmp_buf jb; ae_panic_jmp = &jb;
    if (setjmp(jb)) return 1;
    aether_release(); ae_lib_str_result = f_ae_cmd_dispatch(ae_strv(a_cmd), ae_strv(a_arg)); *out = ae_sdata(ae_lib_str_result);
    ae_panic_jmp = NULL; return 0;
}
