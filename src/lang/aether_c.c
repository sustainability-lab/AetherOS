// ==============================================================================
// AetherOS C runtime: PicoC (BSD-3, Zik Saleeba / Joseph Poirier) embedded per run.
//
// Real C89 semantics (structs, unions, pointers, arrays, function pointers,
// preprocessor, the C standard library's string/math/ctype/stdlib/stdio
// console functions), interpreted on the device. AetherOS adds:
//   * a fresh PicoC heap per run, freed afterwards;
//   * malloc/calloc/realloc/free from a tracked, capped arena, all released at exit;
//   * a pointer guard: every dereference, pointer index, '->' and pointer passed
//     to a library function must point into the interpreter's memory, a live
//     allocation, or an allow-listed peripheral (ae_bind_mmio_addr_ok);
//   * the execution budget and a stack limit, checked on every statement;
//   * <aether.h> (GPIO, pin labels, blueprint, guarded MMIO, timing) and <stdint.h>;
//   * no host OS surface: no files, system(), getenv(), gets() or stdin scanf.
// `const` and `volatile` are accepted (PicoC's lexer lacks them; the front end
// removes these qualifiers, which do not change what an interpreter executes).
// ==============================================================================
#include <stdlib.h>
#include "ae_yield.h"
#include <string.h>
#include <stdio.h>
#include "picoc/picoc.h"
#include "picoc/interpreter.h"
#include "aether_lang.h"


#ifndef AE_C_STACK_BYTES
#define AE_C_STACK_BYTES (24u * 1024u)     // PicoC value stack per run
#endif

// ---------------------------------------------------------------- run state
static Picoc*    s_pc;
static size_t    s_heap_size;
static int64_t   s_deadline;
static uintptr_t s_sp_base;
static size_t    s_sp_limit;
static uint32_t  s_ticks;

// ---------------------------------------------------------------- per-run arena
// One contiguous block serves PicoC's internal allocations (variables, strings,
// tokens) and the script's malloc/calloc/realloc/free. First-fit, address-ordered
// free list with coalescing; headers carry a magic so a bogus or double free() is
// ignored instead of corrupting memory. The pointer guard is then a range check.
#define AE_A_USED 0xAE11A110u
#define AE_A_FREE 0xAE11F4EEu
typedef struct ae_ahdr { uint32_t magic; uint32_t size; struct ae_ahdr* next; } ae_ahdr_t;   // size includes header
#define AE_A_ALIGN 8u
#define AE_A_HDR ((sizeof(ae_ahdr_t) + AE_A_ALIGN - 1) & ~(size_t)(AE_A_ALIGN - 1))
static char*      s_arena;
static size_t     s_arena_size;
static ae_ahdr_t* s_free;
static size_t     s_arena_used, s_arena_peak;

static void arena_init(char* mem, size_t size) {
    s_arena = mem; s_arena_size = size & ~(size_t)(AE_A_ALIGN - 1);
    s_free = (ae_ahdr_t*)mem;
    s_free->magic = AE_A_FREE; s_free->size = (uint32_t)s_arena_size; s_free->next = NULL;
    s_arena_used = s_arena_peak = 0;
}
static void* arena_alloc(size_t n) {
    if (!s_arena || n == 0 || n > s_arena_size) return NULL;
    size_t need = (n + AE_A_HDR + AE_A_ALIGN - 1) & ~(size_t)(AE_A_ALIGN - 1);
    ae_ahdr_t *prev = NULL, *cur = s_free;
    while (cur && cur->size < need) { prev = cur; cur = cur->next; }
    if (!cur) return NULL;
    if (cur->size - need >= AE_A_HDR + 16) {                       // split
        ae_ahdr_t* rest = (ae_ahdr_t*)((char*)cur + need);
        rest->magic = AE_A_FREE; rest->size = (uint32_t)(cur->size - need); rest->next = cur->next;
        cur->size = (uint32_t)need;
        if (prev) prev->next = rest; else s_free = rest;
    } else {
        if (prev) prev->next = cur->next; else s_free = cur->next;
    }
    cur->magic = AE_A_USED; cur->next = NULL;
    s_arena_used += cur->size;
    if (s_arena_used > s_arena_peak) s_arena_peak = s_arena_used;
    return (char*)cur + AE_A_HDR;
}
static ae_ahdr_t* arena_hdr(void* p) {
    uintptr_t a = (uintptr_t)p;
    if (!s_arena || a < (uintptr_t)s_arena + AE_A_HDR || a >= (uintptr_t)s_arena + s_arena_size) return NULL;
    if ((a - (uintptr_t)s_arena) % AE_A_ALIGN) return NULL;
    ae_ahdr_t* h = (ae_ahdr_t*)((char*)p - AE_A_HDR);
    return (h->magic == AE_A_USED) ? h : NULL;
}
static void arena_free(void* p) {
    ae_ahdr_t* h = arena_hdr(p);
    if (!h) return;                                               // not a live block: ignore
    h->magic = AE_A_FREE;
    s_arena_used -= h->size;
    ae_ahdr_t *prev = NULL, *cur = s_free;                        // address-ordered insert
    while (cur && cur < h) { prev = cur; cur = cur->next; }
    h->next = cur;
    if (prev) prev->next = h; else s_free = h;
    if (cur && (char*)h + h->size == (char*)cur) { h->size += cur->size; h->next = cur->next; cur->magic = 0; }
    if (prev && (char*)prev + prev->size == (char*)h) { prev->size += h->size; prev->next = h->next; h->magic = 0; }
}

void* AetherCMalloc(size_t n) { return arena_alloc(n); }
void* AetherCCalloc(size_t n, size_t m) {
    if (m && n > ((size_t)-1) / m) return NULL;
    void* p = arena_alloc(n * m);
    if (p) memset(p, 0, n * m);
    return p;
}
void AetherCFree(void* p) { arena_free(p); }
void* AetherCRealloc(void* p, size_t n) {
    if (!p) return arena_alloc(n);
    ae_ahdr_t* h = arena_hdr(p);
    if (!h) return NULL;
    if (n == 0) { arena_free(p); return NULL; }
    size_t have = h->size - AE_A_HDR;
    if (n <= have) return p;
    void* q = arena_alloc(n);
    if (!q) return NULL;
    memcpy(q, p, have);
    arena_free(p);
    return q;
}

// ---------------------------------------------------------------- pointer guard
static bool ptr_owned(uintptr_t a) {
    if (s_arena && a >= (uintptr_t)s_arena && a < (uintptr_t)s_arena + s_arena_size) return true;   // arena
    if (s_pc && s_pc->HeapMemory) {                                                                  // PicoC stack
        uintptr_t h = (uintptr_t)s_pc->HeapMemory;
        if (a >= h && a < h + s_heap_size) return true;
    }
    if (s_pc && a >= (uintptr_t)s_pc && a < (uintptr_t)s_pc + sizeof(Picoc)) return true;           // interpreter globals
    if (a == (uintptr_t)stdout || a == (uintptr_t)stderr) return true;                               // FILE* for fputs/fprintf
    return false;
}

void AetherCheckPointer(struct ParseState* Parser, const void* Addr, const char* What) {
    uintptr_t a = (uintptr_t)Addr;
    if (a == 0) ProgramFail(Parser, "%s: NULL pointer", What);
    if (ptr_owned(a)) return;
    if (ae_bind_mmio_addr_ok(a, true)) return;                       // allow-listed peripheral register
    char where[24];
    snprintf(where, sizeof(where), "0x%lx", (unsigned long)a);
    ProgramFail(Parser, "%s: address %s is outside the program's memory (protected)", What, where);
}

// Library functions that legitimately accept NULL pointers
static bool null_ok(const char* f) {
    static const char* const ok[] = { "free", "realloc", "strtol", "strtoul", "strtod", "fflush", NULL };
    for (int i = 0; ok[i]; i++) if (f && !strcmp(f, ok[i])) return true;
    return false;
}
static void check_param(struct ParseState* Parser, const char* FuncName, struct Value* v) {
    if (!v || !v->Typ || v->Typ->Base != TypePointer) return;
    void* p = v->Val->Pointer;
    if (!p && null_ok(FuncName)) return;
    AetherCheckPointer(Parser, p, FuncName ? FuncName : "library call");
}
// Fixed parameters live in Params[0..NumParams-1]. Variable arguments follow the
// last fixed parameter's Value contiguously on PicoC's value stack; walk them the
// same way PicoC's printf does, so a "%s" pointing at protected memory is caught.
void AetherCheckNativeParams(struct ParseState* Parser, const char* FuncName, struct Value** Params,
                             int NumArgs, int NumParams, int VarArgs) {
    int fixed = NumArgs < NumParams ? NumArgs : NumParams;
    for (int i = 0; i < fixed; i++) check_param(Parser, FuncName, Params[i]);
    if (VarArgs && NumArgs > NumParams && NumParams > 0) {
        struct Value* v = Params[NumParams - 1];
        for (int i = NumParams; i < NumArgs; i++) {
            v = (struct Value*)((char*)v + MEM_ALIGN(sizeof(struct Value) + TypeStackSizeValue(v)));
            check_param(Parser, FuncName, v);
        }
    }
}

const char* aether_c_version(void) { return "PicoC " PICOC_VERSION " (C89 interpreter)"; }
size_t aether_c_arena_peak(void) { return s_arena_peak; }

// ---------------------------------------------------------------- budget / stack, every statement
void AetherStatementHook(struct ParseState* Parser) {
    if (s_sp_limit) {
        uintptr_t sp = (uintptr_t)__builtin_frame_address(0);   // real frame, also under sanitizers
        if (sp < s_sp_base && s_sp_base - sp > s_sp_limit) ProgramFail(Parser, "recursion too deep for the task stack");
    }
    if (s_deadline && (++s_ticks & 63u) == 0) {
        int64_t now = (int64_t)ae_bind_time_us();
        if (now > s_deadline) ProgramFail(Parser, "execution budget exceeded");
        ae_lang_yield_if_due(now, s_deadline);
    }
}

// ---------------------------------------------------------------- platform layer
void PlatformInit(Picoc* pc) { (void)pc; }
void PlatformCleanup(Picoc* pc) { (void)pc; }
char* PlatformGetLine(char* Buf, int MaxLen, const char* Prompt) { (void)Buf; (void)MaxLen; (void)Prompt; return NULL; }
int PlatformGetCharacter(void) { return -1; }
void PlatformPutc(unsigned char OutCh, union OutputStreamInfo* Stream) { (void)Stream; char c = (char)OutCh; ae_lang_out_write(&c, 1); }
char* PlatformReadFile(Picoc* pc, const char* FileName) { (void)FileName; ProgramFailNoParser(pc, "file access is not available"); return NULL; }
void PicocPlatformScanFile(Picoc* pc, const char* FileName) { (void)FileName; ProgramFailNoParser(pc, "file access is not available"); }
void PlatformExit(Picoc* pc, int RetVal) { pc->PicocExitValue = RetVal; longjmp(pc->PicocExitBuf, 1); }
jmp_buf ExitBuf;

// ---------------------------------------------------------------- <aether.h>
static void AeGpioMode(struct ParseState* P, struct Value* R, struct Value** A, int N) {
    (void)R; (void)N;
    if (!ae_bind_gpio_mode(A[0]->Val->Integer, A[1]->Val->Integer)) ProgramFail(P, "gpio_mode: pin %d not available", A[0]->Val->Integer);
}
static void AeGpioWrite(struct ParseState* P, struct Value* R, struct Value** A, int N) {
    (void)R; (void)N;
    if (!ae_bind_gpio_write(A[0]->Val->Integer, A[1]->Val->Integer)) ProgramFail(P, "gpio_write: pin %d not available", A[0]->Val->Integer);
}
static void AeGpioRead(struct ParseState* P, struct Value* R, struct Value** A, int N) { (void)P; (void)N; R->Val->Integer = ae_bind_gpio_read(A[0]->Val->Integer); }
static void AePinLabel(struct ParseState* P, struct Value* R, struct Value** A, int N) {
    (void)R; (void)N;
    AetherCheckPointer(P, A[1]->Val->Pointer, "pin_label");
    ae_bind_pin_label(A[0]->Val->Integer, (const char*)A[1]->Val->Pointer);
}
static void AePins(struct ParseState* P, struct Value* R, struct Value** A, int N) { (void)P; (void)R; (void)A; (void)N; ae_bind_pins_print(); }
static void AePin(struct ParseState* P, struct Value* R, struct Value** A, int N) {
    (void)P; (void)R; (void)N; char b[200]; ae_bind_pin_text(A[0]->Val->Integer, b, sizeof(b)); ae_lang_out_write(b, strlen(b)); ae_lang_out_write("\n", 1);
}
static void AeChip(struct ParseState* P, struct Value* R, struct Value** A, int N) {
    (void)P; (void)R; (void)A; (void)N; char b[200]; ae_bind_chip_text(b, sizeof(b)); ae_lang_out_write(b, strlen(b)); ae_lang_out_write("\n", 1);
}
static void AeDelayMs(struct ParseState* P, struct Value* R, struct Value** A, int N) { (void)P; (void)R; (void)N; ae_bind_sleep_ms(A[0]->Val->Integer); }
static void AeMillis(struct ParseState* P, struct Value* R, struct Value** A, int N) { (void)P; (void)A; (void)N; R->Val->UnsignedLongInteger = (unsigned long)(ae_bind_time_us() / 1000u); }
static void AeMicros(struct ParseState* P, struct Value* R, struct Value** A, int N) { (void)P; (void)A; (void)N; R->Val->UnsignedLongInteger = (unsigned long)ae_bind_time_us(); }
static void AeMmioWrite(struct ParseState* P, struct Value* R, struct Value** A, int N) {
    (void)R; (void)N;
    if (!ae_bind_mmio_write((uint32_t)A[0]->Val->UnsignedInteger, (uint32_t)A[1]->Val->UnsignedInteger))
        { char where[24]; snprintf(where, sizeof(where), "0x%08lx", (unsigned long)A[0]->Val->UnsignedInteger);
          ProgramFail(P, "mmio_write: address %s is protected", where); }   // PicoC's formatter has no %x
}
static void AeMmioRead(struct ParseState* P, struct Value* R, struct Value** A, int N) {
    (void)N; uint32_t v = 0;
    if (!ae_bind_mmio_read((uint32_t)A[0]->Val->UnsignedInteger, &v)) {
        char where[24]; snprintf(where, sizeof(where), "0x%08lx", (unsigned long)A[0]->Val->UnsignedInteger);
        ProgramFail(P, "mmio_read: address %s is protected", where);
    }
    R->Val->UnsignedInteger = v;
}

static struct LibraryFunction AetherFunctions[] = {
    { AeGpioMode,  "void gpio_mode(int, int);" },
    { AeGpioWrite, "void gpio_write(int, int);" },
    { AeGpioRead,  "int gpio_read(int);" },
    { AePinLabel,  "void pin_label(int, char *);" },
    { AePins,      "void pins();" },
    { AePin,       "void pin_info(int);" },
    { AeChip,      "void chip_info();" },
    { AeDelayMs,   "void delay_ms(int);" },
    { AeMillis,    "unsigned long millis();" },
    { AeMicros,    "unsigned long micros();" },
    { AeMmioWrite, "void mmio_write(unsigned int, unsigned int);" },
    { AeMmioRead,  "unsigned int mmio_read(unsigned int);" },
    { NULL, NULL }
};
static const char AetherDefs[] =
    "#define INPUT 0\n#define OUTPUT 1\n#define INPUT_PULLUP 2\n#define INPUT_PULLDOWN 3\n#define OUTPUT_OD 4\n"
    "#define LOW 0\n#define HIGH 1\n";
static const char StdintDefs[] =
    "typedef unsigned char uint8_t; typedef signed char int8_t; "
    "typedef unsigned short uint16_t; typedef short int16_t; "
    "typedef unsigned int uint32_t; typedef int int32_t; "
    "typedef unsigned long uintptr_t; typedef long intptr_t;";

void PlatformLibraryInit(Picoc* pc) {
    IncludeRegister(pc, "aether.h", NULL, &AetherFunctions[0], AetherDefs);
    IncludeRegister(pc, "stdint.h", NULL, NULL, StdintDefs);
}

// ---------------------------------------------------------------- front end
// Remove the qualifiers `const` and `volatile` outside strings, chars and comments.
static char* strip_qualifiers(const char* src) {
    size_t n = strlen(src);
    char* d = (char*)malloc(n + 16);          // zero padding: defence in depth against lexer overreads
    if (!d) return NULL;
    memcpy(d, src, n + 1);
    memset(d + n, 0, 16);
    for (size_t i = 0; i < n; i++) {
        char c = d[i];
        if (c == '"' || c == '\'') {                               // string / char literal
            for (i++; i < n && d[i] != c; i++) if (d[i] == '\\') i++;
        } else if (c == '/' && i + 1 < n && d[i + 1] == '/') {      // line comment
            while (i < n && d[i] != '\n') i++;
        } else if (c == '/' && i + 1 < n && d[i + 1] == '*') {      // block comment
            for (i += 2; i + 1 < n && !(d[i] == '*' && d[i + 1] == '/'); i++) {}
            i++;
        } else if ((c == 'c' || c == 'v') && (i == 0 || !(isalnum((unsigned char)d[i - 1]) || d[i - 1] == '_'))) {
            const char* kw = (c == 'c') ? "const" : "volatile";
            size_t k = strlen(kw);
            if (i + k <= n && !strncmp(d + i, kw, k) && (i + k == n || !(isalnum((unsigned char)d[i + k]) || d[i + k] == '_'))) {
                memset(d + i, ' ', k);
                i += k - 1;
            }
        }
    }
    return d;
}

// ---------------------------------------------------------------- entry point
int aether_c_run(const char* code, char* out, size_t out_cap, const ae_lang_limits_t* lim) {
    ae_lang_out_begin(out, out_cap);
    volatile int rc = 0;
    size_t arena_bytes = (lim && lim->heap_bytes) ? lim->heap_bytes : 48 * 1024;
    size_t heap = AE_C_STACK_BYTES;
    char* src = strip_qualifiers(code);
    Picoc* pc = (Picoc*)calloc(1, sizeof(Picoc));
    char* arena = (char*)malloc(arena_bytes);
    void* probe = malloc(heap);                          // PicoC does not check its own stack malloc
    if (!src || !pc || !arena || !probe) {
        free(src); free(pc); free(probe); free(arena);
        static const char m[] = "error: not enough memory to start the C interpreter\n";
        ae_lang_out_write(m, sizeof(m) - 1);
        return -1;
    }
    free(probe);
    arena_init(arena, arena_bytes);
    s_pc = pc; s_heap_size = heap; s_ticks = 0;
    s_deadline = lim ? lim->deadline_us : 0;
    s_sp_base = lim ? lim->sp_base : 0;
    s_sp_limit = lim ? lim->sp_limit : 0;
    if (!s_sp_base) s_sp_base = (uintptr_t)__builtin_frame_address(0);

    PicocInitialize(pc, (int)heap);
    if (PicocPlatformSetExitPoint(pc)) {
        rc = pc->PicocExitValue ? pc->PicocExitValue : 0;
    } else {
        // Pre-include only what nearly every program uses; other standard headers
        // (stdlib.h, string.h, math.h, ctype.h, errno.h, stdbool.h) load on #include.
        // (names must be interned: PicoC's include guard compares string pointers)
        IncludeFile(pc, TableStrRegister(pc, "stdio.h"));
        IncludeFile(pc, TableStrRegister(pc, "stdint.h"));
        IncludeFile(pc, TableStrRegister(pc, "aether.h"));
        PicocParse(pc, "program.c", src, (int)strlen(src), true, false, false, false);
        if (VariableDefined(pc, TableStrRegister(pc, "main"))) PicocCallMain(pc, 0, NULL);
        rc = 0;
    }
    PicocCleanup(pc);
    free(arena);                 // everything the program and PicoC allocated, in one step
    s_arena = NULL; s_free = NULL;
    free(pc);
    free(src);
    s_pc = NULL;
    ae_lang_out_end();
    return rc;
}
