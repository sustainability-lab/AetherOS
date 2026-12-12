// Output-overflow regression test for the language runtimes (device buffer size: 2,560 B).
// Checks that the run footer always survives, and that a program's last lines, the
// budget-stop message and final tracebacks are kept after "[... output truncated ...]".
//
// Build and run (from the repository root):
//   L=src/lang; gcc -O1 -g -fsanitize=address,undefined -w -DNDEBUG -DAETHER_HOST -DAE_EXEC_BUDGET_MS=300 \
//     -Isrc -I$L/mpy -I$L/mpy_cfg tests/test_lang_output_overflow.c $L/aether_python.c $L/aether_c.c \
//     $L/aether_lang_common.c $L/usermod/modaether.c $L/mpy/py/*.c $L/mpy/shared/runtime/gchelper_generic.c \
//     $L/picoc/*.c $L/picoc/cstdlib/*.c -o /tmp/t_ovf -lm
//   ASAN_OPTIONS=detect_stack_use_after_return=0 /tmp/t_ovf
// (ASan's fake stack breaks MicroPython's stack-depth check, which compares addresses of locals.)
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <time.h>
static int64_t now_us(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return (int64_t)t.tv_sec*1000000+t.tv_nsec/1000;}
int64_t esp_timer_get_time(void){return now_us();}
#include "aetheros_engine.h"
#include "lang/aether_lang_dispatch.h"
#define CAP 2560   /* the device's /api/run and serial output buffer */
typedef struct { char* buf; size_t cap, len; } ectx;   /* same semantics as eval_print */
static void eprint(ectx* c, const char* fmt, ...) { if (c->len >= c->cap - 1) return; va_list a; va_start(a, fmt);
  int w = vsnprintf(c->buf + c->len, c->cap - c->len, fmt, a); va_end(a); if (w > 0) c->len += w; if (c->len > c->cap - 1) c->len = c->cap - 1; }
static int pass, fail;
static void check(const char* name, const char* lang, const char* code, const char* must1, const char* must2, int expect_trunc) {
  static char out[CAP]; ectx c = { out, CAP, 0 };
  const char* label = ae_lang_run(lang, code, out, CAP);
  c.len = strlen(out);
  eprint(&c, "\n\xe2\x9c\x93 %s, interpreted on-device in %lld \xc2\xb5s\n", label, 123456LL);
  int footer = strstr(out, "interpreted on-device") != NULL;
  int trunc = strstr(out, "[... output truncated ...]") != NULL;
  int ok = footer && trunc == expect_trunc && (!must1 || strstr(out, must1)) && (!must2 || strstr(out, must2)) && strlen(out) < CAP;
  printf("  [%s] %-46s footer=%d truncated=%d len=%zu\n", ok ? "PASS" : "FAIL", name, footer, trunc, strlen(out));
  if (!ok) { const char* t = out + (strlen(out) > 300 ? strlen(out) - 300 : 0); printf("      ...%s\n", t); }
  ok ? pass++ : fail++;
}
int main(void) {
  printf("output-overflow handling (2,560-byte buffer, budget %d ms)\n", AE_EXEC_BUDGET_MS);
  check("Python flood: last line + footer kept", "python", "for i in range(100000):\n    print('flood', i)\n", "flood 99999", NULL, 1);
  check("C flood: last line + footer kept", "c", "int main() {\n    for (int i = 0; i < 20000; i++) printf(\"line %d\\n\", i);\n    return 0;\n}\n", "line 19999", NULL, 1);
  check("Python endless print: budget error survives", "python", "i = 0\nwhile True:\n    print('spam', i)\n    i += 1\n", "exceeded execution budget", NULL, 1);
  check("C endless print: budget error survives", "c", "int main() {\n    int i = 0;\n    while (1) { printf(\"spam %d\\n\", i); i++; }\n    return 0;\n}\n", "execution budget exceeded", NULL, 1);
  check("Python flood then exception: traceback kept", "python", "for i in range(5000):\n    print('x' * 20, i)\nraise ValueError('final boom')\n", "final boom", NULL, 1);
  check("Aether flood: footer room kept", "aether", "for i in 0..3000 {\n  print(i)\n}\n", NULL, NULL, 1);
  check("short output unchanged", "python", "print('hello')\n", "hello", NULL, 0);
  check("short C output unchanged", "c", "int main() { printf(\"%d\", 42); return 0; }\n", "42", NULL, 0);
  printf("RESULT: %d passed, %d failed\n", pass, fail);
  return fail != 0;
}
