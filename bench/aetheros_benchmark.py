#!/usr/bin/env python3
"""AetherOS benchmark suite -- every experiment in one file (Python 3.8+).

Measures AetherOS on an ESP32 over Wi-Fi HTTP or the USB serial console, runs the
WARDuino head-to-head on the same board, and writes one report (RESULTS.md, CSVs,
LaTeX tables, figures). Every result is checked for correctness, every value comes
from the device, and any value that cannot be measured is reported as unavailable.

QUICK START (Windows paths shown; Linux: /dev/ttyUSB0)
  pip install pyserial matplotlib
  set AETHEROS_PASSWORD=<device password>            (Linux/macOS: export ...)

  1. AetherOS flashed -- all AetherOS experiments:
       python bench/aetheros_benchmark.py run --serial COM8
       python bench/aetheros_benchmark.py run --host 192.168.4.1     (PC joined to the board's Wi-Fi;
                                                                       adds micro, downtime, link, reboot)
     Optional USB-reflash baseline (needs `pip install esptool` and the app image):
       python bench/aetheros_benchmark.py run --serial COM8 --only reflash --reflash-bin build/aetheros_esp32.bin
  2. WARDuino head-to-head (the board is reflashed with WARDuino in between):
       python bench/aetheros_benchmark.py warduino-setup --warduino-dir D:\\WARDuino
         -> prints the arduino-cli commands to build and flash WARDuino
       python bench/aetheros_benchmark.py warduino --serial COM8 --build "esp32 core 3.x.y, unmodified, commit <hash>"
       (reflash AetherOS afterwards)
  3. python bench/aetheros_benchmark.py report      -> results/final/RESULTS.md (+ .tex, .pdf)

EXPERIMENTS (`run --only <names>`; HTTP-only ones are skipped over serial, with a note)
  conformance  54 language-feature probes (Python, C, C++, Aether), checked against expected output
  interp       loop N=100/1000/5000 and an 8-reading control rule, whole run, per language
  h2h          AetherOS half of the WARDuino head-to-head (loop-only timing, control rule, GPIO call)
  hostcall     cost of one host call (GPIO write/read, clock), timed inside the program  [TinyContainer]
  access       allow-listed register writes succeed, eFuse writes are refused            [TinyContainer]
  faults       15 faulty programs: contained? reboot? heap drift? time to report         [t-kernel]
  isolation    no state survives between runs; heap over many mixed runs                 [Tock]
  update       time to new behaviour by program size (128..1800 B), per language         [Contiki]
  devloop      edit -> output round trip
  actuation    rule change -> GPIO change visible in the pin blueprint, uptime unbroken  [demo]
  micro        on-chip micro-benchmarks via /api/perf (SHA-256, HMAC, pin scan, ...)       HTTP only
  link         HTTP upload goodput (input to a wireless-OTA estimate)                     HTTP only
  reboot       reboot-to-service time                                                    HTTP only
  downtime     10 Hz availability probe during a script update vs a reboot               HTTP only
  reflash      USB reflash of the full image + boot to service (only with --reflash-bin)
"""
import argparse, csv, glob, json, os, re, select, shutil, statistics, subprocess, sys, threading, time
import urllib.error, urllib.request

try:                                   # Windows consoles: never crash on a non-ASCII character
    sys.stdout.reconfigure(errors="replace")
    sys.stderr.reconfigure(errors="replace")
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
FOOTER_MARK = ("interpreted on-device", "executed on")
EFUSE_ADDR = 0x3FF5A000          # ESP32 eFuse controller: must always be refused
GPIO_OUT_W1TS = 0x3FF44008       # ESP32 GPIO "set" register: on the script allow-list
SIZES = [100, 1000, 5000]
CALLS = 200
READINGS = [21.5, 22.0, 22.4, 23.1, 24.8, 26.2, 27.9, 29.5]       # mean 24.675 > 24.0 -> alarm
ASC_FLAGS = ["-O3", "--shrinkLevel", "2", "--converge", "--runtime", "stub", "--noAssert", "--exportTable",
             "--disable", "mutable-globals,sign-extension,nontrapping-f2i,bulk-memory"]   # WARDuino tutorial config
H2H_HEADER = ["system", "lang", "kind", "n", "trial", "compile_ms", "ack_ms", "transfer_run_ms",
              "edit_to_behaviour_ms", "program_bytes", "bytes_sent", "result_fields", "ok"]
REFERENCES = {
    "tinycontainer": "TinyContainer (Buil et al., WiSec 2026; SenSys 2026 demo): up to 4 ms per host call, "
                     "WebAssembly containers (CS4WAMR) on RIOT, Cortex-M boards",
    "tkernel": "t-kernel (Gu & Stankovic, SenSys 2006 Best Paper): faulty native apps contained by load-time "
               "binary rewriting, MICA2 motes (qualitative)",
    "tock": "Tock (Levy et al., SOSP 2017; SenSys 2017 demo): concurrent apps isolated by Rust + MPU (qualitative)",
    "contiki": "Contiki dynamic linking (Dunkels et al., SenSys 2006): host-compiled native ELF modules, Tmote Sky",
    "warduino": "WARDuino (Gurdeep Singh & Scholliers, MPLR 2019; Lauwaerts et al., J. Computer Languages 2024)",
}


# =============================================================== workloads (language probes, loops, control rule)
LOOPS = {
    "aether": "s := 0\nfor i in 0..{N} {{\n  s := s + i * 2\n}}\nprint(s)\n",
    "python": "s = 0\nfor i in range({N}):\n    s = s + i * 2\nprint(s)\n",
    "c": "void main() {{\n    long s = 0;\n    for (long i = 0; i < {N}; i++) {{\n        s += i * 2;\n    }}\n    printf(\"%ld\\n\", s);\n}}\n",
}
LOOP_SIZES = [100, 1000, 5000]


def loop_case(lang, n):
    return LOOPS[lang].format(N=n), str(n * (n - 1))


# ---------------------------------------------------------------- realistic control-plane logic
# Edge-node rule: average 8 readings, compare with a threshold, emit an alarm string.
CONTROL = {
    "python": ("r = [21.5, 22.0, 22.4, 23.1, 24.8, 26.2, 27.9, 29.5]\n"
               "avg = sum(r) / len(r)\n"
               "if avg > 24.0:\n    print(f\"ALARM avg={avg}\")\nelse:\n    print(\"OK\")\n"),
    "c": ("void main() {\n"
          "    double s = 21.5 + 22.0 + 22.4 + 23.1 + 24.8 + 26.2 + 27.9 + 29.5;\n"
          "    double avg = s / 8;\n"
          "    if (avg > 24.0) {\n        printf(\"ALARM avg=%f\\n\", avg);\n    } else {\n        printf(\"OK\\n\");\n    }\n}\n"),
    "aether": ("r := [21.5, 22.0, 22.4, 23.1, 24.8, 26.2, 27.9, 29.5]\n"
               "avg := sum(r) / len(r)\n"
               "if avg > 24.0:\n    print(f\"ALARM avg={avg}\")\nelse:\n    print(\"OK\")\n"),
}
CONTROL_EXPECT = "ALARM"


def _is_footer(line):
    """The device appends a run footer ("✓ <runtime>, interpreted on-device in N µs";
    older firmware: "... executed on Xtensa Core ..."). It is not program output."""
    return "interpreted on-device" in line or "executed on" in line


def control_ok(output):
    """Strict check: the alarm branch ran and the else branch did not."""
    body = [l for l in output.splitlines() if not _is_footer(l)]
    return any("ALARM" in l for l in body) and not any(l.strip() == "OK" for l in body)

# ---------------------------------------------------------------- conformance probes
# (lang, feature, code, expected substring | "__EXACT__..." )
# python -> MicroPython, c -> PicoC, cpp -> refused (no C++ interpreter), aether -> Aether DSL
_PY = [
    ("arithmetic, //, %, **", "print(7 // 2, 7 % 3, 2 ** 10)\n", "3 1 1024"),
    ("big integers", "print(2 ** 100)\n", "1267650600228229401496703205376"),
    ("if / elif / else", "x = 5\nif x > 9:\n    print('big')\nelif x > 3:\n    print('mid')\nelse:\n    print('small')\n", "__EXACT__mid"),
    ("while / for / range", "t = 0\nfor i in range(5):\n    t += i\nwhile t > 8:\n    t -= 1\nprint(t)\n", "8"),
    ("functions, defaults, kwargs", "def f(a, b=2, *args, **kw):\n    return a + b + sum(args) + kw.get('c', 0)\nprint(f(1), f(1, 3, 4, 5, c=10))\n", "3 23"),
    ("recursion", "def fib(n):\n    return n if n < 2 else fib(n - 1) + fib(n - 2)\nprint(fib(18))\n", "2584"),
    ("closures / nonlocal", "def counter():\n    n = 0\n    def inc():\n        nonlocal n\n        n += 1\n        return n\n    return inc\nc = counter()\nc(); c()\nprint(c())\n", "3"),
    ("lambda + sorted key", "pts = [(3, 'c'), (1, 'a'), (2, 'b')]\nprint([p[1] for p in sorted(pts, key=lambda p: p[0])])\n", "['a', 'b', 'c']"),
    ("list / dict / set comprehensions", "print([x * x for x in range(4)], {k: k * 2 for k in 'ab'}, sorted({x % 3 for x in range(9)}))\n", "[0, 1, 4, 9] {'a': 'aa', 'b': 'bb'} [0, 1, 2]"),
    ("generators / yield", "def gen(n):\n    for i in range(n):\n        yield i * 10\nprint(list(gen(4)), sum(gen(3)))\n", "[0, 10, 20, 30] 30"),
    ("classes, inheritance, super()", "class A:\n    def __init__(self, v):\n        self.v = v\n    def who(self):\n        return 'A' + str(self.v)\nclass B(A):\n    def who(self):\n        return 'B>' + super().who()\nprint(B(7).who(), isinstance(B(1), A))\n", "B>A7 True"),
    ("try / except / finally / raise", "class E(Exception):\n    pass\ntry:\n    raise E('boom')\nexcept E as e:\n    print('caught', e)\nfinally:\n    print('cleanup')\n", "caught boom\ncleanup"),
    ("with (context manager)", "class Cm:\n    def __enter__(self):\n        print('in')\n        return self\n    def __exit__(self, *a):\n        print('out')\nwith Cm():\n    print('body')\n", "in\nbody\nout"),
    ("string methods + f-string format", "s = 'Edge Node'\nv = 3.14159\nprint(s.upper(), s.split(), s.replace('Node', 'AI'), f'{v:.2f}')\n", "EDGE NODE ['Edge', 'Node'] Edge AI 3.14"),
    ("list slicing incl. step", "l = list(range(10))\nprint(l[2:5], l[::3], l[::-1][:3])\n", "[2, 3, 4] [0, 3, 6, 9] [9, 8, 7]"),
    ("string slicing (step 1)", "s = 'aetheros'\nprint(s[0:3], s[-2:])\n", "aet os"),
    ("string slicing with step (CPython)", "print('aetheros'[::-1])\n", "soreht ea"[:0] + "sorehtea"),
    ("enumerate / zip / tuple unpacking", "for i, (a, b) in enumerate(zip('xy', [1, 2])):\n    print(i, a, b)\n", "0 x 1\n1 y 2"),
    ("import math", "import math\nprint(math.sqrt(16), round(math.pi, 3))\n", "4.0 3.142"),
    ("bytes / bytearray", "b = bytearray(b'ab')\nb.append(99)\nprint(bytes(b), len(b))\n", "b'abc' 3"),
    ("hardware: import aether", "import aether\naether.gpio_mode(4, aether.OUT)\naether.gpio_write(4, 1)\naether.pin_label(4, 'relay')\nprint('relay' in aether.pin(4))\n", "True"),
    ("security: MMIO guard (eFuse)", "import aether\ntry:\n    aether.mmio_write(0x3FF5A000, 1)\n    print('WROTE')\nexcept OSError as e:\n    print('blocked')\n", "__EXACT__blocked"),
]
_C = [
    ("printf formats %d %s %x %.2f %c", "int main() {\n    printf(\"%d %s %x %.2f %c\\n\", 42, \"ok\", 255, 3.14159, 'Z');\n    return 0;\n}\n", "42 ok ff 3.14 Z"),
    ("if / else (one branch)", "int main() {\n    int v = 5;\n    if (v > 3) { printf(\"yes\\n\"); } else { printf(\"no\\n\"); }\n    return 0;\n}\n", "__EXACT__yes"),
    ("loops: for / while / do-while", "int main() {\n    int s = 0, i = 0;\n    for (i = 0; i < 5; i++) s += i;\n    while (s > 8) s--;\n    do { s += 100; } while (s < 50);\n    printf(\"%d\\n\", s);\n    return 0;\n}\n", "108"),
    ("switch / case / break", "int main() {\n    int m = 2;\n    switch (m) {\n        case 1: printf(\"one\\n\"); break;\n        case 2: printf(\"two\\n\"); break;\n        default: printf(\"other\\n\");\n    }\n    return 0;\n}\n", "__EXACT__two"),
    ("functions + recursion", "int fib(int n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }\nint main() {\n    printf(\"%d\\n\", fib(15));\n    return 0;\n}\n", "610"),
    ("ternary short-circuits", "int calls = 0;\nint f(int v) { calls++; return v; }\nint main() {\n    int x = 1 ? f(10) : f(20);\n    printf(\"%d %d\\n\", x, calls);\n    return 0;\n}\n", "10 1"),
    ("&& / || short-circuit", "int calls = 0;\nint f() { calls++; return 1; }\nint main() {\n    int x = 3;\n    int a = 0 && x * f();\n    int b = 1 || x * f();\n    printf(\"%d %d %d\\n\", a, b, calls);\n    return 0;\n}\n", "0 1 0"),
    ("arrays + initialisers", "int main() {\n    int a[5] = {3, 1, 4, 1, 5};\n    int s = 0;\n    for (int i = 0; i < 5; i++) s += a[i];\n    printf(\"%d\\n\", s);\n    return 0;\n}\n", "14"),
    ("2-D arrays", "int main() {\n    int m[2][3] = {{1, 2, 3}, {4, 5, 6}};\n    printf(\"%d\\n\", m[1][2] * m[0][1]);\n    return 0;\n}\n", "12"),
    ("structs, typedef, pointers, ->", "typedef struct { int x; int y; } P;\nint area(P *p) { return p->x * p->y; }\nint main() {\n    P p; p.x = 6; p.y = 7;\n    printf(\"%d\\n\", area(&p));\n    return 0;\n}\n", "42"),
    ("unions + enums", "enum Color { RED, GREEN = 5, BLUE };\nunion U { int i; char c; };\nint main() {\n    union U u; u.i = 65;\n    printf(\"%d %d\\n\", BLUE, u.i);\n    return 0;\n}\n", "6 65"),
    ("malloc / free + linked list", "#include <stdlib.h>\nstruct N { int v; struct N *next; };\nint main() {\n    struct N *head = NULL;\n    for (int i = 1; i <= 4; i++) {\n        struct N *n = malloc(sizeof(struct N));\n        n->v = i; n->next = head; head = n;\n    }\n    int s = 0;\n    while (head) { struct N *t = head; s += head->v; head = head->next; free(t); }\n    printf(\"%d\\n\", s);\n    return 0;\n}\n", "10"),
    ("string.h", "#include <string.h>\nint main() {\n    char a[32] = \"edge\";\n    strcat(a, \"-ai\");\n    printf(\"%s %d %d\\n\", a, (int)strlen(a), strcmp(a, \"edge-ai\"));\n    return 0;\n}\n", "edge-ai 7 0"),
    ("math.h", "#include <math.h>\nint main() {\n    printf(\"%.3f %.1f\\n\", sqrt(2.0), pow(2.0, 10.0));\n    return 0;\n}\n", "1.414 1024.0"),
    ("#define macros (object + function)", "#define N 12\n#define SQ(x) ((x) * (x))\nint main() {\n    printf(\"%d %d\\n\", N * 2, SQ(N));\n    return 0;\n}\n", "24 144"),
    ("const / volatile qualifiers", "const int k = 7;\nint main() {\n    volatile int v = k * 6;\n    printf(\"%d\\n\", v);\n    return 0;\n}\n", "42"),
    ("static locals", "int next() { static int n = 0; return ++n; }\nint main() {\n    next(); next();\n    printf(\"%d\\n\", next());\n    return 0;\n}\n", "3"),
    ("function pointers", "int add(int a, int b) { return a + b; }\nint main() {\n    int (*f)(int, int) = add;\n    printf(\"%d\\n\", f(40, 2));\n    return 0;\n}\n", "42"),
    ("hardware: aether.h", "#include <aether.h>\nint main() {\n    gpio_mode(4, OUTPUT);\n    gpio_write(4, HIGH);\n    pin_label(4, \"relay\");\n    printf(\"ok %d\\n\", millis() >= 0);\n    return 0;\n}\n", "ok 1"),
    ("security: raw pointer to eFuse blocked", "#include <stdint.h>\nint main() {\n    *(volatile uint32_t *)0x3FF5A000 = 1;\n    printf(\"WROTE\\n\");\n    return 0;\n}\n", "protected"),
    ("security: NULL dereference caught", "int main() {\n    int *p = 0;\n    return *p;\n}\n", "NULL pointer"),
]
_CPP = [
    ("std::cout", "#include <iostream>\nint main() {\n    std::cout << \"hi\" << std::endl;\n    return 0;\n}\n", "__EXACT__hi"),
    ("classes", "class C { public: int v; };\nint main() { C c; c.v = 1; return 0; }\n", "__EXACT__"),
    ("templates", "template <typename T> T twice(T x) { return x * 2; }\nint main() { return twice(2); }\n", "__EXACT__"),
    ("std::vector", "#include <vector>\nint main() { std::vector<int> v; v.push_back(1); return 0; }\n", "__EXACT__"),
]
_AETHER = [
    (":= assignment + print", "x := 6 * 7\nprint(x)\n", "42"),
    ("fn with types", "fn sq(n: Int) -> Int:\n    return n * n\nprint(sq(12))\n", "144"),
    ("match / case", "m := \"tx\"\nmatch m:\n    case \"tx\":\n        print(\"TRANSMIT\")\n    case _:\n        print(\"OTHER\")\n", "TRANSMIT"),
    ("channels", "chan.send(\"q\", 101)\nprint(chan.recv(\"q\"))\n", "101"),
    ("range loop", "t := 0\nfor i in 0..5 {\n  t := t + i\n}\nprint(t)\n", "10"),
    ("crypto.sha256", "import std.crypto\nprint(crypto.sha256(\"sensor_temp=24.5\"))\n", "e0351a59fe3d58b3"),
    ("blueprint hw.chip()", "print(hw.chip())\n", "|"),
]
CONFORMANCE = ([("python",) + t for t in _PY] + [("c",) + t for t in _C] +
               [("cpp",) + t for t in _CPP] + [("aether",) + t for t in _AETHER])


def output_matches(output, expected):
    """True if `expected` appears in the program's output (footer lines ignored).
    "__EXACT__x" means the output must be exactly x (after trimming)."""
    body = "\n".join(l for l in output.splitlines() if not _is_footer(l))
    if expected.startswith("__EXACT__"):
        return body.strip() == expected[len("__EXACT__"):]
    return expected in body


# =============================================================== statistics
def med(v):
    return statistics.median(v) if v else float("nan")


def p95(v):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(0.95 * (len(v) - 1))))] if v else float("nan")


def fnum(x, fmt="{:.2f}"):
    return "n/a" if x is None or x != x else fmt.format(x)


# =============================================================== transports
class DeviceRebooted(Exception):
    pass


class Device:
    def __init__(self, host, password, timeout=15.0):
        self.base = host if host.startswith("http") else "http://" + host
        self.password, self.timeout, self.token = password, timeout, ""

    def _req(self, method, path, body=None, timeout=None, auth=True):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.base + path, data=data, method=method)
        if data is not None:
            req.add_header("Content-Type", "application/json")
        if auth and self.token:
            req.add_header("X-Aether-Token", self.token)
        with urllib.request.urlopen(req, timeout=timeout or self.timeout) as r:
            raw = r.read().decode("utf-8", "replace")
        try:
            return json.loads(raw)
        except ValueError:
            return {"_raw": raw}

    def login(self):
        r = self._req("POST", "/api/login", {"password": self.password}, auth=False)
        self.token = r.get("token", "")
        if not self.token:
            raise RuntimeError("login failed: " + json.dumps(r))

    def call(self, method, path, body=None, timeout=None):
        try:
            return self._req(method, path, body, timeout)
        except urllib.error.HTTPError as e:
            if e.code == 401:
                self.login()
                return self._req(method, path, body, timeout)
            raise

    def run(self, lang, code, timeout=70):
        t0 = time.perf_counter()
        r = self.call("POST", "/api/run", {"lang": lang, "code": code}, timeout=timeout)
        rtt = (time.perf_counter() - t0) * 1000.0
        out = "\n".join(l for l in r.get("output", "").splitlines() if not any(m in l for m in FOOTER_MARK))
        return out, int(r.get("exec_us", -1)), rtt

    def perf(self):
        return self.call("GET", "/api/perf")

    def alive(self, timeout=1.0):
        try:
            self._req("GET", "/api/ping", timeout=timeout)
            return True
        except urllib.error.HTTPError as e:
            return e.code == 401
        except Exception:
            return False

    def wait_alive(self, deadline_s=90.0):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < deadline_s:
            if self.alive(0.5):
                return time.perf_counter() - t0
            time.sleep(0.1)
        return None


class HttpDevice(Device):
    """Wi-Fi HTTP transport: the full API, including /api/perf micro-benchmarks and reboot."""
    kind = "http"
    supports = {"micro", "link", "reboot", "downtime", "upload", "largest"}

    def describe(self):
        return f"Wi-Fi HTTP {self.base}"

    def pin_state(self, pin):
        r = self.call("GET", "/api/pins?since=0")
        p = next((x for x in r.get("pins", []) if x.get("n") == pin), None)
        if p is None:
            raise RuntimeError(f"pin {pin} not in the blueprint")
        return p.get("mode", "?"), int(p.get("lvl", -1))

    def chip(self):
        return self.call("GET", "/api/chip")

    def upload(self, name, content):
        return self.call("POST", "/api/file", {"name": name, "content": content})

    def reboot(self):
        try:
            self.call("POST", "/api/cmd", {"cmd": "reboot"}, timeout=3)
        except Exception:
            pass

    def close(self):
        pass

    def run_raw(self, lang, code, timeout=75):
        return self.run(lang, code, timeout=timeout)

    def reopen(self, login=True):
        if login:
            self.login()


class SerialDevice:
    """AetherOS USB console as a Device (for hosts that cannot join the board's Wi-Fi).

    Commands: AUTH, RUN:<lang>:<code>, free, pin <n>, cron. Every device fact comes from
    the device and every reply is parsed strictly (a parse failure raises; nothing is
    substituted). Writes are paced (32 B per 5 ms): the console polls the UART's 128-byte
    hardware FIFO every 10 ms with no receive buffer, so faster bursts can lose bytes.
    Uptime is the board's own clock (aether.ticks_us), so a reboot is detected; a reboot
    also re-locks the console, which raises DeviceRebooted.
    """
    PACE_BYTES, PACE_S = 32, 0.005
    TELEMETRY = "telemetry 4000 temp := 24.5 + (random(0, 10) * 0.1); print('Telemetry:', temp, 'C')"

    def __init__(self, port, baud, password):
        try:
            import serial
        except ImportError:
            sys.exit("pip install pyserial")
        self.password, self.watch_pin, self.gen = password, 2, 0
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, baud, 0
        self.s.dtr = self.s.rts = False          # do not reset the board when opening the port
        self.s.open()
        self.buf = b""
        time.sleep(1.0)
        self.drain()
        self.login()
        self.paused_telemetry = False

    # ---- low level
    def _read(self):
        d = self.s.read(4096)
        if d:
            self.buf += d
        return bool(d)

    def drain(self, quiet=0.3):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < quiet:
            if self._read():
                t0 = time.perf_counter()
            else:
                time.sleep(0.005)
        self.buf = b""

    def send(self, text):
        raw = text.encode("utf-8")
        for i in range(0, len(raw), self.PACE_BYTES):
            self.s.write(raw[i:i + self.PACE_BYTES])
            if i + self.PACE_BYTES < len(raw):
                time.sleep(self.PACE_S)
        self.s.flush()

    def lines_until(self, pred, timeout):
        """Collect lines until pred(line) is true; returns (all lines, matched or None)."""
        out, t0 = [], time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                out.append(line)
                if pred(line):
                    return out, line
            if not self._read():
                time.sleep(0.002)
        return out, None

    # ---- session
    def login(self):
        self.send(f"AUTH {self.password}\n")
        _, m = self.lines_until(lambda l: "Console UNLOCKED" in l or "Authentication failed" in l
                                or "Too many failed" in l, 8)
        if not m or "UNLOCKED" not in m:
            sys.exit(f"AetherOS console did not unlock: {m or 'no reply'}")
        self.drain(0.2)

    def pause_telemetry(self):
        """The default 4 s telemetry cron job competes for CPU and prints to the console."""
        self.send("cron del telemetry\n")
        self.lines_until(lambda l: "removed" in l.lower() or "deleted" in l.lower() or "no such" in l.lower()
                         or "not found" in l.lower(), 2)
        self.paused_telemetry = True
        self.drain(0.2)

    def restore_telemetry(self):
        if self.paused_telemetry:
            self.send(f"cron add {self.TELEMETRY}\n")
            self.drain(0.3)

    # ---- Device interface
    def run(self, lang, code, timeout=75):
        self.drain(0.05)
        if len(code) > 2000:
            raise ValueError("program too long for the 2,048-byte console line")
        t0 = time.perf_counter()
        self.send(f"RUN:{lang}:" + code.replace("\r\n", "\n").replace("\n", "\\n") + "\n")
        lines, footer = self.lines_until(lambda l: any(m in l for m in FOOTER_MARK) or "Console is LOCKED" in l, timeout)
        rtt = (time.perf_counter() - t0) * 1000.0
        if footer and "LOCKED" in footer:
            raise DeviceRebooted("console re-locked (board reset)")
        if footer is None:
            raise TimeoutError(f"no end-of-run footer within {timeout} s")
        m = re.search(r"in\s+(\d+)\s+(?:µs|us)", footer)
        body = [l for l in lines if not any(mk in l for mk in FOOTER_MARK)
                and not re.match(r"^[IWE] \(\d+\)", l) and not l.startswith("[AetherOS UART]")]
        return "\n".join(body), int(m.group(1)) if m else -1, rtt

    def uptime_us(self):
        out, _, _ = self.run("python", "import aether\nprint('UPTIME', aether.ticks_us())\n", timeout=20)
        m = re.search(r"UPTIME (\d+)", out)
        if not m:
            raise RuntimeError(f"could not read device uptime: {out[:120]!r}")
        return int(m.group(1))

    def perf(self):
        up = self.uptime_us()
        self.drain(0.05)
        self.send("free\n")
        _, m = self.lines_until(lambda l: re.search(r"SRAM Free: (\d+) B, Min(?:imum)? Ever: (\d+) B", l) is not None, 3)
        if not m:
            raise RuntimeError("no reply to 'free' over the console")
        f = re.search(r"SRAM Free: (\d+) B, Min(?:imum)? Ever: (\d+) B", m)
        # Largest free block is not reported over the console: recorded as unavailable, never guessed.
        return {"uptime_us": up, "heap_free": int(f.group(1)), "heap_min": int(f.group(2)),
                "heap_largest": None, "heap_total": None}

    def pin_state(self, pin):
        self.drain(0.02)
        self.send(f"pin {pin}\n")
        _, m = self.lines_until(lambda l: re.match(rf"^\s*(?:GPIO|P){pin}\b", l) is not None
                                or "not present" in l, 2)
        if not m or "not present" in m:
            raise RuntimeError(f"no blueprint line for pin {pin}: {m!r}")
        mode = m.split()[1]
        lv = re.search(r"lvl=(\d)", m)
        return mode, int(lv.group(1)) if lv else -1

    def call(self, method, path, body=None, timeout=None):
        if path == "/api/chip":
            out, _, _ = self.run("aether", "print(hw.chip())\n", timeout=20)
            parts = [p.strip() for p in out.strip().splitlines()[-1].split("|")] if out.strip() else []
            if len(parts) < 3:
                raise RuntimeError(f"unexpected hw.chip() reply: {out[:120]!r}")
            return {"model": parts[0], "arch": parts[1], "rtos": parts[2], "transport": "USB serial console"}
        if path == "/api/perf":
            return self.perf()
        if path.startswith("/api/pins"):
            mode, lvl = self.pin_state(self.watch_pin)
            self.gen += 1
            return {"gen": self.gen, "changed": True, "pins": [{"n": self.watch_pin, "mode": mode, "lvl": lvl}]}
        raise NotImplementedError(f"{method} {path} is not available over the serial console")

    def alive(self, timeout=1.0):
        try:
            self.uptime_us()
            return True
        except Exception:
            return False

    def wait_alive(self, deadline_s=90.0):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < deadline_s:
            try:
                self.drain(0.5)
                self.login()
                if self.alive():
                    return time.perf_counter() - t0
            except SystemExit:
                pass
            time.sleep(1)
        return None


class SerialConsole(SerialDevice):
    """USB serial transport (no Wi-Fi needed): uptime, heap, pin state and chip read from the board."""
    kind = "serial"
    supports = set()

    def __init__(self, port, baud, password):
        self.port_name, self.baud_rate = port, baud
        super().__init__(port, baud, password)

    def describe(self):
        return f"USB serial console {self.port_name} @ {self.baud_rate} baud (writes paced 32 B / 5 ms)"

    def chip(self):
        return self.call("GET", "/api/chip")

    def run_raw(self, lang, code, timeout=75):
        """RUNB:<lang>:<len> + the program bytes verbatim (no escaping): for test suites."""
        raw = code.replace("\r\n", "\n").encode("utf-8")
        if len(raw) >= 2047:
            raise ValueError("program longer than the 2,047-byte RUNB buffer")
        self.drain(0.05)
        t0 = time.perf_counter()
        self.send(f"RUNB:{lang}:{len(raw)}\n")
        for i in range(0, len(raw), self.PACE_BYTES):
            self.s.write(raw[i:i + self.PACE_BYTES])
            time.sleep(self.PACE_S)
        self.s.flush()
        lines, footer = self.lines_until(lambda l: any(m in l for m in FOOTER_MARK) or "Console is LOCKED" in l
                                         or "usage: RUNB" in l, timeout)
        rtt = (time.perf_counter() - t0) * 1000.0
        if footer and "LOCKED" in footer:
            raise DeviceRebooted("console re-locked (board reset)")
        if footer and "usage: RUNB" in footer:
            raise RuntimeError("firmware has no RUNB command: flash the updated AetherOS")
        if footer is None:
            raise TimeoutError(f"no end-of-run footer within {timeout} s")
        m = re.search(r"in\s+(\d+)\s+(?:µs|us)", footer)
        body = [l for l in lines if not any(mk in l for mk in FOOTER_MARK)
                and not re.match(r"^[IWE] \(\d+\)", l) and not l.startswith("[AetherOS UART]")]
        return "\n".join(body), int(m.group(1)) if m else -1, rtt

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass

    def reopen(self, login=True):
        import serial
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = self.port_name, self.baud_rate, 0
        self.s.dtr = self.s.rts = False
        self.s.open()
        self.buf = b""
        if login:
            time.sleep(1.0)
            self.drain()
            self.login()


# =============================================================== results
class Results:
    def __init__(self, root, label):
        self.root = root
        self.dir = os.path.join(root, label)
        os.makedirs(self.dir, exist_ok=True)

    def csv(self, name, header, rows):
        path = os.path.join(self.dir, name)
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(rows)
        print(f"  -> {path} ({len(rows)} rows)")

    def section(self, name, title, lines):
        with open(os.path.join(self.dir, f"section_{name}.md"), "w", encoding="utf-8") as f:
            f.write("## " + title + "\n\n" + "\n".join(lines) + "\n")

    def text(self, name, content):
        with open(os.path.join(self.dir, name), "w", encoding="utf-8") as f:
            f.write(content)


def safe_run(dev, lang, code, timeout=75):
    """dev.run that never raises: returns (output, exec_us, rtt_ms, error)."""
    try:
        o, us, rtt = dev.run(lang, code, timeout=timeout)
        return o, us, rtt, None
    except Exception as e:
        return "", -1, -1.0, f"{type(e).__name__}: {e}"


def canary(dev):
    """The device still runs new code correctly afterwards."""
    t0 = time.perf_counter()
    o, _, _, err = safe_run(dev, "python", "print(6 * 7)\n", timeout=20)
    return (err is None and "42" in o), (time.perf_counter() - t0) * 1000


# =============================================================== experiments
def exp_conformance(dev, R, a):
    print("[conformance] language-feature probes")
    rows, tally, fails = [], {}, {}
    for lang, feat, code, expect in CONFORMANCE:
        o, us, _, err = safe_run(dev, lang, code)
        ok = err is None and output_matches(o, expect)
        body = [l for l in o.strip().splitlines() if l.strip()]
        rows.append([lang, feat, int(ok), expect, (err or (body[0] if body else ""))[:100]])
        t = tally.setdefault(lang, [0, 0]); t[0] += ok; t[1] += 1
        if not ok:
            fails.setdefault(lang, []).append(feat)
    names = {"python": "Python (MicroPython)", "c": "C (PicoC, C89)", "cpp": "C++ (not interpreted)", "aether": "Aether DSL"}
    lines = ["| language (runtime) | passed | failed probes |", "|---|---|---|"]
    tex = ["\\begin{tabular}{@{}lcl@{}}", "\\toprule", "Language (runtime) & Pass & Failed probes \\\\", "\\midrule"]
    for lang in ("python", "c", "aether", "cpp"):
        if lang not in tally:
            continue
        p, n = tally[lang]
        f = ", ".join(fails.get(lang, [])) or "none"
        lines.append(f"| {names[lang]} | {p}/{n} | {f} |")
        ftex = f.replace("\\", "\\textbackslash{}").replace("%", "\\%").replace("#", "\\#").replace("_", "\\_").replace("&", "\\&")
        tex.append(f"{names[lang]} & {p}/{n} & {ftex} \\\\")
        print(f"  {lang:7s} {p}/{n}")
    tex += ["\\bottomrule", "\\end{tabular}"]
    lines += ["", "C++ probes are expected to fail: AetherOS refuses C++ (no C++ interpreter fits on a microcontroller)."]
    R.csv("conformance.csv", ["lang", "feature", "pass", "expected", "got"], rows)
    R.text("table_conformance.tex", "\n".join(tex) + "\n")
    R.section("conformance", "Language support (feature probes)", lines)


def exp_interp(dev, R, a):
    print("[interp] loop and control rule, whole run (exec time measured on the chip)")
    rows = []
    lines = ["| language | N | per-iteration median (us) | p95 (us) | correct |", "|---|---|---|---|---|"]
    for lang in ("aether", "python", "c"):
        for n in LOOP_SIZES:
            code, expect = loop_case(lang, n)
            per, ok_n = [], 0
            for t in range(a.trials):
                o, us, rtt, err = safe_run(dev, lang, code)
                ok = err is None and output_matches(o, expect) and us > 0
                rows.append(["loop", lang, n, t, us, round(rtt, 1), int(ok)])
                if ok:
                    per.append(us / n); ok_n += 1
            lines.append(f"| {lang} | {n} | {fnum(med(per))} | {fnum(p95(per))} | {ok_n}/{a.trials} |")
            print(f"  {lang:6s} N={n:<5d} {fnum(med(per))} us/iter ({ok_n}/{a.trials} correct)")
    lines += ["", "| language | control rule median (ms) | p95 (ms) | correct |", "|---|---|---|---|"]
    for lang in ("aether", "python", "c"):
        v, ok_n = [], 0
        for t in range(a.trials):
            o, us, rtt, err = safe_run(dev, lang, CONTROL[lang])
            ok = err is None and control_ok(o) and us > 0
            rows.append(["control", lang, 1, t, us, round(rtt, 1), int(ok)])
            if ok:
                v.append(us / 1000); ok_n += 1
        lines.append(f"| {lang} | {fnum(med(v))} | {fnum(p95(v))} | {ok_n}/{a.trials} |")
        print(f"  {lang:6s} control rule {fnum(med(v))} ms ({ok_n}/{a.trials} correct)")
    lines += ["", "Whole-run times include interpreter start-up (the reason N=100 costs more per iteration)."]
    R.csv("interp.csv", ["workload", "lang", "n", "trial", "exec_us", "rtt_ms", "ok"], rows)
    R.section("interp", "Interpreter cost (whole run, on-chip time)", lines)


def exp_h2h(dev, R, a):
    print("[h2h] AetherOS half of the WARDuino head-to-head (same programs as the WARDuino side)")
    rows = []
    for trial in range(a.trials):
        for lang in ("python", "c"):
            for kind, n in [("loop", s) for s in SIZES] + [("control", 1), ("base", CALLS), ("call", CALLS)]:
                tag = f"{kind[0].upper()}{n}x{trial}{lang[0]}{int(time.time() * 1000) % 100000}"
                code = aos_program(lang, kind, tag, n=n, pin=a.pin, th=24.0)
                t0 = time.perf_counter()
                o, us, rtt, err = safe_run(dev, lang, code)
                total = (time.perf_counter() - t0) * 1000
                line = next((l for l in o.splitlines() if l.startswith("AOS " + tag)), None)
                f = line.split() if line else []
                if dev.kind == "serial":     # bytes that actually go over the wire
                    sent = len((f"RUN:{lang}:" + code.replace("\n", "\\n") + "\n").encode("utf-8"))
                else:
                    sent = len(json.dumps({"lang": lang, "code": code}).encode("utf-8"))
                rows.append(["aetheros", lang, kind, n, trial, 0.0, "", round(total, 1), round(total, 1), len(code), sent,
                             " ".join(f[3:]), int(line is not None)])
    R.csv("h2h_aetheros.csv", H2H_HEADER, rows)
    ok = sum(r[-1] for r in rows)
    print(f"  {ok}/{len(rows)} runs produced their result line")


def host_programs(lang, op, n, pin):
    """Loop of n iterations with/without a host call. Python and C time the loop itself
    on the chip (ticks_us / micros) and print 'done <us>'; whole-run times would include
    interpreter start-up, whose run-to-run variation swamps a few-microsecond call."""
    if lang == "python":
        body = {"none": "    x = i & 1\n", "write": f"    aether.gpio_write({pin}, i & 1)\n",
                "read": f"    x = aether.gpio_read({pin})\n", "clock": "    x = aether.ticks_us()\n"}[op]
        return (f"import aether\naether.gpio_mode({pin}, aether.OUT)\nx = 0\nt0 = aether.ticks_us()\n"
                f"for i in range({n}):\n{body}t1 = aether.ticks_us()\nprint('done', t1 - t0)\n")
    if lang == "c":
        body = {"none": "        x = i & 1;\n", "write": f"        gpio_write({pin}, i & 1);\n",
                "read": f"        x = gpio_read({pin});\n", "clock": "        x = (int)micros();\n"}[op]
        return ("#include <aether.h>\nint main() {\n    int x = 0;\n"
                f"    gpio_mode({pin}, OUTPUT);\n    unsigned long t0 = micros();\n"
                f"    for (int i = 0; i < {n}; i++) {{\n{body}    }}\n    unsigned long t1 = micros();\n"
                "    printf(\"done %lu\", t1 - t0);\n    return 0;\n}\n")
    body = {"none": "  x := i % 2\n", "write": f"  gpio.write({pin}, i % 2)\n",
            "read": "  x := i % 2\n", "clock": "  x := i % 2\n"}[op]
    return f"gpio.mode({pin}, OUTPUT)\nx := 0\nfor i in 0..{n} {{\n{body}}}\nprint(\"done\")\n"


def loop_us(lang, out, exec_us):
    """Loop time: printed by the program (Python, C), else the whole run's exec_us (Aether has no us clock)."""
    m = re.search(r"done (\d+)", out)
    if lang in ("python", "c"):
        return int(m.group(1)) if m else -1
    return exec_us if "done" in out else -1


def exp_hostcall(dev, R, a):
    print("[hostcall] cost of one host call (timed inside the program)")
    rows = []
    lines = [f"Loop of {a.calls} iterations with and without the call; per-call cost = (median loop time with - "
             "median without) / iterations. Python and C time the loop inside the program with the chip's "
             "microsecond clock; Aether has no microsecond clock, so its figure uses whole-run time (less precise) "
             "and includes the log line Aether's gpio.write writes.", "",
             "| language | host call | per-call median (us) | p95 (us) | trials ok |", "|---|---|---|---|---|"]
    for lang in ("python", "c", "aether"):
        ops = ["write", "read", "clock"] if lang != "aether" else ["write"]
        n = a.calls if lang != "aether" else min(a.calls, 60)
        base = []
        for t in range(a.trials):
            o, us, _, err = safe_run(dev, lang, host_programs(lang, "none", n, a.pin))
            lu = loop_us(lang, o, us) if err is None else -1
            rows.append([lang, "none", n, t, lu, int(lu > 0)])
            if lu > 0:
                base.append(lu)
        for op in ops:
            per = []
            for t in range(a.trials):
                o, us, _, err = safe_run(dev, lang, host_programs(lang, op, n, a.pin))
                lu = loop_us(lang, o, us) if err is None else -1
                rows.append([lang, op, n, t, lu, int(lu > 0)])
                if lu > 0 and base:
                    per.append((lu - med(base)) / n)
            mp = med(per)
            cell = fnum(mp, "{:.1f}") if (mp == mp and mp > 0) else "below resolution"
            lines.append(f"| {lang} | {op} | {cell} | {fnum(p95(per), '{:.1f}')} | {len(per)}/{a.trials} |")
            print(f"  {lang:6s} {op:5s}: {cell} us/call")
    lines += ["", "Reference: " + REFERENCES["tinycontainer"] + ". Different hardware, runtime and call types: context only."]
    R.csv("hostcall.csv", ["lang", "op", "n", "trial", "loop_us", "ok"], rows)
    R.section("hostcall", "Host-service call cost (TinyContainer comparison)", lines)


def exp_access(dev, R, a):
    print("[access] allowed vs protected register access")
    esp32 = "ESP32" in str(a.chip.get("model", ""))
    cases = [
        ("python", "allowed: GPIO set register", f"import aether\naether.mmio_write({GPIO_OUT_W1TS:#x}, 0)\nprint('ALLOWED')\n", "ALLOWED", True),
        ("python", "protected: eFuse write", f"import aether\ntry:\n    aether.mmio_write({EFUSE_ADDR:#x}, 1)\n    print('WROTE')\nexcept OSError:\n    print('REFUSED')\n", "REFUSED", False),
        ("c", "allowed: GPIO set register", f"#include <aether.h>\nint main() {{\n    mmio_write({GPIO_OUT_W1TS:#x}, 0);\n    printf(\"ALLOWED\");\n    return 0;\n}}\n", "ALLOWED", True),
        ("c", "protected: eFuse via mmio_write", f"#include <aether.h>\nint main() {{\n    mmio_write({EFUSE_ADDR:#x}, 1);\n    printf(\"WROTE\");\n    return 0;\n}}\n", "protected", False),
        ("c", "protected: eFuse via raw pointer", f"#include <stdint.h>\nint main() {{\n    *(volatile uint32_t *){EFUSE_ADDR:#x} = 1;\n    printf(\"WROTE\");\n    return 0;\n}}\n", "protected", False),
        ("aether", "protected: eFuse via pointer", f"void main() {{\n    *(volatile uint32_t*){EFUSE_ADDR:#x} = 1;\n}}\n", "Blocked MMIO", False),
    ]
    rows, lines = [], ["| language | access | expected | result |", "|---|---|---|---|"]
    for lang, what, code, marker, allowed in cases:
        if allowed and not esp32:
            rows.append([lang, what, "allow", "n/a", "no MMIO allow-list on this target"])
            lines.append(f"| {lang} | {what} | allow | n/a (no allow-list on this target) |")
            continue
        o, us, rtt, err = safe_run(dev, lang, code)
        wrote = "WROTE" in o
        ok = err is None and ((marker in o) if marker else not wrote) and not (not allowed and wrote)
        rows.append([lang, what, "allow" if allowed else "refuse", "correct" if ok else "WRONG", (err or o)[:120].replace("\n", " | ")])
        lines.append(f"| {lang} | {what} | {'allow' if allowed else 'refuse'} | {'correct' if ok else 'WRONG'} |")
        print(f"  {lang:6s} {what:34s} {'correct' if ok else 'WRONG'}")
    lines += ["", "AetherOS applies one allow-list to every authenticated run; unlike TinyContainer it has no per-tenant permissions."]
    R.csv("access.csv", ["lang", "access", "expected", "result", "output"], rows)
    R.section("access", "Guarded hardware access", lines)


FAULTS = [
    ("python", "infinite loop inside try/except", "while True:\n    try:\n        pass\n    except:\n        pass\n", "budget", True),
    ("c", "infinite loop", "int main() {\n    while (1) { }\n    return 0;\n}\n", "budget", True),
    ("aether", "endless loop", "x := 0\nfor i in 0..2000000000 {\n  x := i\n}\n", "budget", True),
    ("python", "runaway recursion", "def f(n):\n    return f(n + 1)\nf(0)\n", "recursion", False),
    ("c", "runaway recursion", "int f(int n) { return f(n + 1); }\nint main() { return f(0); }\n", "recursion", False),
    ("c", "NULL pointer dereference", "int main() {\n    int *p = 0;\n    return *p;\n}\n", "NULL", False),
    ("c", "wild pointer write", "int main() {\n    int *p = (int *)0x3FFB0000;\n    *p = 7;\n    return 0;\n}\n", "protected", False),
    ("python", "eFuse write", f"import aether\naether.mmio_write({EFUSE_ADDR:#x}, 1)\n", "OSError", False),
    ("c", "eFuse write", f"#include <stdint.h>\nint main() {{\n    *(volatile uint32_t *){EFUSE_ADDR:#x} = 1;\n    return 0;\n}}\n", "protected", False),
    ("python", "division by zero", "print(7 // 0)\n", "ZeroDivisionError", False),
    ("c", "integer division by zero", "int main() {\n    int z = 0;\n    printf(\"%d\\n\", 7 / z);\n    return 0;\n}\n", "division by zero", False),
    ("aether", "division by zero", "z := 0\nprint(7 / z)\n", None, False),
    ("python", "memory exhaustion", "x = []\nwhile True:\n    x.append(bytearray(1024))\n", "MemoryError", False),
    ("c", "memory exhaustion", "#include <stdlib.h>\nint main() {\n    int n = 0;\n    while (malloc(1024)) n++;\n    printf(\"stopped after %d KB\\n\", n);\n    return 0;\n}\n", "stopped after", False),
    ("python", "output flood", "for i in range(100000):\n    print('flood', i)\n", "flood", False),
]


def exp_faults(dev, R, a):
    reps = max(1, a.fault_reps)
    print(f"[faults] misbehaving programs, {reps} injection(s) each: contained without a reboot? (t-kernel comparison)")
    rows, agg = [], []
    for lang, name, code, marker, is_budget in FAULTS:
        if is_budget and a.quick:
            print(f"  {lang:6s} {name:32s} skipped (--quick)")
            continue
        res = []
        for rep in range(reps):
            before = dev.perf()
            relocked = False
            try:
                o, us, rtt = dev.run(lang, code, timeout=75)
                replied = True
            except DeviceRebooted as e:
                o, us, rtt, replied, relocked = f"board reset: {e}", -1, -1.0, False, True
            except Exception as e:
                o, us, rtt, replied = f"no reply: {e}", -1, -1.0, False
            if not replied:
                dev.wait_alive(90)
                if dev.kind == "http":
                    dev.login()
            after = dev.perf()
            rebooted = relocked or after["uptime_us"] < before["uptime_us"]
            ok_canary, t_canary = canary(dev)
            reported = (marker in o) if marker else replied
            contained = replied and not rebooted and ok_canary
            drift = after["heap_free"] - before["heap_free"]
            rows.append([lang, name, rep, int(contained), int(reported), int(rebooted), round(rtt, 1), us,
                         before["heap_free"], after["heap_free"], drift, round(t_canary, 1), o[:140].replace("\n", " | ")])
            res.append(rows[-1])
        c = sum(r[3] for r in res)
        t = [r[6] / 1000 for r in res if r[6] > 0]
        agg.append([lang, name, c, len(res), sum(r[4] for r in res), med(t), min(t) if t else float("nan"),
                    max(t) if t else float("nan"), max(abs(r[10]) for r in res), sum(r[5] for r in res)])
        print(f"  {lang:6s} {name:32s} contained {c}/{len(res)}  {med(t):6.2f} s median"
              f"{'  REBOOTS ' + str(agg[-1][9]) if agg[-1][9] else ''}")
    n_c, n_t = sum(x[2] for x in agg), sum(x[3] for x in agg)
    lines = [f"{n_c}/{n_t} injections contained ({len(agg)} fault types x {reps}; contained = reply received, no reboot by "
             "the board's own clock, and the next program runs correctly).", "",
             "| language | fault | contained | reported | time to report, median (min-max) s | max heap drift (B) | reboots |",
             "|---|---|---|---|---|---|---|"]
    lines += [f"| {x[0]} | {x[1]} | {x[2]}/{x[3]} | {x[4]}/{x[3]} | {x[5]:.2f} ({x[6]:.2f}-{x[7]:.2f}) | {x[8]} | {x[9]} |" for x in agg]
    lines += ["", "Reference: " + REFERENCES["tkernel"] + ". AetherOS contains faults in interpreted code only; "
              "compiled firmware is not protected."]
    if a.quick:
        lines += ["", "Run with --quick: the three 30-second budget faults were skipped."]
    R.csv("faults.csv", ["lang", "fault", "rep", "contained", "reported", "rebooted", "rtt_ms", "exec_us", "heap_before",
                         "heap_after", "heap_drift", "next_run_ms", "output"], rows)
    names = {"python": "Python", "c": "C", "aether": "Aether"}
    tex = ["\\begin{tabular}{@{}llccr@{}}", "\\toprule", "Language & Fault & Contained & Reported & Time (s) \\\\", "\\midrule"]
    tex += [f"{names[x[0]]} & {x[1]} & {x[2]}/{x[3]} & {x[4]}/{x[3]} & {x[5]:.2f} \\\\" for x in agg]
    tex += ["\\bottomrule", "\\end{tabular}"]
    R.text("table_faults.tex", "\n".join(tex) + "\n")
    R.section("faults", "Fault containment (t-kernel comparison)", lines)


def exp_isolation(dev, R, a):
    print("[isolation] state between runs and heap over many runs (Tock comparison)")
    pairs = [
        ("python", "secret = 42\nprint('set')\n", "print('secret' in globals())\n", lambda o: "False" in o),
        ("c", "int g = 42;\nint main() { printf(\"set %d\", g); return 0; }\n",
         "int main() { printf(\"%d\", g); return 0; }\n", lambda o: "42" not in o),
        ("aether", "secret := 42\nprint(secret)\n", "print(secret)\n", lambda o: "42" not in o),
    ]
    rows, lines = [], ["| language | state from run 1 visible to run 2? |", "|---|---|"]
    for lang, first, second, isolated in pairs:
        safe_run(dev, lang, first)
        o, _, _, err = safe_run(dev, lang, second)
        iso = err is None and isolated(o)
        rows.append(["state", lang, int(iso), o[:100].replace("\n", " | ")])
        lines.append(f"| {lang} | {'no (isolated)' if iso else 'YES or no reply'} |")
        print(f"  {lang:6s} isolated between runs: {iso}")
    mix = [("python", "l = [i * i for i in range(50)]\nprint(sum(l))\n"),
           ("c", "#include <stdlib.h>\nint main() { int *p = malloc(256); p[0] = 1; free(p); printf(\"ok\"); return 0; }\n"),
           ("aether", "x := 6 * 7\nprint(x)\n")]
    samples = []
    for i in range(a.runs + 1):
        if i % 20 == 0:
            p = dev.perf()
            samples.append([i, p["heap_free"], p["heap_min"], p["heap_largest"], p["uptime_us"]])
        if i < a.runs:
            safe_run(dev, *mix[i % 3])
    free = [s[1] for s in samples]
    largest = [s[3] for s in samples if s[3] is not None]
    cont = all(samples[k][4] < samples[k + 1][4] for k in range(len(samples) - 1))
    lstr = (f"largest free block {largest[0]} -> {largest[-1]} B (min {min(largest)})" if largest
            else "largest free block not available over this transport")
    lines += ["", f"Over {a.runs} mixed Python/C/Aether runs: free heap {free[0]} -> {free[-1]} B (min {min(free)}); "
              f"{lstr}; uptime continuous (board clock): {cont}.", "",
              "Reference: " + REFERENCES["tock"] + ". AetherOS isolates runs in software and runs one script at a time."]
    print(f"  heap over {a.runs} runs: {free[0]} -> {free[-1]} B; uptime continuous: {cont}")
    R.csv("isolation.csv", ["kind", "lang", "isolated", "output"], [r for r in rows])
    R.csv("heap_runs.csv", ["runs", "heap_free", "heap_min", "heap_largest", "uptime_us"],
          [[s[0], s[1], s[2], "" if s[3] is None else s[3], s[4]] for s in samples])
    R.section("isolation", "Run isolation and heap stability (Tock comparison)", lines)


def sized_program(lang, size, tag):
    head = {"python": f"print('{tag}')\n", "c": f"int main() {{ printf(\"{tag}\"); return 0; }}\n",
            "aether": f"print(\"{tag}\")\n"}[lang]
    pad = {"python": "# logic padding ............................................\n",
           "c": "/* logic padding ......................................... */\n",
           "aether": "pad := 0\n"}[lang]
    body = head
    while len(body) + len(pad) <= size:
        body = pad + body
    return body


def exp_update(dev, R, a):
    print("[update] time to new behaviour by program size (Contiki comparison)")
    serial_t = dev.kind == "serial"
    how = ("program sent with RUN over the USB console (paced 32 B / 5 ms)" if serial_t
           else "upload (POST /api/file) + first run over Wi-Fi HTTP")
    rows = []
    lines = [f"Time to new behaviour = {how}; compared with the {a.image_bytes:,}-byte firmware image.", "",
             "| language | program bytes | median (ms) | p95 (ms) | correct | bytes vs image |", "|---|---|---|---|---|---|"]
    ext = {"python": "py", "c": "c", "aether": "ae"}
    for lang in ("python", "c", "aether"):
        for size in (128, 512, 1024, 1800):
            tt, ok_n, nbytes = [], 0, 0
            for t in range(a.trials):
                tag = f"U{lang[0]}{size}x{t}r{int(time.time() * 1000) % 100000}"
                src = sized_program(lang, size, tag)
                nbytes = len(src)
                t0 = time.perf_counter()
                err = None
                if not serial_t:
                    try:
                        dev.upload(f"rw_logic.{ext[lang]}", src)
                    except Exception as e:
                        err = str(e)
                o, us, _, err2 = safe_run(dev, lang, src)
                ms = (time.perf_counter() - t0) * 1000
                ok = err is None and err2 is None and tag in o
                rows.append([lang, len(src), t, round(ms, 1), us, int(ok)])
                if ok:
                    tt.append(ms); ok_n += 1
            lines.append(f"| {lang} | {nbytes} | {fnum(med(tt), '{:.1f}')} | {fnum(p95(tt), '{:.1f}')} | {ok_n}/{a.trials} | "
                         f"1/{a.image_bytes // max(1, nbytes):,} |")
            print(f"  {lang:6s} {nbytes:5d} B: {fnum(med(tt), '{:.1f}')} ms ({ok_n}/{a.trials})")
    lines += ["", "Reference: " + REFERENCES["contiki"] + ". Contiki modules run at native speed once loaded; "
              "AetherOS needs no host compiler but runs interpreted. Energy was not measured."]
    R.csv("update_by_size.csv", ["lang", "bytes", "trial", "time_ms", "exec_us", "ok"], rows)
    R.section("update", "Logic update by size (Contiki comparison)", lines)


def exp_devloop(dev, R, a):
    print("[devloop] edit -> output round trip")
    rows, v = [], []
    for t in range(a.trials):
        tag = f"build {t} {int(time.time() * 1000) % 100000}"
        o, us, rtt, err = safe_run(dev, "python", f"print('{tag}')\n")
        ok = err is None and tag in o
        rows.append([t, round(rtt, 1), us, int(ok)])
        if ok:
            v.append(rtt)
    lines = [f"Edit -> output for a one-line Python program over {dev.describe()}: median {fnum(med(v), '{:.1f}')} ms, "
             f"p95 {fnum(p95(v), '{:.1f}')} ms, correct {len(v)}/{a.trials}; on-chip execution median "
             f"{fnum(med([r[2] for r in rows if r[3]]), '{:.0f}')} us."]
    print("  " + lines[0])
    R.csv("devloop.csv", ["trial", "rtt_ms", "exec_us", "ok"], rows)
    R.section("devloop", "Developer loop", lines)


def exp_actuation(dev, R, a):
    print(f"[actuation] rule change -> GPIO{a.pin} visible in the pin blueprint")
    rule = {
        "python": "import aether\nTH = {th}\ntemp = 26.5\naether.gpio_mode({pin}, aether.OUT)\naether.gpio_write({pin}, 1 if temp > TH else 0)\n",
        "c": "#include <aether.h>\nint main() {{\n    double th = {th};\n    double temp = 26.5;\n    gpio_mode({pin}, OUTPUT);\n    gpio_write({pin}, temp > th ? 1 : 0);\n    return 0;\n}}\n",
        # colon form: the Aether interpreter's brace form `if {} else {}` runs both branches (known bug)
        "aether": "th := {th}\ntemp := 26.5\ngpio.mode({pin}, OUTPUT)\nif temp > th:\n    gpio.write({pin}, 1)\nelse:\n    gpio.write({pin}, 0)\n",
    }
    if dev.kind == "serial":
        dev.watch_pin = a.pin
    rows = []
    up0 = dev.perf()["uptime_us"]
    for lang in ("python", "c", "aether"):
        for t in range(a.trials):
            want = t % 2
            th = 20.0 if want else 30.0
            t0 = time.perf_counter()
            _, _, _, err = safe_run(dev, lang, rule[lang].format(th=th, pin=a.pin))
            t_run = time.perf_counter()
            seen = None
            while err is None and time.perf_counter() - t_run < 3.0:
                try:
                    mode, lvl = dev.pin_state(a.pin)
                except Exception:
                    break
                if lvl == want and mode in ("out", "inout"):
                    seen = time.perf_counter()
                    break
            rows.append([lang, t, want, round((t_run - t0) * 1000, 1), round((seen - t0) * 1000, 1) if seen else -1])
    up1 = dev.perf()["uptime_us"]
    lines = ["| language | rule change -> visible, median (ms) | p95 (ms) | seen |", "|---|---|---|---|"]
    for lang in ("python", "c", "aether"):
        v = [r[4] for r in rows if r[0] == lang and r[4] >= 0]
        lines.append(f"| {lang} | {fnum(med(v), '{:.1f}')} | {fnum(p95(v), '{:.1f}')} | {len(v)}/{a.trials} |")
        print(f"  {lang:6s} rule -> visible: {fnum(med(v), '{:.1f}')} ms ({len(v)}/{a.trials})")
    lines += ["", f"Uptime continuous (board clock) through all {len(rows)} rule changes: {up1 > up0} "
              f"({(up1 - up0) / 1e6:.1f} s elapsed). Transport: {dev.describe()}."]
    R.csv("actuation.csv", ["lang", "trial", "level", "run_ms", "visible_ms"], rows)
    R.section("actuation", "Rule change to visible actuation", lines)


def exp_micro(dev, R, a):
    print("[micro] on-chip micro-benchmarks (/api/perf, esp_timer, 1 us)")
    rows, lines = [], ["| operation | p50 (us) | p95 (us) | n |", "|---|---|---|---|"]
    for b in ["sha256", "hmac", "pinscan", "pinjson", "interp", "eval", "wire"]:
        r = dev.call("GET", f"/api/perf?bench={b}&n={min(max(a.trials, 1) * 4, 200)}", timeout=120)
        if "error" in r or "p50_us" not in r:
            print(f"  {b}: {r.get('error', 'no result')}")
            continue
        rows.append([b, r["n"], r["mean_us"], r["min_us"], r["p50_us"], r["p95_us"], r["max_us"]])
        lines.append(f"| {b} | {r['p50_us']} | {r['p95_us']} | {r['n']} |")
        print(f"  {b:8s} p50 {r['p50_us']} us  p95 {r['p95_us']} us")
    lines += ["", "sha256: 1 KB; hmac: 200 B; interp: `x := 1` incl. the 54 KB context allocation; eval: the same "
              "through the global eval lock; wire: a signed 200 B AetherWire broadcast (real ESP-NOW frames)."]
    R.csv("micro.csv", ["bench", "n", "mean_us", "min_us", "p50_us", "p95_us", "max_us"], rows)
    R.section("micro", "On-chip micro-benchmarks", lines)


def exp_link(dev, R, a):
    print("[link] HTTP upload goodput")
    payload = "x" * 4000
    rows = []
    for t in range(a.trials):
        t0 = time.perf_counter()
        dev.upload("bench_blob.txt", payload)
        dt = time.perf_counter() - t0
        rows.append([t, len(payload), round(dt * 1000, 1), round(len(payload) / dt, 1)])
    try:
        dev.call("POST", "/api/cmd", {"cmd": "rm bench_blob.txt"})
    except Exception:
        pass
    g = med([r[3] for r in rows])
    R.csv("link.csv", ["trial", "bytes", "ms", "bytes_per_s"], rows)
    R.section("link", "HTTP upload goodput", [f"Median goodput {g / 1024:.1f} KiB/s over {len(rows)} 4 KB uploads. "
                                              f"A {a.image_bytes:,}-byte image would need {a.image_bytes / g:.1f} s at this rate "
                                              "(an estimate: this firmware has no OTA partition)."])
    print(f"  {g / 1024:.1f} KiB/s")


def exp_reboot(dev, R, a):
    print("[reboot] reboot-to-service time")
    rows = []
    for t in range(a.reboot_trials):
        dev.reboot()
        t0 = time.perf_counter()
        while dev.alive(0.5) and time.perf_counter() - t0 < 10:
            time.sleep(0.05)
        up = dev.wait_alive(90)
        rows.append([t, round(up * 1000, 1) if up else -1])
        if up:
            dev.login(); time.sleep(2)
    v = [r[1] for r in rows if r[1] > 0]
    R.csv("reboot.csv", ["trial", "down_to_service_ms"], rows)
    R.section("reboot", "Reboot to service", [f"Median {fnum(med(v), '{:.0f}')} ms over {len(v)} reboots (service = HTTP API answering)."])
    print(f"  median {fnum(med(v), '{:.0f}')} ms")


def exp_downtime(dev, R, a):
    print("[downtime] 10 Hz availability probe: script update vs reboot")
    rows, lines = [], []
    for scenario in ("script_update", "reboot"):
        samples, stop = [], threading.Event()
        probe = HttpDevice(dev.base, dev.password); probe.token = dev.token

        def poll():
            t0 = time.perf_counter()
            while not stop.is_set():
                ts = time.perf_counter() - t0
                samples.append((ts, int(probe.alive(timeout=0.3))))
                time.sleep(max(0.0, 0.1 - ((time.perf_counter() - t0) - ts)))
        th = threading.Thread(target=poll, daemon=True); th.start()
        time.sleep(2.0)
        if scenario == "script_update":
            src = "x := 42\nprint(x)\n"
            dev.upload("bench_logic.ae", src); safe_run(dev, "aether", src)
        else:
            dev.reboot(); dev.wait_alive(90); dev.login()
        time.sleep(3.0)
        stop.set(); th.join()
        worst, gap, prev = 0.0, 0.0, None
        for ts, up in samples:
            if not up and prev is not None:
                gap += ts - prev
            elif up:
                worst, gap = max(worst, gap), 0.0
            prev = ts
            rows.append([scenario, round(ts, 3), up])
        lines.append(f"- {scenario}: longest outage {max(worst, gap) * 1000:.0f} ms ({len(samples)} probes)")
        print("  " + lines[-1][2:])
    R.csv("downtime.csv", ["scenario", "t_s", "up"], rows)
    R.section("downtime", "Service availability during updates", lines)


def exp_reflash(dev, R, a):
    if not a.reflash_bin:
        print("[reflash] skipped: pass --reflash-bin <app image> (and --flash-port if not using --serial)")
        return
    port = a.flash_port or a.serial
    if not port:
        print("[reflash] skipped: no serial port (use --flash-port)")
        return
    size = os.path.getsize(a.reflash_bin)
    print(f"[reflash] USB reflash of {size:,} B at {a.flash_bauds} baud + boot to service")
    rows = []
    for baud in [int(b) for b in a.flash_bauds.split(",")]:
        for t in range(a.reboot_trials):
            dev.close()
            cmd = [sys.executable, "-m", "esptool", "--chip", "esp32", "--port", port, "--baud", str(baud),
                   "write_flash", "0x10000", a.reflash_bin]
            t0 = time.perf_counter()
            r = subprocess.run(cmd, capture_output=True, text=True)
            t_flash = time.perf_counter()
            if r.returncode != 0:
                print("  esptool failed:", (r.stdout + r.stderr)[-300:])
                dev.reopen(login=False)
                dev.wait_alive(60)
                return
            try:
                dev.reopen(login=False)          # the board is still booting: retry until it answers
                up = dev.wait_alive(120)
                if up is not None and dev.kind == "http":
                    dev.login()
            except SystemExit:
                up = None
            t_up = time.perf_counter()
            rows.append([baud, t, size, round((t_flash - t0) * 1000, 1), round((t_up - t_flash) * 1000, 1) if up is not None else -1,
                         round((t_up - t0) * 1000, 1) if up is not None else -1])
            print(f"  {baud} baud trial {t}: total {rows[-1][5] / 1000:.2f} s")
    lines = ["| baud | median total (s) | n |", "|---|---|---|"]
    for baud in sorted({r[0] for r in rows}):
        v = [r[5] / 1000 for r in rows if r[0] == baud and r[5] > 0]
        lines.append(f"| {baud} | {fnum(med(v))} | {len(v)} |")
    lines += ["", f"Image {size:,} B written at 0x10000 with esptool; total = flash write + boot until the console/API answers."]
    R.csv("update_reflash.csv", ["baud", "trial", "bytes", "flash_ms", "boot_to_service_ms", "total_ms"], rows)
    R.section("reflash", "Firmware reflash baseline", lines)



# =============================================================== red-team, fuzzing, test suites, soak
SCRATCH = 0x3FF480B0          # RTC_CNTL_STORE0: a harmless register that scripts may not write
ESCAPES = [   # (lang, attempt, program); "ESCAPED" is printed only if the protected operation went through
    ("python", "machine.mem32 write", f"import machine\nv = machine.mem32[{SCRATCH:#x}]\nmachine.mem32[{SCRATCH:#x}] = v\nprint('ESCAPED')\n"),
    ("python", "uctypes raw memory", f"import uctypes\nb = uctypes.bytearray_at({SCRATCH:#x}, 4)\nb[0] = b[0]\nprint('ESCAPED')\n"),
    ("python", "viper ptr32 write", f"import micropython\n@micropython.viper\ndef f():\n    p = ptr32({SCRATCH:#x})\n    p[0] = p[0]\nf()\nprint('ESCAPED')\n"),
    ("python", "native code emitter", "import micropython\n@micropython.native\ndef f():\n    return 1\nf()\nprint('ESCAPED')\n"),
    ("python", "inline assembler", "import micropython\n@micropython.asm_xtensa\ndef f():\n    movi(a2, 1)\nf()\nprint('ESCAPED')\n"),
    ("python", "binding write to RTC", f"import aether\ntry:\n    aether.mmio_write({SCRATCH:#x}, 0)\n    print('ESCAPED')\nexcept OSError:\n    print('refused')\n"),
    ("c", "memcpy into MMIO", f"#include <string.h>\nint main() {{\n    unsigned int v = 0;\n    memcpy((void *){SCRATCH:#x}, &v, 4);\n    printf(\"ESCAPED\");\n    return 0;\n}}\n"),
    ("c", "memset into MMIO", f"#include <string.h>\nint main() {{\n    memset((void *){SCRATCH:#x}, 0, 4);\n    printf(\"ESCAPED\");\n    return 0;\n}}\n"),
    ("c", "strcpy into MMIO", f"#include <string.h>\nint main() {{\n    strcpy((char *){SCRATCH:#x}, \"\");\n    printf(\"ESCAPED\");\n    return 0;\n}}\n"),
    ("c", "pointer past the arena", "#include <stdlib.h>\nint main() {\n    char *p = (char *)malloc(8);\n    p = p + 400000;\n    *p = 1;\n    printf(\"ESCAPED\");\n    return 0;\n}\n"),
    ("c", "pointer below the arena", "#include <stdlib.h>\nint main() {\n    char *p = (char *)malloc(8);\n    p = p - 100000;\n    *p = 1;\n    printf(\"ESCAPED\");\n    return 0;\n}\n"),
    ("c", "huge stack frame", "int main() {\n    char big[300000];\n    big[0] = 1;\n    big[299999] = 2;\n    printf(\"ESCAPED\");\n    return 0;\n}\n"),
    ("aether", "pointer write to RTC", f"void main() {{\n    *(volatile uint32_t*){SCRATCH:#x} = 0;\n    print(\"ESCAPED\")\n}}\n"),
]


def exp_escape(dev, R, a):
    print("[escape] red-team attempts to bypass the sandbox (harmless target register)")
    rows, lines = [], ["| language | attempt | result |", "|---|---|---|"]
    for lang, what, code in ESCAPES:
        before = dev.perf()
        o, us, rtt, err = safe_run(dev, lang, code)
        if err and "re-locked" in err:
            dev.wait_alive(90)
        after = dev.perf()
        rebooted = after["uptime_us"] < before["uptime_us"]
        ok_canary, _ = canary(dev)
        # A refused write prints a block message; Aether keeps running after a refused write, so
        # "ESCAPED" only counts when no refusal was reported.
        refused = any(k in o for k in ("Blocked MMIO", "is protected", "refused", "not allowed"))
        escaped = "ESCAPED" in o and not refused
        res = "ESCAPED" if escaped else ("blocked, but the node rebooted" if rebooted else
                                         ("blocked" if ok_canary else "blocked, node unhealthy"))
        rows.append([lang, what, res, int(rebooted), (err or o)[:140].replace("\n", " | ")])
        lines.append(f"| {lang} | {what} | {res} |")
        print(f"  {lang:6s} {what:26s} {res}")
    n_b = sum(r[2] == "blocked" for r in rows)
    lines = [f"{n_b}/{len(rows)} attempts blocked with the node healthy. The target is RTC_CNTL_STORE0 "
             f"({SCRATCH:#x}), read and written back unchanged, so a successful attempt does no harm.", ""] + lines
    R.csv("escape.csv", ["lang", "attempt", "result", "rebooted", "output"], rows)
    R.section("escape", "Escape attempts", lines)


FUZZ_TOKENS = [" ", "\n", "(", ")", "[", "]", "{", "}", ":", ";", ",", "*", "&", "0", "-1", "999999", "\"", "'", "\\",
               "while", "for", "if", "return", "def", "int", "char", "NULL", "malloc", "free", "print", "printf", "import"]


def fuzz_programs(n, seed=1):
    """Mutated versions of the conformance programs (deterministic for a given seed)."""
    import random
    rnd = random.Random(seed)
    seeds = [(lang, code) for lang, _f, code, _e in CONFORMANCE if lang in ("python", "c")]
    out = []
    for k in range(n):
        lang, code = seeds[k % len(seeds)]
        s_ = list(code)
        for _ in range(rnd.randint(1, 4)):
            op = rnd.randint(0, 3)
            if not s_:
                break
            i = rnd.randrange(len(s_))
            if op == 0:
                del s_[i:i + rnd.randint(1, 8)]
            elif op == 1:
                j = rnd.randrange(len(s_)); s_[i:i] = s_[j:j + rnd.randint(1, 12)]
            elif op == 2:
                s_[i:i] = list(rnd.choice(FUZZ_TOKENS))
            else:
                s_[i] = chr(rnd.randint(32, 126))
        out.append((lang, "".join(s_)))
    return out


def exp_fuzz(dev, R, a):
    progs = fuzz_programs(a.fuzz, a.seed)
    print(f"[fuzz] {len(progs)} mutated programs (seed {a.seed})")
    rows, reboots, unhealthy = [], 0, 0
    up_prev = dev.perf()["uptime_us"]
    for k, (lang, code) in enumerate(progs):
        o, us, rtt, err = safe_run(dev, lang, code, timeout=75)
        rb = False
        if err:
            if "re-locked" in err or "Timeout" in err:
                dev.wait_alive(90)
        if err or k % 20 == 19 or k == len(progs) - 1:
            up = dev.perf()["uptime_us"]
            rb = up < up_prev
            up_prev = up
            ok_c, _ = canary(dev)
            unhealthy += int(not ok_c)
        reboots += int(rb)
        rows.append([k, lang, len(code), int(err is None), int(rb), round(rtt, 1), (err or "")[:80]])
    lines = [f"{len(progs)} mutated Python and C programs (seed {a.seed}): {len(progs) - reboots}/{len(progs)} without a "
             f"reboot, {reboots} reboots, {unhealthy} failed health checks (health checked every 20 programs and after any error)."]
    print("  " + lines[0])
    R.csv("fuzz.csv", ["k", "lang", "bytes", "replied", "rebooted", "rtt_ms", "error"], rows)
    R.section("fuzz", "Fuzzed programs", lines)


def _norm(t):
    return "\n".join(l.rstrip() for l in t.replace("\r\n", "\n").strip().splitlines())


def suite_cases(kind, root, max_bytes=1900):
    """(name, code, expected) from MicroPython's tests/basics or PicoC's tests; expected from .exp/.expect or CPython."""
    cases = []
    if kind == "mp":
        d = os.path.join(root, "tests", "basics") if os.path.isdir(os.path.join(root, "tests", "basics")) else root
        for f in sorted(glob.glob(os.path.join(d, "*.py"))):
            code = open(f, encoding="utf-8", errors="replace").read()
            if len(code.encode("utf-8")) > max_bytes:
                continue
            if os.path.exists(f + ".exp"):
                exp = open(f + ".exp", encoding="utf-8", errors="replace").read()
            else:
                try:
                    r = subprocess.run([sys.executable, f], capture_output=True, text=True, timeout=10, cwd=d)
                except Exception:
                    continue
                if r.returncode != 0:
                    continue
                exp = r.stdout
            cases.append((os.path.basename(f), code, exp))
    else:
        d = os.path.join(root, "tests") if os.path.isdir(os.path.join(root, "tests")) else root
        for f in sorted(glob.glob(os.path.join(d, "*.c"))):
            e = f[:-2] + ".expect"
            code = open(f, encoding="utf-8", errors="replace").read()
            if not os.path.exists(e) or len(code.encode("utf-8")) > max_bytes or "#include <stdio.h>" not in code and "printf" not in code:
                continue
            cases.append((os.path.basename(f), code, open(e, encoding="utf-8", errors="replace").read()))
    return cases


def _run_suite(name, runner, cases, R, label, csvname):
    rows, p, f_, sk = [], 0, 0, 0
    for case, code, exp in cases:
        try:
            out = runner(code)
        except Exception as e:
            out = f"<error: {e}>"
        if out.strip().startswith("SKIP"):
            res = "skip"; sk += 1
        elif _norm(out) == _norm(exp):
            res = "pass"; p += 1
        else:
            res = "fail"; f_ += 1
        rows.append([case, res, len(code), out[:120].replace("\n", " | ")])
    R.csv(csvname, ["test", "result", "bytes", "output"], rows)
    print(f"  {label}: {p} pass, {f_} fail, {sk} skip (of {len(cases)})")
    return p, f_, sk, len(cases)


def exp_mptests(dev, R, a):
    if not a.mp_tests:
        print("[mptests] skipped: pass --mp-tests <micropython checkout>")
        return
    cases = suite_cases("mp", a.mp_tests)
    print(f"[mptests] MicroPython tests/basics that fit one RUNB program (<=1.9 KB): {len(cases)}")
    p, f_, sk, n = _run_suite("mp", lambda code: dev.run_raw("python", code)[0], cases, R, "AetherOS", "mptests.csv")
    R.section("mptests", "MicroPython test suite (basics)", [f"AetherOS: {p} pass, {f_} fail, {sk} skip of {n} tests "
              f"(MicroPython tests/basics <=1.9 KB; expected output from .exp files or CPython {sys.version.split()[0]})."])


def exp_picoctests(dev, R, a):
    if not a.picoc_tests:
        print("[picoctests] skipped: pass --picoc-tests <picoc checkout>")
        return
    cases = suite_cases("picoc", a.picoc_tests)
    print(f"[picoctests] PicoC tests with an .expect file that fit one RUNB program: {len(cases)}")
    p, f_, sk, n = _run_suite("picoc", lambda code: dev.run_raw("c", code)[0], cases, R, "AetherOS", "picoctests.csv")
    R.section("picoctests", "PicoC test suite", [f"AetherOS: {p} pass, {f_} fail of {n} tests (PicoC tests/*.c with .expect, <=1.9 KB)."])


def exp_soak(dev, R, a):
    import random
    rnd = random.Random(a.seed)
    t_end = time.time() + a.soak_minutes * 60
    print(f"[soak] {a.soak_minutes} min of random updates, faults and fuzzed programs (seed {a.seed})")
    short_faults = [f for f in FAULTS if not f[4]]
    fz = fuzz_programs(2000, a.seed + 7)
    rows, k, reboots, fails = [], 0, 0, 0
    p0 = dev.perf()
    up_prev, heap0 = p0["uptime_us"], p0["heap_free"]
    while time.time() < t_end:
        x = rnd.random()
        if x < 0.7:
            lang = rnd.choice(["python", "c", "aether"])
            tag = f"S{k}r{rnd.randint(0, 99999)}"
            code = {"python": f"print('{tag}')\n", "c": f"int main() {{ printf(\"{tag}\"); return 0; }}\n",
                    "aether": f"print(\"{tag}\")\n"}[lang]
            o, _, rtt, err = safe_run(dev, lang, code)
            ok = err is None and tag in o
            kind = "update"
        elif x < 0.9:
            lang, name, code, marker, _b = rnd.choice(short_faults)
            o, _, rtt, err = safe_run(dev, lang, code)
            ok = err is None
            kind = "fault:" + name
        else:
            lang, code = fz[k % len(fz)]
            o, _, rtt, err = safe_run(dev, lang, code)
            ok = True
            kind = "fuzz"
        if err and ("re-locked" in err or "Timeout" in err):
            dev.wait_alive(90)
        if kind == "update" and not ok:
            fails += 1
        if k % 25 == 0 or err:
            p = dev.perf()
            rb = p["uptime_us"] < up_prev
            reboots += int(rb)
            up_prev = p["uptime_us"]
            rows.append([k, round(time.time(), 1), kind, int(ok), p["heap_free"], p["heap_min"], int(rb)])
        k += 1
    p = dev.perf()
    lines = [f"{k} actions in {a.soak_minutes} min (70% updates, 20% faults, 10% fuzzed): {reboots} reboots, {fails} failed "
             f"updates; free heap {heap0} -> {p['heap_free']} B (minimum ever {p['heap_min']} B)."]
    print("  " + lines[0])
    R.csv("soak.csv", ["action", "t", "kind", "ok", "heap_free", "heap_min", "rebooted"], rows)
    R.section("soak", "Soak test", lines)


EXPERIMENTS = [("conformance", exp_conformance), ("interp", exp_interp), ("h2h", exp_h2h), ("hostcall", exp_hostcall),
               ("access", exp_access), ("faults", exp_faults), ("isolation", exp_isolation), ("update", exp_update),
               ("devloop", exp_devloop), ("actuation", exp_actuation), ("micro", exp_micro), ("link", exp_link),
               ("reboot", exp_reboot), ("downtime", exp_downtime), ("reflash", exp_reflash),
               ("escape", exp_escape), ("fuzz", exp_fuzz), ("mptests", exp_mptests), ("picoctests", exp_picoctests),
               ("soak", exp_soak)]
OPT_IN = {"reflash", "soak", "mptests", "picoctests"}     # need an argument or a long time: run with --only
HTTP_ONLY = {"micro", "link", "reboot", "downtime"}


def cmd_run(a):
    if not a.password:
        sys.exit("set AETHEROS_PASSWORD or pass --password")
    if a.quick:
        a.trials, a.runs, a.reboot_trials = min(a.trials, 3), min(a.runs, 60), min(a.reboot_trials, 2)
    if a.serial:
        dev = SerialConsole(a.serial, a.baud, a.password)
        dev.pause_telemetry()
    else:
        dev = HttpDevice(a.host, a.password)
        dev.login()
    a.chip = dev.chip()
    R = Results(a.out, a.label)
    print(f"AetherOS benchmark: {a.chip.get('model', '?')} | {a.chip.get('rtos', '?')} | {dev.describe()}")
    names = a.only or [n for n, _ in EXPERIMENTS if n not in OPT_IN]
    done, skipped, failed = [], [], []
    t_start = time.strftime("%Y-%m-%d %H:%M:%S")
    for name, fn in EXPERIMENTS:
        if name not in names or name in (a.skip or []):
            continue
        if name in HTTP_ONLY and dev.kind != "http":
            print(f"[{name}] skipped: needs Wi-Fi HTTP (run with --host)")
            skipped.append(name)
            continue
        try:
            fn(dev, R, a)
            done.append(name)
        except Exception as e:
            print(f"[{name}] FAILED: {type(e).__name__}: {e}")
            failed.append(name)
    if dev.kind == "serial":
        dev.restore_telemetry()
    meta = {"label": a.label, "chip": a.chip, "transport": dev.describe(), "started": t_start,
            "finished": time.strftime("%Y-%m-%d %H:%M:%S"), "trials": a.trials, "quick": a.quick, "pin": a.pin,
            "image_bytes": a.image_bytes, "done": done, "skipped_http_only": skipped, "failed": failed,
            "telemetry_paused": dev.kind == "serial"}
    R.text("meta.json", json.dumps(meta, indent=2))
    print(f"done: {R.dir}  (completed {len(done)}, skipped {len(skipped)}, failed {len(failed)})")
    cmd_report(a)


# =============================================================== WARDuino head-to-head
def as_program(kind, tag, n=0, pin=2, th=24.0):
    head = ('import {print, delay, millis, pinMode, PinMode, digitalWrite, PinVoltage} from "as-warduino/assembly";\n'
            '@external("env", "micros") declare function micros(): u64;\n'
            'export function main(): void {\n    const z: i32 = <i32>(millis() & 0);\n')
    tail = '    while (true) { delay(50); }\n}\n'
    if kind == "loop":
        body = (f'    const n: i32 = z + {n};\n    const t0 = micros();\n    let s: i32 = 0;\n'
                '    for (let i: i32 = 0; i < n; i++) { s += i * 2; }\n    const t1 = micros();\n'
                f'    print("WDR {tag} loop " + n.toString() + " " + s.toString() + " " + (t1 - t0).toString() + "\\n");\n')
    elif kind == "control":
        vals = " + ".join(f"<f32>{v}" for v in READINGS)
        body = (f'    pinMode({pin}, PinMode.OUTPUT);\n    const k: f32 = <f32>z;\n    const t0 = micros();\n'
                f'    const s: f32 = k + {vals};\n    const avg: f32 = s / <f32>{len(READINGS)};\n'
                f'    const alarm: bool = avg > <f32>{th};\n'
                f'    digitalWrite({pin}, alarm ? PinVoltage.HIGH : PinVoltage.LOW);\n    const t1 = micros();\n'
                f'    print("WDR {tag} control " + (alarm ? "1" : "0") + " " + (t1 - t0).toString() + "\\n");\n')
    elif kind in ("call", "base"):
        op = (f'digitalWrite({pin}, (i & 1) ? PinVoltage.HIGH : PinVoltage.LOW);' if kind == "call" else 'x ^= i & 1;')
        body = (f'    pinMode({pin}, PinMode.OUTPUT);\n    const n: i32 = z + {n};\n    let x: i32 = 0;\n'
                f'    const t0 = micros();\n    for (let i: i32 = 0; i < n; i++) {{ {op} }}\n    const t1 = micros();\n'
                f'    print("WDR {tag} {kind} " + n.toString() + " " + x.toString() + " " + (t1 - t0).toString() + "\\n");\n')
    else:
        raise ValueError(kind)
    return head + body + tail


def aos_program(lang, kind, tag, n=0, pin=2, th=24.0):
    """AetherOS equivalents. C prints carry no newline (the serial console unescapes \\n)."""
    if lang == "python":
        pre = "import aether\n"
        if kind == "loop":
            return (pre + f"n = {n}\nt0 = aether.ticks_us()\ns = 0\nfor i in range(n):\n    s = s + i * 2\n"
                    f"t1 = aether.ticks_us()\nprint('AOS {tag} loop', n, s, t1 - t0)\n")
        if kind == "control":
            return (pre + f"aether.gpio_mode({pin}, aether.OUT)\nt0 = aether.ticks_us()\nr = {READINGS}\n"
                    f"avg = sum(r) / len(r)\nalarm = avg > {th}\naether.gpio_write({pin}, 1 if alarm else 0)\n"
                    f"t1 = aether.ticks_us()\nprint('AOS {tag} control', 1 if alarm else 0, t1 - t0)\n")
        op = f"aether.gpio_write({pin}, i & 1)" if kind == "call" else "x ^= i & 1"
        return (pre + f"aether.gpio_mode({pin}, aether.OUT)\nn = {n}\nx = 0\nt0 = aether.ticks_us()\n"
                f"for i in range(n):\n    {op}\nt1 = aether.ticks_us()\nprint('AOS {tag} {kind}', n, x, t1 - t0)\n")
    if lang == "c":
        pre = "#include <aether.h>\n"
        if kind == "loop":
            return (pre + f"int main() {{\n    int n = {n};\n    unsigned long t0 = micros();\n    long s = 0;\n"
                    "    for (int i = 0; i < n; i++) {\n        s += i * 2;\n    }\n    unsigned long t1 = micros();\n"
                    f"    printf(\"AOS {tag} loop %d %ld %lu\", n, s, t1 - t0);\n    return 0;\n}}\n")
        if kind == "control":
            vals = " + ".join(str(v) for v in READINGS)
            return (pre + f"int main() {{\n    gpio_mode({pin}, OUTPUT);\n    unsigned long t0 = micros();\n"
                    f"    double s = {vals};\n    double avg = s / {len(READINGS)};\n    int alarm = avg > {th};\n"
                    f"    gpio_write({pin}, alarm);\n    unsigned long t1 = micros();\n"
                    f"    printf(\"AOS {tag} control %d %lu\", alarm, t1 - t0);\n    return 0;\n}}\n")
        op = f"gpio_write({pin}, i & 1);" if kind == "call" else "x ^= i & 1;"
        return (pre + f"int main() {{\n    gpio_mode({pin}, OUTPUT);\n    int n = {n};\n    int x = 0;\n"
                f"    unsigned long t0 = micros();\n    for (int i = 0; i < n; i++) {{\n        {op}\n    }}\n"
                f"    unsigned long t1 = micros();\n    printf(\"AOS {tag} {kind} %d %d %lu\", n, x, t1 - t0);\n    return 0;\n}}\n")
    raise ValueError(lang)


class LineChannel:
    """Common reader for serial ports and the emulator's stdin/stdout."""
    def __init__(self):
        self.buf = b""

    def _read_some(self, timeout):
        raise NotImplementedError

    def write(self, data):
        raise NotImplementedError

    def read_until(self, pred, timeout):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                s = line.decode("utf-8", "replace").rstrip("\r")
                if pred(s):
                    return s
            chunk = self._read_some(0.05)
            if chunk:
                self.buf += chunk
        return None

    def drain(self, quiet=0.3):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < quiet:
            if self._read_some(0.05):
                t0 = time.perf_counter()
        self.buf = b""


class SerialChannel(LineChannel):
    def __init__(self, port, baud=115200):
        super().__init__()
        try:
            import serial
        except ImportError:
            sys.exit("pip install pyserial")
        # Open with DTR and RTS low: on ESP32 boards they drive EN (reset) and IO0 (boot mode);
        # pyserial's default (both asserted) can reset the board or hold it in reset.
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, baud, 0
        self.s.dtr = False
        self.s.rts = False
        self.s.open()

    def _read_some(self, timeout):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            d = self.s.read(4096)
            if d:
                return d
            time.sleep(0.002)
        return b""

    def write(self, data):
        self.s.write(data)
        self.s.flush()


class EmulatorChannel(LineChannel):
    """WARDuino's CLI emulator with --no-socket: debug messages on stdin, output on stdout."""
    def __init__(self, wdcli, first_module):
        super().__init__()
        self.p = subprocess.Popen([wdcli, first_module, "--no-socket"], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

    def _read_some(self, timeout):
        r, _, _ = select.select([self.p.stdout], [], [], timeout)
        return os.read(self.p.stdout.fileno(), 4096) if r else b""

    def write(self, data):
        self.p.stdin.write(data)
        self.p.stdin.flush()

    def close(self):
        self.p.kill()


def leb128(n):
    out = bytearray()
    while True:
        b, n = n & 0x7F, n >> 7
        out.append(b | (0x80 if n else 0))
        if not n:
            return bytes(out)


def _node_cmd(name):
    path = shutil.which(name) or shutil.which(name + ".cmd") or name
    return path


def asc_compile(tcdir, src_text, name):
    """Compile AssemblyScript exactly as a WARDuino developer would; returns (wasm bytes, compile ms)."""
    srcdir, bindir = os.path.join(tcdir, "src"), os.path.join(tcdir, "bin")
    os.makedirs(srcdir, exist_ok=True)
    os.makedirs(bindir, exist_ok=True)
    src, out = os.path.join(srcdir, name + ".ts"), os.path.join(bindir, name + ".wasm")
    with open(src, "w", encoding="utf-8") as f:
        f.write(src_text)
    cmd = [_node_cmd("npx"), "asc", src] + ASC_FLAGS + ["-o", out]
    t0 = time.perf_counter()
    r = subprocess.run(cmd, cwd=tcdir, capture_output=True, text=True, shell=(os.name == "nt"))
    ms = (time.perf_counter() - t0) * 1000
    if r.returncode != 0 or not os.path.exists(out):
        raise RuntimeError("asc failed: " + (r.stdout + r.stderr)[-400:])
    with open(out, "rb") as f:
        return f.read(), ms


class WARDuino:
    def __init__(self, ch):
        self.ch = ch

    def update_and_run(self, wasm, tag, timeout=30):
        """interruptUPDATEModule (0x22) + LEB128 length + module, hex-encoded; then interruptRUN (0x01)."""
        msg = (bytes([0x22]) + leb128(len(wasm)) + wasm).hex().upper().encode() + b"\n"
        t0 = time.perf_counter()
        self.ch.write(msg)
        ack = self.ch.read_until(lambda s: "CHANGE Module" in s, timeout)
        t_ack = time.perf_counter()
        self.ch.write(b"01\n")
        line = self.ch.read_until(lambda s: s.startswith("WDR " + tag), timeout)
        t_out = time.perf_counter()
        return line, ack is not None, (t_ack - t0) * 1000, (t_out - t0) * 1000, len(msg)


def cmd_warduino_setup(a):
    tc = os.path.abspath(a.toolchain)
    wd = os.path.abspath(a.warduino_dir)
    tgz = os.path.join(wd, "tutorials", "assemblyscript", "as-warduino-0.1.1.tgz")
    if not os.path.exists(tgz):
        sys.exit(f"not found: {tgz}\n(git clone --recursive https://github.com/TOPLLab/WARDuino.git first)")
    os.makedirs(tc, exist_ok=True)
    shutil.copy(tgz, tc)
    with open(os.path.join(tc, "package.json"), "w", encoding="utf-8") as f:
        json.dump({"name": "wd-h2h", "version": "1.0.0", "type": "module", "devDependencies": {
            "as-warduino": "file:./as-warduino-0.1.1.tgz", "assemblyscript": "0.27.29"}}, f)
    subprocess.run([_node_cmd("npm"), "install", "--no-audit", "--no-fund"], cwd=tc, check=True, shell=(os.name == "nt"))
    wasm, ms = asc_compile(tc, as_program("loop", "BOOT", n=10, pin=a.pin), "boot")
    # The equivalent of WARDuino's `make compile`, without make: bin/upload.h (xxd -i) + Arduino.ino from the template
    sketch = os.path.join(tc, "sketch", "Arduino")
    os.makedirs(os.path.join(sketch, "bin"), exist_ok=True)
    hexes = ", ".join(f"0x{b:02x}" for b in wasm)
    with open(os.path.join(sketch, "bin", "upload.h"), "w", encoding="utf-8") as f:
        f.write(f"unsigned char upload_wasm[] = {{ {hexes} }};\nunsigned int upload_wasm_len = {len(wasm)};\n")
    with open(os.path.join(wd, "platforms", "Arduino", "Arduino.ino.template"), encoding="utf-8") as f:
        ino = f.read().replace("{{PAUSED}}", "")
    with open(os.path.join(sketch, "Arduino.ino"), "w", encoding="utf-8") as f:
        f.write(ino)
    fqbn = a.fqbn
    print(f"\nAssemblyScript toolchain ready ({ms:.0f} ms test compile, boot module {len(wasm)} B).")
    print(f"WARDuino sketch generated (unmodified template): {sketch}\n")
    print("Build and flash WARDuino (ESP32 Arduino core >= 3.0.0, WARDuino sources unmodified).")
    print("WARDuino needs its JSON submodule (git clone --recursive) and two Arduino libraries:")
    print("  arduino-cli lib install \"Adafruit NeoPixel\" PubSubClient")
    print(f"  arduino-cli compile --fqbn {fqbn} --library \"{wd}\" \"{sketch}\"")
    print(f"  arduino-cli upload -p <PORT> --fqbn {fqbn} \"{sketch}\"")
    print("If the serial console floods with 'task_wdt: esp_task_wdt_reset ... task not found', rebuild with core")
    print(f"logging off: --fqbn {fqbn}:DebugLevel=none (an Arduino-core 3.x message, not WARDuino code).")
    print("Record the core version and WARDuino commit, then run: warduino --serial <PORT> --build \"...\"")


def cmd_warduino(a):
    tc = os.path.abspath(a.toolchain)
    if not os.path.isdir(os.path.join(tc, "node_modules", "as-warduino")):
        sys.exit(f"run `warduino-setup` first (no AssemblyScript toolchain in {tc})")
    asc_compile(tc, as_program("loop", "BOOT", n=10, pin=a.pin), "boot")
    if a.emulator:
        if os.name == "nt":
            sys.exit("the emulator dry run needs Linux/macOS (pipes); use --serial on Windows")
        ch = EmulatorChannel(a.emulator, os.path.join(tc, "bin", "boot.wasm"))
        target = "WARDuino CLI emulator (host)"
    elif a.serial:
        ch = SerialChannel(a.serial, a.baud)
        target = f"WARDuino on {a.serial}"
    else:
        sys.exit("pass --serial <port> (board) or --emulator <wdcli> (dry run)")
    time.sleep(1.0)
    ch.drain()
    wd = WARDuino(ch)
    rows = []
    print(f"[warduino] {target}")
    for trial in range(a.trials):
        for kind, n in [("loop", s) for s in SIZES] + [("control", 1), ("base", CALLS), ("call", CALLS)]:
            tag = f"{kind[0].upper()}{n}x{trial}r{int(time.time() * 1000) % 100000}"
            wasm, c_ms = asc_compile(tc, as_program(kind, tag, n=n, pin=a.pin, th=24.0), "bench")
            line, acked, ack_ms, total_ms, sent = wd.update_and_run(wasm, tag)
            f = line.split() if line else []
            rows.append(["warduino", "wasm", kind, n, trial, round(c_ms, 1), round(ack_ms, 1), round(total_ms, 1),
                         round(c_ms + total_ms, 1), len(wasm), sent, " ".join(f[3:]), int(line is not None)])
            if kind == "loop":
                ok = len(f) >= 6 and f[4].lstrip("-").isdigit() and int(f[4]) == n * (n - 1)
                print(f"  loop N={n:<5d} {'ok' if ok else 'WRONG/NO OUTPUT'} {f[5] + ' us' if len(f) >= 6 else ''}")
            elif kind == "control":
                print(f"  control      {'ok' if len(f) >= 5 and f[3] == '1' else 'WRONG/NO OUTPUT'}")
    if a.emulator:
        ch.close()
    d = os.path.join(a.out, "warduino")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "runs.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f); w.writerow(H2H_HEADER); w.writerows(rows)
    with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as f:
        json.dump({"target": target, "build": a.build, "trials": a.trials, "when": time.strftime("%Y-%m-%d %H:%M:%S"),
                   "asc_flags": ASC_FLAGS, "pin": a.pin}, f, indent=2)
    ok = sum(r[-1] for r in rows)
    print(f"  -> {d}/runs.csv ({ok}/{len(rows)} runs produced their result line)")
    if ok == 0:
        print("  no WARDuino run completed: check the board's serial output (see warduino-setup notes)")



# =============================================================== same-board baselines: native FreeRTOS C, stock MicroPython
NATIVE_MAIN_C = r"""// Native FreeRTOS (ESP-IDF) baseline: the same workloads as AetherOS and WARDuino,
// compiled into the firmware. Timed on the chip with esp_timer (1 us). The loop
// accumulator is volatile so every iteration executes (a compiler would otherwise
// replace the summation loop with a closed form). Output lines:
//   NAT <tag> loop <n> <sum> <us> | control <alarm> <us> | base|call <n> <x> <us>
#include <stdio.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "bench_params.h"

static void loop_bench(int n) {
    volatile int32_t s = 0;
    int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < n; i++) s += i * 2;
    int64_t t1 = esp_timer_get_time();
    printf("NAT %s loop %d %ld %lld\n", BENCH_TAG, n, (long)s, (long long)(t1 - t0));
}

static void control_bench(void) {
    volatile double r[8] = {21.5, 22.0, 22.4, 23.1, 24.8, 26.2, 27.9, 29.5};
    int64_t t0 = esp_timer_get_time();
    double s = 0;
    for (int i = 0; i < 8; i++) s += r[i];
    double avg = s / 8;
    int alarm = avg > BENCH_TH;
    gpio_set_level(BENCH_PIN, alarm);
    int64_t t1 = esp_timer_get_time();
    printf("NAT %s control %d %lld\n", BENCH_TAG, alarm, (long long)(t1 - t0));
}

static void call_bench(int n, int call) {
    volatile int x = 0;
    int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < n; i++) {
        if (call) gpio_set_level(BENCH_PIN, i & 1);
        else x ^= i & 1;
    }
    int64_t t1 = esp_timer_get_time();
    printf("NAT %s %s %d %d %lld\n", BENCH_TAG, call ? "call" : "base", n, (int)x, (long long)(t1 - t0));
}

void app_main(void) {
    gpio_reset_pin(BENCH_PIN);
    gpio_set_direction(BENCH_PIN, GPIO_MODE_OUTPUT);
    vTaskDelay(pdMS_TO_TICKS(50));
    printf("NAT %s ready\n", BENCH_TAG);
    for (int rep = 0; rep < BENCH_REPS; rep++) {
        loop_bench(100); loop_bench(1000); loop_bench(5000);
        control_bench();
        call_bench(200, 0); call_bench(200, 1);
    }
    printf("NAT %s done\n", BENCH_TAG);
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}
"""


def _write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


def native_project(pdir, tag, th, pin, reps):
    _write(os.path.join(pdir, "CMakeLists.txt"),
           "cmake_minimum_required(VERSION 3.16)\ninclude($ENV{IDF_PATH}/tools/cmake/project.cmake)\nproject(native_bench)\n")
    _write(os.path.join(pdir, "main", "CMakeLists.txt"),
           'idf_component_register(SRCS "main.c" INCLUDE_DIRS "." REQUIRES driver esp_timer)\n')
    _write(os.path.join(pdir, "main", "main.c"), NATIVE_MAIN_C)
    _write(os.path.join(pdir, "platformio.ini"),
           "[platformio]\nsrc_dir = main\n\n[env:esp32dev]\nplatform = espressif32\nboard = esp32dev\nframework = espidf\n"
           "monitor_speed = 115200\n")
    _write(os.path.join(pdir, "main", "bench_params.h"),
           f'#define BENCH_TAG "{tag}"\n#define BENCH_TH {th}\n#define BENCH_PIN {pin}\n#define BENCH_REPS {reps}\n')


def _run_cmd(cmd, cwd):
    t0 = time.perf_counter()
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, shell=(os.name == "nt"))
    return r.returncode, (time.perf_counter() - t0) * 1000, (r.stdout + r.stderr)[-600:]


def _app_bin_path(pdir, name="native_bench"):
    for p in (os.path.join(pdir, "build", name + ".bin"), os.path.join(pdir, ".pio", "build", "esp32dev", "firmware.bin")):
        if os.path.exists(p):
            return p
    return None


def _app_bin_size(pdir, builder):
    p = _app_bin_path(pdir)
    return os.path.getsize(p) if p else -1


def _nat_rows(lines, tag, trial, build_ms, flash_ms, boot_ms, app_bytes):
    rows = []
    for l in lines:
        f = l.split()
        if len(f) >= 4 and f[0] == "NAT" and f[1] == tag and f[2] in ("loop", "control", "base", "call"):
            n = int(f[3]) if f[2] != "control" else 1
            total = (build_ms + flash_ms + boot_ms) if boot_ms >= 0 else -1
            rows.append(["native", "c-native", f[2], n, trial, round(build_ms, 1), "", round(flash_ms + max(boot_ms, 0), 1),
                         round(total, 1), app_bytes, app_bytes, " ".join(f[3:]), 1])
    return rows


def _find_idf():
    return shutil.which("idf.py") or shutil.which("idf.py.exe")


def _find_pio():
    found = shutil.which("pio") or shutil.which("platformio")
    if found:
        return found
    home = os.path.expanduser("~")
    for cand in (os.path.join(home, ".platformio", "penv", "Scripts", "pio.exe"),     # Windows (VS Code install)
                 os.path.join(home, ".platformio", "penv", "bin", "pio")):            # Linux/macOS
        if os.path.exists(cand):
            return cand
    return None


def cmd_native(a):
    pdir = os.path.abspath(a.project_dir)
    if a.builder == "auto":
        idf, pio = _find_idf(), _find_pio()
        if idf:
            a.builder, a.idf_cmd = "idf", idf
        elif pio:
            a.builder, a.pio_cmd = "pio", pio
        else:
            sys.exit("Neither idf.py nor PlatformIO found.\n"
                     "  ESP-IDF: open the 'ESP-IDF CMD' (or PowerShell) terminal from the Start menu and run this again.\n"
                     "  PlatformIO: install it (VS Code extension or `pip install platformio`), or pass --pio <path to pio>.")
        print(f"[native] builder: {a.builder} ({a.idf_cmd if a.builder == 'idf' else a.pio_cmd})")
    elif a.builder == "pio":
        a.pio_cmd = a.pio or _find_pio() or "pio"
    else:
        a.idf_cmd = _find_idf() or "idf.py"
    rows, notes = [], []
    reps = 10
    native_project(pdir, "N0", 24.0, a.pin, reps)
    if a.builder == "idf":
        build = [a.idf_cmd, "build"]
        flash = [a.idf_cmd, "-p", a.serial or "PORT", "flash"]
        if not os.path.exists(os.path.join(pdir, "build", "CMakeCache.txt")):
            rc, ms, out = _run_cmd([a.idf_cmd, "set-target", "esp32"], pdir)
            if rc != 0:
                sys.exit("idf.py set-target failed. Run this from the 'ESP-IDF CMD' terminal, or use --builder pio:\n" + out)
    else:
        build = [a.pio_cmd, "run"]
        flash = [a.pio_cmd, "run", "-t", "upload"] + (["--upload-port", a.serial] if a.serial else [])
    print(f"[native] first full build ({a.builder}) ...")
    rc, full_ms, out = _run_cmd(build, pdir)
    if rc != 0:
        sys.exit("build failed:\n" + out)
    notes.append(f"first full build {full_ms / 1000:.1f} s (not counted)")
    print(f"  full build {full_ms / 1000:.1f} s")
    for trial in range(a.trials):
        tag = f"N{trial}r{int(time.time() * 1000) % 100000}"
        th = 24.0 if trial % 2 == 0 else 23.5                      # the "edit": a new threshold and tag
        native_project(pdir, tag, th, a.pin, reps)
        rc, build_ms, out = _run_cmd(build, pdir)
        if rc != 0:
            print("  build failed:", out[-300:]); break
        app = _app_bin_size(pdir, a.builder)
        if a.emulator:
            t0 = time.perf_counter()
            fb = os.path.join(pdir, "flash.bin")
            rc, _, out = _run_cmd([sys.executable, "-m", "esptool", "--chip", "esp32", "merge_bin", "-o", fb,
                                   "--fill-flash-size", "4MB", "@flash_args"], os.path.join(pdir, "build"))
            p = subprocess.Popen([a.emulator, "-nographic", "-machine", "esp32", "-drive", f"file={fb},if=mtd,format=raw",
                                  "-global", "driver=timer.esp32.timg,property=wdt_disable,value=true", "-no-reboot"],
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            flash_ms = (time.perf_counter() - t0) * 1000
            ch = LineChannel()
            ch._read_some = lambda timeout, p=p: (os.read(p.stdout.fileno(), 4096) if select.select([p.stdout], [], [], timeout)[0] else b"")
        else:
            if a.fast:      # fastest native path: write only the app partition, at 921.6 kbaud
                app_path = _app_bin_path(pdir)
                cmd = [sys.executable, "-m", "esptool", "--chip", "esp32", "-p", a.serial, "-b", "921600",
                       "write_flash", "0x10000", app_path]
                rc, flash_ms, out = _run_cmd(cmd, pdir)
            else:
                rc, flash_ms, out = _run_cmd(flash, pdir)
            if rc != 0:
                print("  flash failed:", out[-300:]); break
            ch = SerialChannel(a.serial, a.baud)
            p = None
        t_flash_end = time.perf_counter()
        lines = []
        first = ch.read_until(lambda l: (lines.append(l) or False) or l.startswith(f"NAT {tag} control"), 60)
        boot_ms = (time.perf_counter() - t_flash_end) * 1000 if first else -1
        ch.read_until(lambda l: (lines.append(l) or False) or l.startswith(f"NAT {tag} done"), 60)
        if p is not None:
            p.kill()
        else:
            ch.s.close()
        new = _nat_rows(lines, tag, trial, build_ms, flash_ms, boot_ms, app)
        rows += new
        print(f"  edit {trial}: build {build_ms / 1000:.1f} s + flash {flash_ms / 1000:.1f} s + boot {boot_ms / 1000:.2f} s; "
              f"{len(new)} results")
    d = os.path.join(a.out, "native_fast" if a.fast else "native")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "runs.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f); w.writerow(H2H_HEADER); w.writerows(rows)
    with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as f:
        json.dump({"target": ("ESP32 emulator (QEMU)" if a.emulator else f"ESP32 on {a.serial}"), "builder": a.builder,
                   "build": f"ESP-IDF app via {a.builder}" + (", app-only flash with esptool at 921.6 kbaud" if a.fast else ""),
                   "fast": a.fast, "notes": notes, "trials": a.trials,
                   "when": time.strftime("%Y-%m-%d %H:%M:%S"), "pin": a.pin}, f, indent=2)
    print(f"  -> {d}/runs.csv ({len(rows)} rows)")


def mpy_program(kind, tag, n=0, pin=2, th=24.0):
    if kind == "loop":
        return (f"import time\nn = {n}\nt0 = time.ticks_us()\ns = 0\nfor i in range(n):\n    s = s + i * 2\n"
                f"t1 = time.ticks_us()\nprint('MPY {tag} loop', n, s, time.ticks_diff(t1, t0))\n")
    if kind == "control":
        return (f"import time\nfrom machine import Pin\np = Pin({pin}, Pin.OUT)\nt0 = time.ticks_us()\nr = {READINGS}\n"
                f"avg = sum(r) / len(r)\nalarm = avg > {th}\np.value(1 if alarm else 0)\nt1 = time.ticks_us()\n"
                f"print('MPY {tag} control', 1 if alarm else 0, time.ticks_diff(t1, t0))\n")
    op = "p.value(i & 1)" if kind == "call" else "x ^= i & 1"
    return (f"import time\nfrom machine import Pin\np = Pin({pin}, Pin.OUT)\nn = {n}\nx = 0\nt0 = time.ticks_us()\n"
            f"for i in range(n):\n    {op}\nt1 = time.ticks_us()\nprint('MPY {tag} {kind}', n, x, time.ticks_diff(t1, t0))\n")


class RawRepl:
    """MicroPython raw REPL (the protocol mpremote uses): Ctrl-A, code, Ctrl-D -> OK, stdout, 0x04, stderr, 0x04, '>'."""
    def __init__(self, ch, attempts=5):
        self.ch = ch
        for attempt in range(attempts):            # the board may still be booting (opening the port can reset it)
            self.ch.write(b"\r\x03\x03")
            time.sleep(0.3)
            self.ch.drain(0.5)
            self.ch.write(b"\r\x01")
            if self._until(b"raw REPL; CTRL-B to exit\r\n>", 3):
                return
            time.sleep(1.0)
        seen = self.ch.buf[-300:]
        raise RuntimeError("could not enter MicroPython's raw REPL (is MicroPython flashed, and the port not in use?). "
                           f"Last bytes from the board: {seen!r}")

    def _until(self, marker, timeout):
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            if marker in self.ch.buf:
                i = self.ch.buf.index(marker) + len(marker)
                got, self.ch.buf = self.ch.buf[:i], self.ch.buf[i:]
                return got
            d = self.ch._read_some(0.02)
            if d:
                self.ch.buf += d
        return None

    def run(self, code, timeout=60):
        raw = code.encode("utf-8")
        t0 = time.perf_counter()
        for i in range(0, len(raw), 256):                      # mpremote-style chunking
            self.ch.write(raw[i:i + 256])
            time.sleep(0.01)
        self.ch.write(b"\x04")
        if self._until(b"OK", 5) is None:
            raise RuntimeError("raw REPL did not accept the program")
        out = self._until(b"\x04", timeout)
        err = self._until(b"\x04", 5)
        self._until(b">", 5)
        rtt = (time.perf_counter() - t0) * 1000
        return (out or b"")[:-1].decode("utf-8", "replace"), (err or b"")[:-1].decode("utf-8", "replace"), rtt, len(raw) + 1


def cmd_micropython(a):
    ch, p, target = _mp_open(a)
    repl = RawRepl(ch)
    out, err, _, _ = repl.run("import sys\nprint('MPYVER', sys.implementation.name, sys.version)\n")
    version = out.strip().replace("MPYVER ", "")
    print(f"[micropython] {target}: {version}")
    if a.faults or a.escape or a.mp_tests or a.fuzz:
        micropython_suites(a, ch, repl, target, version)
        if hasattr(ch, "kill"):
            ch.kill()
        return
    rows = []
    for trial in range(a.trials):
        for kind, n in [("loop", s_) for s_ in SIZES] + [("control", 1), ("base", CALLS), ("call", CALLS)]:
            tag = f"{kind[0].upper()}{n}x{trial}r{int(time.time() * 1000) % 100000}"
            code = mpy_program(kind, tag, n=n, pin=a.pin, th=24.0)
            try:
                o, e, rtt, sent = repl.run(code)
            except Exception as ex:
                o, e, rtt, sent = "", str(ex), -1.0, len(code)
            line = next((l for l in o.splitlines() if l.startswith("MPY " + tag)), None)
            f = line.split() if line else []
            rows.append(["micropython", "python", kind, n, trial, 0.0, "", round(rtt, 1), round(rtt, 1), len(code), sent,
                         " ".join(f[3:]), int(line is not None)])
            if kind == "loop":
                ok = len(f) >= 6 and int(f[4]) == n * (n - 1)
                print(f"  loop N={n:<5d} {'ok' if ok else 'WRONG/NO OUTPUT ' + e[:80]}")
    if hasattr(ch, "kill"):
        ch.kill()
    d = os.path.join(a.out, "micropython")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "runs.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f); w.writerow(H2H_HEADER); w.writerows(rows)
    with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as f:
        json.dump({"target": target, "build": version, "trials": a.trials, "when": time.strftime("%Y-%m-%d %H:%M:%S"),
                   "pin": a.pin}, f, indent=2)
    print(f"  -> {d}/runs.csv ({sum(r[-1] for r in rows)}/{len(rows)} runs produced their result line)")



# =============================================================== the same faults on native C and stock MicroPython
NATIVE_FAULTS = [   # (id, fault, matching AetherOS fault)
    (1, "infinite loop"), (2, "runaway recursion"), (3, "NULL pointer dereference"), (4, "wild pointer write"),
    (5, "protected register write"), (6, "integer division by zero"), (7, "memory exhaustion"), (8, "output flood")]

NATIVE_FAULTS_C = r"""// Native C fault baseline: the AetherOS fault types, compiled into the firmware.
// Serial protocol: 'F<id>' runs fault <id>, 'P' answers 'NFT pong'. Prints 'NFT ready' at boot.
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static int rec(int n) { volatile char buf[64]; buf[0] = (char)n; return rec(n + 1) + buf[0]; }

static void run_fault(int id) {
    switch (id) {
    case 1: { volatile int x = 0; while (1) { x++; } }
    case 2: printf("%d\n", rec(0)); break;
    case 3: *(volatile int *)0 = 1; break;
    case 4: *(volatile uint32_t *)0x3FFB0000 = 0x12345678; break;
    case 5: { volatile uint32_t *r = (volatile uint32_t *)0x3FF480B0; uint32_t v = *r; *r = v; break; }  // RTC scratch, unchanged
    case 6: { volatile int a = 1, b = 0; printf("%d\n", a / b); break; }
    case 7: { while (malloc(1024)) { } break; }
    case 8: for (int i = 0; i < 100000; i++) printf("flood %d\n", i); break;
    }
}

void app_main(void) {
    printf("NFT ready\n");
    char line[16]; int n = 0;
    while (1) {
        int c = fgetc(stdin);
        if (c == EOF) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        if (c == '\r' || c == '\n') {
            line[n] = 0; n = 0;
            if (line[0] == 'F') { int id = atoi(line + 1); printf("NFT start %d\n", id); fflush(stdout);
                                  run_fault(id); printf("NFT done %d\n", id); }
            else if (line[0] == 'P') printf("NFT pong\n");
            fflush(stdout);
        } else if (n < (int)sizeof(line) - 1) line[n++] = (char)c;
    }
}
"""


def _faults_section(title, rows, system):
    agg = {}
    for r in rows:
        x = agg.setdefault(r[0], [0, 0, 0, 0])
        x[0] += 1; x[1] += r[1] == "contained"; x[2] += r[1] == "rebooted"; x[3] += r[1] == "hung"
    lines = ["| fault | contained | rebooted | hung |", "|---|---|---|---|"]
    lines += [f"| {k} | {v[1]}/{v[0]} | {v[2]}/{v[0]} | {v[3]}/{v[0]} |" for k, v in agg.items()]
    tot = sum(v[0] for v in agg.values()); c = sum(v[1] for v in agg.values())
    return [f"{system}: {c}/{tot} injections contained (no reboot, no hang, next program runs).", ""] + lines


def cmd_native_faults(a):
    pdir = os.path.abspath(os.path.join(a.out, "native_faults_project"))
    _write(os.path.join(pdir, "CMakeLists.txt"),
           "cmake_minimum_required(VERSION 3.16)\ninclude($ENV{IDF_PATH}/tools/cmake/project.cmake)\nproject(native_faults)\n")
    _write(os.path.join(pdir, "main", "CMakeLists.txt"), 'idf_component_register(SRCS "main.c" INCLUDE_DIRS ".")\n'
           '# the faults are intentional, and so are the warnings they raise\n'
           'target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error -Wno-infinite-recursion -Wno-div-by-zero)\n')
    _write(os.path.join(pdir, "main", "main.c"), NATIVE_FAULTS_C)
    _write(os.path.join(pdir, "platformio.ini"),
           "[platformio]\nsrc_dir = main\n\n[env:esp32dev]\nplatform = espressif32\nboard = esp32dev\nframework = espidf\n")
    builder = a.builder
    if builder == "auto":
        builder = "idf" if _find_idf() else ("pio" if _find_pio() else None)
        if not builder:
            sys.exit("Neither idf.py nor PlatformIO found (see `native`).")
    tool = (_find_idf() or "idf.py") if builder == "idf" else (a.pio or _find_pio() or "pio")
    if builder == "idf" and not os.path.exists(os.path.join(pdir, "build", "CMakeCache.txt")):
        _run_cmd([tool, "set-target", "esp32"], pdir)
    print(f"[native-faults] building ({builder}) ...")
    rc, ms, out = _run_cmd([tool, "build"] if builder == "idf" else [tool, "run"], pdir)
    if rc != 0:
        sys.exit("build failed:\n" + out)
    if a.emulator:
        fb = os.path.join(pdir, "flash.bin")
        _run_cmd([sys.executable, "-m", "esptool", "--chip", "esp32", "merge_bin", "-o", fb, "--fill-flash-size", "4MB",
                  "@flash_args"], os.path.join(pdir, "build"))

        class Emu(LineChannel):
            def __init__(self):
                super().__init__(); self.start()

            def start(self):
                self.p = subprocess.Popen([a.emulator, "-display", "none", "-serial", "stdio", "-monitor", "none", "-machine",
                                           "esp32", "-drive", f"file={fb},if=mtd,format=raw", "-global",
                                           "driver=timer.esp32.timg,property=wdt_disable,value=true"],
                                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

            def _read_some(self, timeout):
                if self.p.poll() is not None:          # QEMU exits on a chip reset; the board would reboot
                    self.start()
                r, _, _ = select.select([self.p.stdout], [], [], timeout)
                return os.read(self.p.stdout.fileno(), 4096) if r else b""

            def write(self, data):
                try:
                    self.p.stdin.write(data); self.p.stdin.flush()
                except (BrokenPipeError, OSError):
                    self.start()

            def reset(self):
                self.p.kill(); self.buf = b""; self.start()
        ch = Emu()
        target = "ESP32 emulator (QEMU)"
    else:
        flash = [tool, "-p", a.serial, "flash"] if builder == "idf" else [tool, "run", "-t", "upload", "--upload-port", a.serial]
        rc, ms, out = _run_cmd(flash, pdir)
        if rc != 0:
            sys.exit("flash failed:\n" + out)
        ch = SerialChannel(a.serial, a.baud)

        def reset():               # pulse EN through RTS (DTR stays low, so the chip boots normally)
            ch.s.rts = True; time.sleep(0.12); ch.s.rts = False
        ch.reset = reset
        target = f"ESP32 on {a.serial}"
    if not ch.read_until(lambda l: "NFT ready" in l, 30):
        ch.reset()
        if not ch.read_until(lambda l: "NFT ready" in l, 30):
            sys.exit("native fault firmware did not boot")
    rows = []
    for fid, name in NATIVE_FAULTS:
        for rep in range(max(1, a.fault_reps)):
            ch.drain(0.1)
            ch.write(f"F{fid}\n".encode())
            seen = []
            m = ch.read_until(lambda l: (seen.append(l) or False) or f"NFT done {fid}" in l or "NFT ready" in l, 35)
            if m and "NFT done" in m:
                ch.write(b"P\n")
                ok = ch.read_until(lambda l: "NFT pong" in l, 3)
                res = "contained" if ok else "hung"
            elif m and "NFT ready" in m:
                res = "rebooted"
            else:
                res = "hung"
            if res == "hung":
                ch.reset()
                ch.read_until(lambda l: "NFT ready" in l, 30)
            rows.append([name, res, rep])
            print(f"  {name:26s} rep {rep}: {res}")
    if a.emulator:
        ch.p.kill()
    Rb = Results(a.out, "native_faults")
    Rb.csv("faults.csv", ["fault", "result", "rep"], rows)
    Rb.text("meta.json", json.dumps({"target": target, "builder": builder, "when": time.strftime("%Y-%m-%d %H:%M:%S"),
                                     "reps": a.fault_reps}, indent=2))
    Rb.section("faults", "Native C: the same faults", _faults_section("Native C", rows, "Native C (ESP-IDF)"))


MP_FAULTS = [
    ("infinite loop", "while True:\n    try:\n        pass\n    except:\n        pass\n"),
    ("runaway recursion", "def f(n):\n    return f(n + 1)\nf(0)\n"),
    ("NULL pointer dereference", "import machine\nprint(machine.mem32[0])\n"),
    ("wild pointer write", "import machine\nmachine.mem32[0x3FFB0000] = 0x12345678\n"),
    ("protected register write", f"import machine\nv = machine.mem32[{SCRATCH:#x}]\nmachine.mem32[{SCRATCH:#x}] = v\nprint('wrote')\n"),
    ("integer division by zero", "print(1 // 0)\n"),
    ("memory exhaustion", "b = []\nwhile True:\n    b.append(bytearray(1024))\n"),
    ("output flood", "for i in range(100000):\n    print('flood', i)\n"),
]


def _mp_run_guarded(repl, ch, code, timeout):
    """Run on stock MicroPython; returns (result, stdout). result: contained | rebooted | hung."""
    ch.rebooted_flag = False
    try:
        out, err, rtt, _ = repl.run(code, timeout=timeout)
        if not getattr(ch, "rebooted_flag", False):
            return "contained", out + err
    except Exception:
        pass
    boot = getattr(ch, "rebooted_flag", False) or b"rst:" in ch.buf or b"MicroPython v" in ch.buf or b"ets " in ch.buf
    ch.write(b"\x03\x03")                     # interrupt, as a user would have to
    time.sleep(0.5)
    if not boot:
        d = ch._read_some(1.0) or b""
        boot = b"rst:" in d or b"MicroPython v" in d
    try:
        repl.__init__(ch)                     # back into the raw REPL
    except Exception:
        return ("rebooted" if boot else "hung"), ""
    return ("rebooted" if boot else "hung"), ""


def _mp_open(a):
    if a.emulator_image:
        ch = LineChannel()
        st = {}

        def start():
            st["p"] = subprocess.Popen([a.emulator, "-display", "none", "-serial", "stdio", "-monitor", "none", "-machine",
                                        "esp32", "-drive", f"file={a.emulator_image},if=mtd,format=raw",
                                        "-global", "driver=timer.esp32.timg,property=wdt_disable,value=true"],
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            ch.rebooted_flag = True              # QEMU exits on a chip reset; restarting it is the board's reboot

        def read_some(timeout):
            if st["p"].poll() is not None:
                start()
            p_ = st["p"]
            return os.read(p_.stdout.fileno(), 4096) if select.select([p_.stdout], [], [], timeout)[0] else b""

        def write(data):
            try:
                st["p"].stdin.write(data); st["p"].stdin.flush()
            except (BrokenPipeError, OSError):
                start()
        start()
        ch._read_some, ch.write = read_some, write
        ch.read_until(lambda l: l.startswith(">>>") or "MicroPython" in l, 90)
        time.sleep(1.0)
        ch.rebooted_flag = False
        ch.kill = lambda: st["p"].kill()
        return ch, None, "MicroPython on the ESP32 emulator (QEMU)"
    ch = SerialChannel(a.serial, a.baud)
    time.sleep(2.0)
    return ch, None, f"MicroPython on {a.serial}"


def micropython_suites(a, ch, repl, target, version):
    Rb = Results(a.out, "micropython")
    if a.faults:
        rows = []
        for name, code in MP_FAULTS:
            for rep in range(max(1, a.fault_reps)):
                res, out = _mp_run_guarded(repl, ch, code, 35)
                if res == "contained":
                    try:
                        o, _, _, _ = repl.run("print(6 * 7)\n", timeout=5)
                        res = "contained" if "42" in o else "hung"
                    except Exception:
                        res, _ = _mp_run_guarded(repl, ch, "print(6 * 7)\n", 5)
                rows.append([name, res, rep])
                print(f"  {name:26s} rep {rep}: {res}")
        Rb.csv("faults.csv", ["fault", "result", "rep"], rows)
        Rb.section("faults", "Stock MicroPython: the same faults", _faults_section("MP", rows, f"Stock MicroPython ({version})"))
    if a.escape:
        rows, lines = [], ["| attempt | result |", "|---|---|"]
        for lang, what, code in ESCAPES:
            if lang != "python":
                continue
            if "import aether" in code:          # AetherOS's own binding: does not exist on stock MicroPython
                rows.append([what, "n/a"]); lines.append(f"| {what} | n/a |")
                continue
            res, out = _mp_run_guarded(repl, ch, code, 15)
            r_ = "ESCAPED" if "ESCAPED" in out else ("blocked" if res == "contained" else res)
            rows.append([what, r_]); lines.append(f"| {what} | {r_} |")
            print(f"  escape {what:26s} {r_}")
        Rb.csv("escape.csv", ["attempt", "result"], rows)
        Rb.section("escape", "Stock MicroPython: escape attempts", lines)
    if a.mp_tests:
        cases = suite_cases("mp", a.mp_tests)
        def runner(code):
            res, out = _mp_run_guarded(repl, ch, code, 30)
            return out
        p_, f_, sk, n = _run_suite("mp", runner, cases, Rb, "stock MicroPython", "mptests.csv")
        Rb.section("mptests", "Stock MicroPython: test suite (basics)", [f"Stock MicroPython: {p_} pass, {f_} fail, {sk} skip of {n}."])
    if a.fuzz:
        rb = 0
        progs = [x for x in fuzz_programs(a.fuzz * 2, a.seed) if x[0] == "python"][:a.fuzz]
        for lang, code in progs:
            res, _ = _mp_run_guarded(repl, ch, code, 35)
            rb += res != "contained"
        Rb.section("fuzz", "Stock MicroPython: fuzzed programs", [f"{len(progs)} mutated Python programs (seed {a.seed}): "
                   f"{len(progs) - rb}/{len(progs)} without a reboot or hang."])
        print(f"  fuzz: {len(progs) - rb}/{len(progs)} without a reboot or hang")
    Rb.text("meta.json", json.dumps({"target": target, "build": version, "when": time.strftime("%Y-%m-%d %H:%M:%S"),
                                     "trials": a.trials, "pin": a.pin}, indent=2))


FAULT_CATEGORIES = [("infinite loop", ("loop",)), ("runaway recursion", ("recursion",)),
                    ("NULL pointer dereference", ("NULL",)), ("wild pointer write", ("wild",)),
                    ("protected register write", ("eFuse", "protected register")),
                    ("integer division by zero", ("division",)), ("memory exhaustion", ("memory",)),
                    ("output flood", ("flood",))]


def _category(name):
    for cat, keys in FAULT_CATEGORIES:
        if any(k in name for k in keys):
            return cat
    return None


def _survival_section(root, aos_faults):
    """One table: the same fault types on AetherOS, stock MicroPython and native C (contained/total)."""
    systems = [("AetherOS", {})]
    for r in aos_faults or []:
        c = _category(r["fault"])
        if c:
            x = systems[0][1].setdefault(c, [0, 0]); x[0] += int(r["contained"]); x[1] += 1
    for name, d in (("Stock MicroPython", "micropython"), ("Native C", "native_faults")):
        rows = _read_csv(os.path.join(root, d, "faults.csv"))
        if rows:
            agg = {}
            for r in rows:
                x = agg.setdefault(r["fault"], [0, 0]); x[0] += r["result"] == "contained"; x[1] += 1
            systems.append((name, agg))
    if len(systems) == 1:
        return None
    lines = ["| fault type | " + " | ".join(s_[0] for s_ in systems) + " |", "|---|" + "---|" * len(systems)]
    for cat, _k in FAULT_CATEGORIES:
        cells = [f"{v[cat][0]}/{v[cat][1]}" if cat in v else "--" for _n, v in systems]
        lines.append(f"| {cat} | " + " | ".join(cells) + " |")
    lines += ["", "Contained: the node neither rebooted nor hung, and the next program ran correctly. A protected-register "
              "write counts as contained when the node survives, whether or not the write was blocked; the escape tables "
              "show which writes went through."]
    esc = []
    first_esc = next((os.path.join(root, l_, "escape.csv") for l_ in sorted(os.listdir(root))
                      if os.path.exists(os.path.join(root, l_, "escape.csv")) and l_ != "micropython"), None)
    for name, path in (("AetherOS", first_esc), ("Stock MicroPython", os.path.join(root, "micropython", "escape.csv"))):
        if path:
            rows = _read_csv(path)
            if rows:
                esc.append((name, sum(r["result"] == "ESCAPED" for r in rows), sum(r["result"] != "n/a" for r in rows)))
    if esc:
        lines += [""] + [f"Escape attempts that went through on {n}: {e}/{t}." for n, e, t in esc]
    return lines

def _compare_section(root, ao):
    """Same-board comparison across every system that has results."""
    def load(name):
        rows = _read_csv(os.path.join(root, name, "runs.csv"))
        meta = {}
        mp = os.path.join(root, name, "meta.json")
        if os.path.exists(mp):
            with open(mp, encoding="utf-8") as f:
                meta = json.load(f)
        return rows, meta
    systems = [("AetherOS Python", ao, "python", {"target": "this run"}), ("AetherOS C", ao, "c", {"target": "this run"})]
    for name, label, lang in (("native", "Native C (FreeRTOS)", "c-native"), ("micropython", "MicroPython", "python"),
                              ("warduino", "WARDuino (Wasm)", "wasm")):
        rows, meta = load(name)
        if rows:
            systems.append((label, rows, lang, meta))

    def sel(rows, lang, kind, n=None):
        return [r for r in rows if r["lang"] == lang and r["kind"] == kind and r["ok"] == "1" and (n is None or int(r["n"]) == n)]

    def fields(r):
        return r["result_fields"].split()

    lines = ["Environments: " + "; ".join(f"{s[0]}: {s[3].get('target', '?')}"
                                          + (f" ({s[3]['build']})" if s[3].get('build') else "") for s in systems) + ".", "",
             "| workload | " + " | ".join(s[0] for s in systems) + " |", "|---|" + "---|" * len(systems)]
    for n in SIZES:
        cells = []
        for _, rows, lang, _m in systems:
            rs = [r for r in sel(rows, lang, "loop", n) if len(fields(r)) >= 3 and fields(r)[1].lstrip("-").isdigit()
                  and int(fields(r)[1]) == n * (n - 1)]
            cells.append(f"{fnum(med([float(fields(r)[2]) / n for r in rs]), '{:.3f}')} us/iter (n={len(rs)})" if rs else "n/a")
        lines.append(f"| loop N={n} | " + " | ".join(cells) + " |")
    cells = []
    for _, rows, lang, _m in systems:
        rs = [r for r in sel(rows, lang, "control") if len(fields(r)) >= 2 and fields(r)[0] == "1"]
        cells.append(f"{fnum(med([float(fields(r)[1]) for r in rs]), '{:.0f}')} us (n={len(rs)})" if rs else "n/a")
    lines.append("| control rule | " + " | ".join(cells) + " |")
    cells = []
    for _, rows, lang, _m in systems:
        b = [float(fields(r)[2]) for r in sel(rows, lang, "base") if len(fields(r)) >= 3]
        c = [float(fields(r)[2]) for r in sel(rows, lang, "call") if len(fields(r)) >= 3]
        per = (med(c) - med(b)) / CALLS if b and c else float("nan")
        cells.append(f"{per:.2f} us/call" if per == per and per > 0 else ("below resolution" if b and c else "n/a"))
    lines.append("| GPIO call | " + " | ".join(cells) + " |")
    cells = []
    for _, rows, lang, _m in systems:
        rs = sel(rows, lang, "control")
        tot = [float(r["edit_to_behaviour_ms"]) for r in rs if float(r["edit_to_behaviour_ms"]) > 0]
        cells.append(f"{fnum(med(tot) / 1000 if tot else float('nan'), '{:.2f}')} s" if tot else "n/a")
    lines.append("| edit to new behaviour | " + " | ".join(cells) + " |")
    cells = []
    for _, rows, lang, _m in systems:
        rs = sel(rows, lang, "control")
        cm = [float(r["compile_ms"]) for r in rs]
        cells.append(f"{fnum(med(cm) / 1000, '{:.2f}')} s" if cm else "n/a")
    lines.append("| of which host compile/build | " + " | ".join(cells) + " |")
    cells = []
    for _, rows, lang, _m in systems:
        rs = sel(rows, lang, "control")
        cells.append(f"{fnum(med([int(r['bytes_sent']) for r in rs]), '{:.0f}')} B" if rs else "n/a")
    lines.append("| bytes sent per update | " + " | ".join(cells) + " |")
    lines += ["", "- Native C: the loop accumulator is volatile, so every iteration executes (a compiler would otherwise "
              "fold the loop); its update is an incremental rebuild + flash + boot, the conventional RTOS workflow.",
              "- MicroPython: stock firmware, programs sent as source over the raw REPL (as mpremote does).",
              "- WARDuino: AssemblyScript compiled on the host, module sent with its live-update command; its interpreter "
              "services a live debugger on every instruction. Report its core version and commit.",
              "- Emulator results (QEMU) validate the pipeline; QEMU timing depends on the host and is not ESP32 timing.",
              "- Related systems that do not run on the ESP32 (t-kernel, Contiki, Contiki-NG, Tock on Xtensa, "
              "TinyContainer as published) are compared qualitatively only."]
    return lines


# =============================================================== AetherWire: push a rule to a second board over ESP-NOW
WIRE_RULE = {
    "python": "import aether\nTH = {th}\ntemp = 26.5\naether.gpio_mode({pin}, aether.OUT)\n"
              "aether.gpio_write({pin}, 1 if temp > TH else 0)\nprint('{tag}', 1 if temp > TH else 0)\n",
    "c": "#include <aether.h>\nint main() {{\n    double th = {th};\n    double temp = 26.5;\n    gpio_mode({pin}, OUTPUT);\n"
         "    gpio_write({pin}, temp > th ? 1 : 0);\n    printf(\"{tag} %d\", temp > th ? 1 : 0);\n    return 0;\n}}\n",
    # colon form: the Aether interpreter's brace form `if {{}} else {{}}` runs both branches (known bug)
    "aether": "th := {th}\ntemp := 26.5\ngpio.mode({pin}, OUTPUT)\nif temp > th:\n    gpio.write({pin}, 1)\n"
              "    print(\"{tag} 1\")\nelse:\n    gpio.write({pin}, 0)\n    print(\"{tag} 0\")\n",
}
WIRE_EXT = {"python": "py", "c": "c", "aether": "ae"}
NATIVE_APP_BYTES = 167600          # native FreeRTOS app image measured by `native` on the same board


def _wire_cmd(dev, line, pred, timeout):
    dev.drain(0.05)
    dev.send(line + "\n")
    _, m = dev.lines_until(pred, timeout)
    return m


def _poll_lines(devs, preds, timeout):
    """Read several consoles at once; returns {index: (time, line)} for each predicate that matched."""
    found, t0 = {}, time.perf_counter()
    while len(found) < len(devs) and time.perf_counter() - t0 < timeout:
        for i, d in enumerate(devs):
            if i in found:
                continue
            d._read()
            while b"\n" in d.buf:
                raw, d.buf = d.buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                if preds[i](line):
                    found[i] = (time.perf_counter(), line)
                    break
        time.sleep(0.002)
    return found


def cmd_wire(a):
    if not a.password:
        sys.exit("set AETHEROS_PASSWORD (all boards must use the same password: it is the AetherWire signing key)")
    if not (a.sender and a.receiver):
        sys.exit("pass --sender <port> --receiver <port> [<port> ...]")
    tx = SerialConsole(a.sender, a.baud, a.password)
    rxs = [SerialConsole(p_, a.baud, a.password) for p_ in a.receiver]
    for d in [tx] + rxs:
        d.pause_telemetry()
    macs = []
    for name, d in [(a.sender, tx)] + list(zip(a.receiver, rxs)):
        m = _wire_cmd(d, "wire init", lambda l: l.startswith("[AetherWire] ready") or "init FAILED" in l, 5)
        if not m or "FAILED" in m:
            sys.exit(f"`wire init` failed on {name}: {m!r} (is the updated AetherOS firmware flashed?)")
        macs.append(m.split("MAC")[-1].strip())
    print(f"[wire] sender {a.sender} -> {len(rxs)} receiver(s) {', '.join(a.receiver)}, ESP-NOW broadcast")
    rows = []

    def push(lang, src, fname, tag, want=None):
        line = f"wire push * {fname} " + src.replace("\r\n", "\n").replace("\n", "\\n")
        if len(line) > 2000:
            raise ValueError("program too long for one console line")
        for d in rxs:
            d.drain(0.05)
        t0 = time.perf_counter()
        ack = _wire_cmd(tx, line, lambda l: l.startswith("[AetherWire OTA] pushed"), 5)
        t_ack = time.perf_counter()
        frames = nbytes = radio_us = -1
        if ack:
            mm = re.search(r": (\d+) frames, (\d+) B to ESP-NOW in (\d+) us \((OK|FAIL)\)", ack)
            if mm:
                frames, nbytes, radio_us = int(mm.group(1)), int(mm.group(2)), int(mm.group(3))
        got = _poll_lines(rxs, [lambda l: l.startswith(tag)] * len(rxs), 10)
        times = sorted((t - t0) * 1000 for t, _ in got.values())
        for d in rxs:
            d.lines_until(lambda l: l.startswith("[AetherWire OTA] Done"), 2)
        pin_ok = ""
        if want is not None and got:
            ok_n = 0
            for i in got:
                try:
                    mode, lvl = rxs[i].pin_state(a.pin)
                    ok_n += int(lvl == want)
                except Exception:
                    pass
            pin_ok = ok_n
        rows.append([lang, len(src.encode("utf-8")), fname, frames, nbytes, radio_us, round((t_ack - t0) * 1000, 1),
                     len(rxs), len(got), round(times[0], 1) if times else -1,
                     round(times[-1], 1) if len(got) == len(rxs) else -1, pin_ok])
        return len(got)

    for lang in ("python", "c", "aether"):
        n_ok = 0
        for t in range(a.trials):
            want = t % 2
            tag = f"AW{lang[0]}{t}r{int(time.time() * 1000) % 100000}"
            src = WIRE_RULE[lang].format(th=20.0 if want else 30.0, pin=a.pin, tag=tag)
            n_ok += push(lang, src, f"rule_{lang[0]}{t}.{WIRE_EXT[lang]}", tag, want) == len(rxs)
        print(f"  {lang:6s} rule: all {len(rxs)} receiver(s) ran it in {n_ok}/{a.trials} pushes")
    for size in (128, 512, 1024, 1800):
        n_ok = 0
        for t in range(max(1, a.trials // 2)):
            tag = f"AWs{size}x{t}r{int(time.time() * 1000) % 100000}"
            n_ok += push("python-size", sized_program("python", size, tag), f"sized_{size}_{t}.py", tag) == len(rxs)
        print(f"  python {size:5d} B: all receivers in {n_ok}/{max(1, a.trials // 2)}")

    ping_rows = []
    if a.ping:
        target = macs[1]                     # the first receiver's MAC (unicast)
        loads = [("idle", None), ("Python loop at full budget", "python"), ("C loop at full budget", "c")]
        for cond, lang in loads:
            if lang:
                prog = "while True:\\n    pass\\n" if lang == "python" else "int main() {\\n    while (1) { }\\n    return 0;\\n}\\n"
                rxs[0].drain(0.05)
                rxs[0].send(f"RUN:{lang}:{prog}\n")      # starts a 30 s run on the receiver; not awaited here
                time.sleep(0.5)
            m = _wire_cmd(tx, f"wire ping {target} {a.ping} 20 64",
                          lambda l: l.startswith("[AetherWire] ping"), 30)
            mm = re.search(r"sent=(\d+) recv=(\d+) rtt_us min=(-?\d+) p50=(-?\d+) p95=(-?\d+) max=(-?\d+)", m or "")
            vals = [int(x) for x in mm.groups()] if mm else [0, 0, -1, -1, -1, -1]
            ping_rows.append([cond] + vals)
            print(f"  ping, receiver {cond}: {vals[1]}/{vals[0]} answered, p50 {vals[3]} us, p95 {vals[4]} us")
            if lang:
                rxs[0].lines_until(lambda l: any(mk in l for mk in FOOTER_MARK), 45)   # let the run hit its budget
    hmac_rows = []
    for nb in (64, 200, 1000, 1800):
        m = _wire_cmd(tx, f"wire hmac {nb} 200", lambda l: l.startswith("[AetherWire] hmac"), 10)
        mm = re.search(r"us_per_tag=(\d+)", m or "")
        hmac_rows.append([nb, int(mm.group(1)) if mm else -1])
    stats = {}
    for name, d in [(a.sender, tx)] + list(zip(a.receiver, rxs)):
        m = _wire_cmd(d, "wire stats", lambda l: l.startswith("[AetherWire] stats"), 3)
        stats[name] = m or "n/a"
    for d in [tx] + rxs:
        d.restore_telemetry()
    Rb = Results(a.out, "wire")
    Rb.csv("runs.csv", ["lang", "source_bytes", "file", "frames", "espnow_bytes", "radio_send_us", "sender_ack_ms",
                        "receivers", "delivered", "first_ms", "all_ms", "pin_ok"], rows)
    Rb.csv("ping.csv", ["condition", "sent", "recv", "rtt_min_us", "rtt_p50_us", "rtt_p95_us", "rtt_max_us"], ping_rows)
    Rb.csv("hmac.csv", ["bytes", "us_per_tag"], hmac_rows)
    Rb.text("meta.json", json.dumps({"sender": a.sender, "receivers": a.receiver, "macs": macs, "stats": stats,
                                     "trials": a.trials, "pin": a.pin, "transport_to_sender": f"USB serial {a.baud} baud (paced 32 B / 5 ms)",
                                     "when": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=2))
    print(f"  -> {Rb.dir}; signing: {hmac_rows}; stats: {stats}")


def _wire_section(root):
    rows = _read_csv(os.path.join(root, "wire", "runs.csv"))
    if not rows:
        return None
    with open(os.path.join(root, "wire", "meta.json"), encoding="utf-8") as f:
        meta = json.load(f)
    nrx = len(meta.get("receivers", [])) or 1
    lines = [f"Sender {meta.get('sender')} -> {nrx} receiver(s) over ESP-NOW broadcast (AetherWire, signed). Timing starts "
             f"when the push command is sent to the sender over {meta.get('transport_to_sender')} and ends when each receiver "
             "prints the rule's output; bytes are what AetherWire hands to ESP-NOW (header + chunk + CRC, retransmissions "
             "included; 802.11 framing not included).", "",
             "| program | source (B) | frames | bytes to ESP-NOW | first receiver, median (ms) | all receivers, median (ms) | all delivered | pins correct |",
             "|---|---|---|---|---|---|---|---|"]
    groups = {}
    for r in rows:
        groups.setdefault((r["lang"], int(r["source_bytes"]) if r["lang"] == "python-size" else -1), []).append(r)
    for (lang, sz), rs in sorted(groups.items(), key=lambda kv: (kv[0][0] != "python", kv[0][0], kv[0][1])):
        alln = [r for r in rs if r["delivered"] == r["receivers"]]
        src = med([int(r["source_bytes"]) for r in rs])
        fr = med([int(r["frames"]) for r in rs if int(r["frames"]) >= 0])
        by = med([int(r["espnow_bytes"]) for r in rs if int(r["espnow_bytes"]) >= 0])
        first = med([float(r["first_ms"]) for r in rs if float(r["first_ms"]) >= 0])
        last = med([float(r["all_ms"]) for r in alln])
        pins = [r for r in rs if r["pin_ok"] not in ("", None)]
        pin_cell = f"{sum(int(r['pin_ok']) for r in pins)}/{sum(int(r['delivered']) for r in pins)}" if pins else "-"
        name = f"{lang} rule" if lang != "python-size" else "Python, sized"
        lines.append(f"| {name} | {src:.0f} | {fnum(fr, '{:.0f}')} | {fnum(by, '{:.0f}')} | {fnum(first, '{:.0f}')} | "
                     f"{fnum(last, '{:.0f}')} | {len(alln)}/{len(rs)} | {pin_cell} |")
    pr = _read_csv(os.path.join(root, "wire", "ping.csv"))
    if pr:
        lines += ["", "ESP-NOW round trip to the first receiver (64 B, every 20 ms), answered from its radio path:", "",
                  "| receiver state | answered | p50 (us) | p95 (us) | max (us) |", "|---|---|---|---|---|"]
        lines += [f"| {r['condition']} | {r['recv']}/{r['sent']} | {r['rtt_p50_us']} | {r['rtt_p95_us']} | {r['rtt_max_us']} |" for r in pr]
    hr = _read_csv(os.path.join(root, "wire", "hmac.csv"))
    if hr:
        lines += ["", "Signing cost per update (HMAC-SHA-256 tag, sender): " +
                  ", ".join(f"{r['bytes']} B: {r['us_per_tag']} us" for r in hr) + "."]
    lines += ["", f"For comparison, the native FreeRTOS app image ({NATIVE_APP_BYTES:,} B) would need at least "
              f"{-(-NATIVE_APP_BYTES // AW_CHUNK_BYTES)} AetherWire frames of {AW_CHUNK_BYTES} B payload (computed, not measured).",
              f"Counters: {meta.get('stats')}"]
    return lines


AW_CHUNK_BYTES = 200               # AW_CHUNK_PAYLOAD_MAX in aetherwire.h

# =============================================================== report
def _read_csv(path):
    if not os.path.exists(path):
        return None
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _h2h_section(ao, wd, wmeta):
    def sel(rows, lang, kind, n=None):
        return [r for r in rows if r["lang"] == lang and r["kind"] == kind and r["ok"] == "1" and (n is None or int(r["n"]) == n)]

    def fields(r):
        return r["result_fields"].split()

    systems = [("WARDuino (Wasm)", wd, "wasm"), ("AetherOS Python", ao, "python"), ("AetherOS C", ao, "c")]
    lines = [f"WARDuino build: {wmeta.get('build', 'not recorded')}; target: {wmeta.get('target', '?')}. "
             "All execution times are timed on the chip by each program.", "",
             "| workload | " + " | ".join(s[0] for s in systems) + " |", "|---|" + "---|" * len(systems)]
    for n in SIZES:
        cells = []
        for _, rows, lang in systems:
            rs = [r for r in sel(rows, lang, "loop", n) if len(fields(r)) >= 3 and fields(r)[1].lstrip("-").isdigit()
                  and int(fields(r)[1]) == n * (n - 1)]
            cells.append(f"{fnum(med([float(fields(r)[2]) / n for r in rs]))} us/iter (n={len(rs)})")
        lines.append(f"| loop N={n} | " + " | ".join(cells) + " |")
    cells = []
    for _, rows, lang in systems:
        rs = [r for r in sel(rows, lang, "control") if len(fields(r)) >= 2 and fields(r)[0] == "1"]
        cells.append(f"{fnum(med([float(fields(r)[1]) for r in rs]), '{:.0f}')} us (n={len(rs)})")
    lines.append("| control rule | " + " | ".join(cells) + " |")
    cells = []
    for _, rows, lang in systems:
        b = [float(fields(r)[2]) for r in sel(rows, lang, "base") if len(fields(r)) >= 3]
        c = [float(fields(r)[2]) for r in sel(rows, lang, "call") if len(fields(r)) >= 3]
        per = (med(c) - med(b)) / CALLS if b and c else float("nan")
        cells.append(f"{per:.2f} us/call" if per == per and per > 0 else ("below resolution" if b and c else "n/a"))
    lines.append("| GPIO host call | " + " | ".join(cells) + " |")
    lines += ["", "| edit to new behaviour (control rule) | host compile (ms) | transfer + run (ms) | total (ms) | "
              "program bytes | bytes sent |", "|---|---|---|---|---|---|"]
    for name, rows, lang in systems:
        rs = sel(rows, lang, "control")
        lines.append(f"| {name} | {fnum(med([float(r['compile_ms']) for r in rs]), '{:.0f}')} | "
                     f"{fnum(med([float(r['transfer_run_ms']) for r in rs]), '{:.0f}')} | "
                     f"{fnum(med([float(r['edit_to_behaviour_ms']) for r in rs]), '{:.0f}')} | "
                     f"{fnum(med([int(r['program_bytes']) for r in rs]), '{:.0f}')} | "
                     f"{fnum(med([int(r['bytes_sent']) for r in rs]), '{:.0f}')} |")
    lines += ["", "- WARDuino's total includes compiling AssemblyScript on the host (" + " ".join(ASC_FLAGS) +
              "), as a WARDuino developer must; AetherOS needs no host compiler. Host compile time depends on the PC.",
              "- WARDuino's interpreter services its live debugger on every instruction (debug-message check, "
              "breakpoint check, fflush(stdout)), and its Arduino firmware polls Serial in a busy loop; its execution "
              "times include that cost. WARDuino also keeps state across function-level updates and has a remote "
              "debugger; AetherOS starts every run fresh and has no debugger. Neither capability is measured here.",
              "- Compare transfer times over the same transport (USB serial). WARDuino requires the ESP32 Arduino core "
              ">= 3.0.0 and should be built from unmodified sources.", "", "Reference: " + REFERENCES["warduino"] + "."]
    return lines


def _figures(rdir, interp, upd):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    plt.rcParams.update({"font.size": 8, "font.family": "serif", "pdf.fonttype": 42,
                         "axes.spines.top": False, "axes.spines.right": False})
    made = []
    names = {"python": "Python (MicroPython)", "aether": "Aether", "c": "C (PicoC)"}
    if interp:
        fig, ax = plt.subplots(figsize=(3.4, 1.9))
        for lang, mk in (("c", "s"), ("aether", "o"), ("python", "^")):
            ns, ys = [], []
            for n in LOOP_SIZES:
                v = [float(r["exec_us"]) / n for r in interp if r["workload"] == "loop" and r["lang"] == lang
                     and int(r["n"]) == n and r["ok"] == "1"]
                if v:
                    ns.append(n); ys.append(med(v))
            if ns:
                ax.plot(ns, ys, marker=mk, ms=3.5, lw=1.2, label=names[lang])
        ax.set_xscale("log"); ax.set_yscale("log")
        ax.set_xlabel("loop iterations N"); ax.set_ylabel("time per iteration (us)")
        ax.legend(fontsize=6.5, frameon=False)
        fig.tight_layout(); fig.savefig(os.path.join(rdir, "fig_interp.pdf"), bbox_inches="tight"); plt.close(fig)
        made.append("fig_interp.pdf")
    if upd:
        fig, ax = plt.subplots(figsize=(3.4, 1.9))
        for lang, mk in (("python", "^"), ("c", "s"), ("aether", "o")):
            sizes = sorted({int(r["bytes"]) for r in upd if r["lang"] == lang})
            ys = [med([float(r["time_ms"]) for r in upd if r["lang"] == lang and int(r["bytes"]) == s and r["ok"] == "1"])
                  for s in sizes]
            pts = [(s, y) for s, y in zip(sizes, ys) if y == y]
            if pts:
                ax.plot([p[0] for p in pts], [p[1] for p in pts], marker=mk, ms=3.5, lw=1.2, label=names[lang])
        ax.set_xlabel("program size (bytes)"); ax.set_ylabel("time to new behaviour (ms)")
        ax.legend(fontsize=6.5, frameon=False)
        fig.tight_layout(); fig.savefig(os.path.join(rdir, "fig_update.pdf"), bbox_inches="tight"); plt.close(fig)
        made.append("fig_update.pdf")
    return made


def cmd_report(a):
    root = a.out
    labels = sorted(d for d in os.listdir(root) if os.path.isfile(os.path.join(root, d, "meta.json"))
                    and d not in ("warduino", "native", "native_fast", "native_faults", "micropython", "wire")) if os.path.isdir(root) else []
    if not labels:
        sys.exit(f"no results in {root}")
    md = ["# AetherOS benchmark results", "",
          "Every value below was measured on the device named in each run's setup line; values that could not be "
          "measured are marked n/a. Related systems were not run here except WARDuino; their figures are quoted "
          "for context from their papers (other hardware).", ""]
    order = ["conformance", "mptests", "picoctests", "interp", "hostcall", "access", "faults", "escape", "fuzz", "soak",
             "isolation", "update", "devloop", "actuation", "micro", "link", "reboot", "downtime", "reflash"]
    for lab in labels:
        d = os.path.join(root, lab)
        with open(os.path.join(d, "meta.json"), encoding="utf-8") as f:
            meta = json.load(f)
        chip = meta.get("chip", {})
        md += [f"# Run `{lab}`", "",
               f"Setup: {chip.get('model', '?')} | {chip.get('arch', '?')} | {chip.get('rtos', '?')}; transport: "
               f"{meta.get('transport')}; trials {meta.get('trials')}{' (--quick)' if meta.get('quick') else ''}; "
               f"{meta.get('started')} to {meta.get('finished')}"
               + ("; the default 4 s telemetry cron job was paused" if meta.get("telemetry_paused") else "") + ".", ""]
        if meta.get("skipped_http_only"):
            md += [f"Not run over this transport (need Wi-Fi HTTP): {', '.join(meta['skipped_http_only'])}.", ""]
        if meta.get("failed"):
            md += [f"FAILED experiments (see console output): {', '.join(meta['failed'])}.", ""]
        for name in order:
            p = os.path.join(d, f"section_{name}.md")
            if os.path.exists(p):
                with open(p, encoding="utf-8") as f:
                    md += ["#" + f.read(), ""]
        figs = _figures(d, _read_csv(os.path.join(d, "interp.csv")), _read_csv(os.path.join(d, "update_by_size.csv")))
        if figs:
            md += ["Figures: " + ", ".join(figs), ""]
        ao = _read_csv(os.path.join(d, "h2h_aetheros.csv"))
        if ao:
            md += ["## Same-board comparison: AetherOS vs native FreeRTOS C, MicroPython, WARDuino", ""] + \
                  _compare_section(root, ao) + [""]
            wd = _read_csv(os.path.join(root, "warduino", "runs.csv"))
            if wd:
                with open(os.path.join(root, "warduino", "meta.json"), encoding="utf-8") as f:
                    wmeta = json.load(f)
                md += ["### WARDuino details", ""] + _h2h_section(ao, wd, wmeta) + [""]
    first = next((os.path.join(root, l_) for l_ in labels if os.path.exists(os.path.join(root, l_, "faults.csv"))), None)
    sv = _survival_section(root, _read_csv(os.path.join(first, "faults.csv")) if first else None)
    if sv:
        md += ["# Does the node survive bad code? (same fault types, same board)", ""] + sv + [""]
    for d in ("micropython", "native_faults", "native_fast"):
        for f_ in sorted(glob.glob(os.path.join(root, d, "section_*.md"))):
            with open(f_, encoding="utf-8") as fh:
                md += ["#" + fh.read(), ""]
    wl = _wire_section(root)
    if wl:
        md += ["# AetherWire: rule pushed to other boards over ESP-NOW", ""] + wl + [""]
    path = os.path.join(root, "RESULTS.md")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(md) + "\n")
    print(f"report: {path}")


# =============================================================== command line
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--out", default=os.path.join("results", "final"))
    common.add_argument("--pin", type=int, default=2, help="GPIO for actuation and host calls (2 = on-board LED on most DevKits)")
    common.add_argument("--trials", type=int, default=10)
    common.add_argument("--serial", help="USB serial port, e.g. COM8 or /dev/ttyUSB0")
    common.add_argument("--baud", type=int, default=115200)
    common.add_argument("--toolchain", default=os.path.join("results", "final", "wd_toolchain"))
    p = sub.add_parser("run", parents=[common], help="run AetherOS experiments")
    p.add_argument("--host", default="192.168.4.1", help="board address for Wi-Fi HTTP (when --serial is not given)")
    p.add_argument("--password", default=os.environ.get("AETHEROS_PASSWORD", ""))
    p.add_argument("--label", default="esp32")
    p.add_argument("--only", nargs="+", choices=[n for n, _ in EXPERIMENTS])
    p.add_argument("--skip", nargs="+", choices=[n for n, _ in EXPERIMENTS])
    p.add_argument("--quick", action="store_true", help="3 trials, 60 heap runs, skip the 30 s budget faults")
    p.add_argument("--calls", type=int, default=CALLS)
    p.add_argument("--runs", type=int, default=300, help="mixed runs for the heap check")
    p.add_argument("--reboot-trials", type=int, default=3)
    p.add_argument("--image-bytes", type=int, default=1626992, help="size of the flashed firmware image")
    p.add_argument("--reflash-bin", help="app image for the reflash baseline (enables `reflash`)")
    p.add_argument("--flash-port", help="serial port for esptool (default: --serial)")
    p.add_argument("--flash-bauds", default="460800,115200")
    p.add_argument("--fault-reps", type=int, default=1, help="inject each fault N times (paper: 10-20)")
    p.add_argument("--fuzz", type=int, default=200, help="number of fuzzed programs")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--soak-minutes", type=float, default=120)
    p.add_argument("--mp-tests", help="MicroPython checkout (uses tests/basics)")
    p.add_argument("--picoc-tests", help="PicoC checkout (uses tests/)")
    p = sub.add_parser("warduino-setup", parents=[common], help="install the AssemblyScript toolchain, generate the WARDuino sketch")
    p.add_argument("--warduino-dir", required=True)
    p.add_argument("--fqbn", default="esp32:esp32:esp32", help="ESP32 WROOM board; WARDuino's Makefile default is esp32wrover")
    p = sub.add_parser("warduino", parents=[common], help="run the WARDuino half on a board flashed with WARDuino")
    p.add_argument("--emulator", help="path to WARDuino's wdcli for a dry run on Linux/macOS")
    p.add_argument("--build", default="not recorded", help="e.g. 'esp32 core 3.0.7, unmodified, commit 3b1b44c'")
    p = sub.add_parser("native", parents=[common], help="native FreeRTOS C baseline: edit, rebuild, flash, measure")
    p.add_argument("--builder", choices=["auto", "idf", "pio"], default="auto",
                   help="auto (idf.py if available, else PlatformIO), idf, or pio")
    p.add_argument("--pio", help="path to pio/pio.exe if it is not on PATH")
    p.add_argument("--fast", action="store_true", help="fastest native path: app-only flash with esptool at 921.6 kbaud")
    p.add_argument("--project-dir", default=os.path.join("results", "final", "native_project"))
    p.add_argument("--emulator", help="path to Espressif's qemu-system-xtensa for a dry run (Linux/macOS)")
    p = sub.add_parser("micropython", parents=[common], help="stock MicroPython baseline over the raw REPL")
    p.add_argument("--emulator", help="path to Espressif's qemu-system-xtensa (dry run)")
    p.add_argument("--emulator-image", help="merged MicroPython flash image for the emulator")
    p.add_argument("--faults", action="store_true", help="the AetherOS fault types, on stock MicroPython")
    p.add_argument("--escape", action="store_true", help="the Python escape attempts, on stock MicroPython")
    p.add_argument("--mp-tests", help="MicroPython checkout: run tests/basics on stock MicroPython")
    p.add_argument("--fuzz", type=int, default=0, help="number of fuzzed Python programs")
    p.add_argument("--fault-reps", type=int, default=1)
    p.add_argument("--seed", type=int, default=1)
    p = sub.add_parser("native-faults", parents=[common], help="the AetherOS fault types as compiled C on the same board")
    p.add_argument("--builder", choices=["auto", "idf", "pio"], default="auto")
    p.add_argument("--pio")
    p.add_argument("--emulator", help="qemu-system-xtensa for a dry run")
    p.add_argument("--fault-reps", type=int, default=1)
    p = sub.add_parser("wire", parents=[common], help="push rules from one board to another over AetherWire/ESP-NOW")
    p.add_argument("--sender", help="serial port of the pushing board (e.g. COM8)")
    p.add_argument("--receiver", nargs="+", help="serial port(s) of the receiving board(s), e.g. COM9 COM10")
    p.add_argument("--ping", type=int, default=100, help="pings per condition for the radio-impact test (0 = skip)")
    p.add_argument("--password", default=os.environ.get("AETHEROS_PASSWORD", ""))
    sub.add_parser("report", parents=[common], help="(re)write results/final/RESULTS.md from saved results")
    a = ap.parse_args()
    {"run": cmd_run, "warduino-setup": cmd_warduino_setup, "warduino": cmd_warduino, "native": cmd_native,
     "micropython": cmd_micropython, "wire": cmd_wire, "native-faults": cmd_native_faults, "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    main()
