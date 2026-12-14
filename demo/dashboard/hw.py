"""Boards on USB serial, and a simulator that speaks the same console protocol.

Experiments only send console commands and read console lines, so the same code runs
against real boards (RealBoard) or the simulated chain (SimBoard).
"""
import json, math, os, random, re, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
CHAIN = [m.lower() for m in json.load(open(os.path.join(HERE, "..", "chain.json")))["positions"]]
PW = os.environ.get("AETHEROS_PASSWORD", "aether-test-7")

ARRIVE = re.compile(r"\[AetherWire relay\] script from origin (\S+) counter (\d+) arrived after (\d+) hop\(s\) via (\S+)")
PUSHED = re.compile(r"pushed '(\S+)' \((\d+) B source\) to \S+: (\d+) frames, (\d+) B to ESP-NOW")
PING = re.compile(r"ping sent=(\d+) recv=(\d+) rtt_us min=(-?\d+) p50=(-?\d+) p95=(-?\d+) max=(-?\d+)")
RELAY = re.compile(r"\[AetherWire relay\] relay=(\w+) ttl=(\d+) relayed=(\d+) dups=(\d+) heard_dropped=(\d+) "
                   r"tx_retries=(\d+) tx_fail=(\d+) jobs_dropped=(\d+) coalesced=(\d+)")
CHAINLINE = re.compile(r"chain position (\d+) \(([^)]*)\), prev=(\S+) next=(\S+)")
NOISE = re.compile(r"Telemetry:")          # the firmware's 4 s demo cron job


def radio_mac(base):
    v = int(base.replace(":", ""), 16) + 1
    return ":".join(f"{(v >> s) & 0xFF:02X}" for s in range(40, -8, -8))


class LineBoard:
    """Keeps every console line with its host arrival time; publishes each line."""

    def __init__(self, port, publish):
        self.port = port
        self.publish = publish
        self.lines = []
        self.lock = threading.Lock()
        self.pos = None
        self.status = "opening"

    def _got(self, txt, now=None):
        now = now or time.perf_counter()
        with self.lock:
            self.lines.append((now, txt))
            if len(self.lines) > 20000:
                del self.lines[:5000]
                self._trimmed = getattr(self, "_trimmed", 0) + 5000
        self.publish({"t": "log", "port": self.port, "pos": self.pos, "dir": "rx",
                      "line": txt.replace(PW, "••••"), "noise": bool(NOISE.search(txt))})

    def mark(self):
        with self.lock:
            return len(self.lines) + getattr(self, "_trimmed", 0)

    def since(self, i):
        with self.lock:
            off = getattr(self, "_trimmed", 0)
            return list(self.lines[max(0, i - off):])

    def send(self, cmd):
        shown = cmd.replace(PW, "••••")
        if len(shown) > 160:
            shown = shown[:160] + f"… ({len(cmd)} chars)"
        self.publish({"t": "log", "port": self.port, "pos": self.pos, "dir": "tx", "line": shown})
        self._write(cmd)

    def cmd(self, cmd, pattern, timeout=4.0):
        i = self.mark()
        self.send(cmd)
        return self.wait(i, pattern, timeout)

    def wait(self, i, pattern, timeout):
        rx = re.compile(pattern) if isinstance(pattern, str) else pattern
        end = time.time() + timeout
        while time.time() < end:
            for _, ln in self.since(i):
                m = rx.search(ln)
                if m:
                    return m
            time.sleep(0.01)
        return None

    def auth(self):
        i = self.mark()
        self.send("AUTH " + PW)
        if self.wait(i, r"(?i)unlocked|authenticated", 3):
            return True
        return self.cmd("free", r"SRAM Free", 2) is not None

    def identify(self):
        """AUTH, then read the chain position. Returns True when the console answers."""
        if not self.auth():
            self.status = "no answer"
            return False
        m = self.cmd("chain", CHAINLINE, 3)
        self.pos = int(m.group(1)) if m else None
        self.status = "ready" if m else "no chain set"
        return True

    def relay_counters(self):
        m = self.cmd("wire relay", RELAY, 3)
        if not m:
            return None
        keys = ["relay", "ttl", "relayed", "dups", "heard_dropped", "tx_retries", "tx_fail", "jobs_dropped", "coalesced"]
        return {k: (v if k == "relay" else int(v)) for k, v in zip(keys, m.groups())}

    def info(self):
        return {"port": self.port, "pos": self.pos, "status": self.status,
                "mac": CHAIN[self.pos] if self.pos is not None and self.pos < len(CHAIN) else None}


class RealBoard(LineBoard):
    def __init__(self, port, publish):
        super().__init__(port, publish)
        import serial
        self._serial = serial
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 115200, 0.05
        self.s.dtr = self.s.rts = False          # opening must not reset the board
        self.s.open()
        self.stop = False
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()

    def _reader(self):
        buf = b""
        while not self.stop:
            try:
                d = self.s.read(4096)
            except Exception:
                self.status = "disconnected"
                self.publish({"t": "board", "board": self.info()})
                break
            if not d:
                continue
            now = time.perf_counter()
            buf += d
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                txt = ln.decode("utf-8", "replace").strip()
                if txt:
                    self._got(txt, now)

    def _write(self, cmd):
        self.s.write((cmd + "\n").encode())
        self.s.flush()

    def reset(self):
        """Pulse EN through RTS (the board reboots; also leaves ROM download mode)."""
        self.s.rts = True
        time.sleep(0.1)
        self.s.rts = False

    def close(self):
        self.stop = True
        time.sleep(0.1)
        try:
            self.s.close()
        except Exception:
            pass


# ---------------------------------------------------------------- simulator
class SimWorld:
    """Ten boards in a line. Latency model fitted to the measured 10-board results:
    about 13 ms per hop for one frame, about 6.3 ms more per hop for each further
    frame, and a queue at each hop when pushes come faster than ~60 ms apart."""

    N = 10

    def __init__(self):
        self.boards = {}
        self.counter = {}
        self.busy_until = 0.0
        self.relayed = [0] * self.N
        self.coalesced = [0] * self.N

    def later(self, delay, fn):
        t = threading.Timer(max(0.0, delay), fn)
        t.daemon = True
        t.start()

    def push(self, src, name, code):
        payload = len(name) + len(code) + 32
        frames = max(1, math.ceil(payload / 200))
        on_air = payload + frames * 15
        b = self.boards.get(src)
        b._say(f"[AetherWire] pushed '{name}' ({len(code)} B source) to FF:FF:FF:FF:FF:FF: {frames} frames, {on_air} B to ESP-NOW", 0.004)
        self.counter[src] = self.counter.get(src, 0) + 1
        ctr = self.counter[src]
        hops = self.N - 1
        lat = (hops * 13.0 + hops * (frames - 1) * 6.3) / 1000 + random.gauss(0.004, 0.003)
        now = time.perf_counter()
        service = 0.045 + 0.02 * (frames - 1)
        arrive = max(now + lat, self.busy_until + service)
        if self.busy_until > now:
            for k in range(1, self.N - 1):
                self.coalesced[k] += 1
        self.busy_until = arrive
        for k in range(1, self.N - 1):
            self.relayed[k] += 1
        dst = self.N - 1 if src == 0 else 0
        via = radio_mac(CHAIN[self.N - 2 if dst == self.N - 1 else 1])
        origin = radio_mac(CHAIN[src])
        lang = "python" if name.endswith(".py") else "c" if name.endswith(".c") else "aether"

        def deliver():
            d = self.boards.get(dst)
            if not d:
                return
            d._say(f"[AetherWire relay] script from origin {origin} counter {ctr} arrived after {hops} hop(s) via {via}", 0)
            out = sim_run(lang, code.replace("\\n", "\n"))
            lines = [f"[AetherWire OTA] Ran '{name}' ({lang})"] + out[0] + [f"[AetherWire OTA] Done '{name}'"]
            d.world.later(0.03 + out[1], lambda: [d._got(x) for x in lines])
        self.later(arrive - now, deliver)


def sim_run(lang, code, budget_s=3.0):
    """A stand-in for the interpreters: recognises the demo's preset programs."""
    c = code.replace(" ", "")
    if re.search(r"whileTrue|while\(1\)|while1:|for\(;;\)|loop\{", c):
        return (["Error: script stopped (exceeded execution budget).",
                 f"✗ {lang} run stopped by the time budget after {budget_s:.3f} s; node still running"], budget_s)
    if re.search(r"/0\b|//0\b|%0\b", c):
        return (["ZeroDivisionError: divide by zero" if lang == "python" else "Error: division by zero",
                 "✗ run ended with an error; node still running"], 0.01)
    if "NULL" in code or "(int*)0" in c:
        return (["Error: pointer outside the run's memory (NULL dereference blocked)",
                 "✗ run ended with an error; node still running"], 0.01)
    if re.search(r"deff\(\w*\):returnf\(|intf\(\)\{returnf\(\)", c):
        return (["RuntimeError: maximum recursion depth exceeded", "✗ run ended with an error; node still running"], 0.05)
    if "0x3FF480B0" in code or "efuse" in code.lower():
        return (["Error: register write outside the allow-list blocked", "✗ run ended with an error; node still running"], 0.01)
    prints = re.findall(r"print\((.*)\)", code)
    out = [f"(simulated output) {p}" for p in prints] or ["(simulated) program ran"]
    us = int(len(code) * 2.9 + 400)
    out.append(f"✓ {lang} (simulator) interpreted on-device in {us} us")
    return (out, us / 1e6)


class SimBoard(LineBoard):
    def __init__(self, port, pos, world, publish):
        super().__init__(port, publish)
        self.world = world
        self.sim_pos = pos
        world.boards[pos] = self
        self.unlocked = False

    def _say(self, txt, delay=0.0):
        if delay <= 0:
            self._got(txt)
        else:
            self.world.later(delay, lambda: self._got(txt))

    def reset(self):
        self._say("ets Jun  8 2016 00:22:57 (simulated reset)", 0.05)
        self.unlocked = False

    def close(self):
        pass

    def _write(self, cmd):
        w, k = self.world, self.sim_pos
        if cmd.startswith("AUTH "):
            ok = cmd[5:] == PW
            self.unlocked = ok
            self._say("[SECURITY] USB Console UNLOCKED. Authenticated session active." if ok else "[SECURITY] bad password", 0.02)
        elif cmd == "chain":
            prev = CHAIN[k - 1].upper() if k > 0 else "-"
            nxt = CHAIN[k + 1].upper() if k < w.N - 1 else "-"
            self._say(f"[TEST-ONLY] chain position {k} (set over console), prev={prev} next={nxt}", 0.01)
            self._relay(0.012)
        elif cmd.startswith("wire relay"):
            self._relay(0.01)
        elif cmd.startswith("wire push * "):
            parts = cmd[len("wire push * "):].split(" ", 1)
            w.push(k, parts[0], parts[1] if len(parts) > 1 else "")
        elif cmd.startswith("wire ping "):
            a = cmd.split()
            n, gap = int(a[3]), int(a[4])
            rtts = sorted(random.gauss(6900, 250) for _ in range(n))
            self._say(f"[AetherWire] ping sent={n} recv={n} rtt_us min={int(rtts[0])} p50={int(rtts[n // 2])} "
                      f"p95={int(rtts[int(n * .95) - 1])} max={int(rtts[-1])}", n * gap / 1000 + 0.05)
        elif cmd.startswith("RUN:"):
            lang, _, code = cmd[4:].partition(":")
            out, dur = sim_run(lang, code.replace("\\n", "\n"))
            w.later(dur + 0.02, lambda: [self._got(x) for x in out])
        elif cmd == "free":
            self._say(f"SRAM Free: {72832 + random.randint(-64, 64)} bytes", 0.01)
        elif cmd.startswith("wtest "):
            a = cmd.split()
            pos, trials, reboots = int(a[1]), int(a[2]) if len(a) > 2 else 5, int(a[3]) if len(a) > 3 else 1
            t = 0.4
            self._say(f"WT join AetherOS_P{pos} ms={int(random.gauss(1900, 200))}", t)
            for i in range(trials):
                t += 0.3
                self._say(f"WT ping {i} us={int(random.gauss(255000, 8000))} status=200", t)
            for i in range(trials):
                t += 0.4
                self._say(f"WT link {i} bytes=4000 us={int(random.gauss(262000, 9000))} Bps={int(random.gauss(15300, 500))} status=200", t)
            for i in range(reboots):
                t += 2.5
                self._say(f"WT reboot {i} to_service_ms={int(random.gauss(2350, 150))}", t)
            self._say("WT done", t + 0.1)
        else:
            self._say(f"[AetherOS UART] (simulator) ok: {cmd[:40]}", 0.01)

    def _relay(self, delay):
        k, w = self.sim_pos, self.world
        self._say(f"[AetherWire relay] relay=on ttl=12 relayed={w.relayed[k]} dups={w.relayed[k] and random.randint(0, 2)} "
                  f"heard_dropped=0 tx_retries=0 tx_fail=0 jobs_dropped=0 coalesced={w.coalesced[k]} nbrs=1 hear=1", delay)


# ---------------------------------------------------------------- fleet
class Fleet:
    def __init__(self, publish):
        self.publish = publish
        self.mode = "live"
        self.boards = {}
        self.lock = threading.RLock()

    def close_all(self):
        with self.lock:
            for b in self.boards.values():
                b.close()
            self.boards = {}

    def set_mode(self, mode):
        self.close_all()
        self.mode = mode
        return self.scan()

    def scan(self):
        with self.lock:
            self.close_all()
            if self.mode == "sim":
                world = SimWorld()
                for pos, port in ((0, "SIM-P0"), (9, "SIM-P9")):
                    self.boards[port] = SimBoard(port, pos, world, self.publish)
            else:
                from serial.tools import list_ports
                for p in list_ports.comports():
                    if p.vid is None:          # built-in serial ports (e.g. Intel AMT)
                        continue
                    try:
                        self.boards[p.device] = RealBoard(p.device, self.publish)
                    except Exception as e:
                        self.publish({"t": "log", "port": p.device, "dir": "rx", "line": f"cannot open: {e}"})
            threads = [threading.Thread(target=b.identify) for b in self.boards.values()]
            for t in threads:
                t.start()
            for t in threads:
                t.join(8)
            return self.infos()

    def infos(self):
        return sorted((b.info() for b in self.boards.values()), key=lambda x: (x["pos"] is None, x["pos"] or 0, x["port"]))

    def by_pos(self, pos):
        for b in self.boards.values():
            if b.pos == pos:
                return b
        return None

    def get(self, port):
        return self.boards.get(port)

    def ends(self):
        placed = sorted((b for b in self.boards.values() if b.pos is not None), key=lambda b: b.pos)
        if len(placed) < 2:
            return None, None
        return placed[0], placed[-1]
