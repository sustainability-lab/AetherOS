"""Board-to-board rule update with stock MicroPython v1.29.0 (its built-in espnow module).

Sender (USB, --tx) gets each program over the raw REPL, as the paper's stock-MicroPython
update test does, and broadcasts it over ESP-NOW in 200 B fragments (the AetherWire payload
size) with a 4 B header. The receiver (--rx) runs main.py: reassemble, exec(). Unsigned:
stock MicroPython has no HMAC. Timing as in the paper's AetherOS wire test: from the first
byte of the command to the sender until the receiver prints the rule's tag line (host clock).

usage: python b2b_micropython.py --tx COM29 --rx COM8 --trials 20 --out results/micropython
"""
import argparse, json, os, statistics, sys, time
import serial

RX_MAIN = r'''
import network, espnow, sys
w = network.WLAN(network.STA_IF); w.active(True); w.config(channel=1)
e = espnow.ESPNow(); e.active(True)
parts = {}
print('RXREADY')
while True:
    h, m = e.recv()
    if not m or m[0] != 82:
        continue
    seq, idx, n = m[1], m[2], m[3]
    d = parts.setdefault(seq, {})
    d[idx] = bytes(m[4:])
    if len(d) == n:
        src = b''.join(d[i] for i in range(n)).decode()
        del parts[seq]
        try:
            exec(src, {})
        except Exception as ex:
            sys.print_exception(ex)
'''
TX_SETUP = r'''
import network, espnow
w = network.WLAN(network.STA_IF); w.active(True); w.config(channel=1)
e = espnow.ESPNow(); e.active(True)
BC = b'\xff' * 6
try:
    e.add_peer(BC)
except OSError:
    pass
seq = 0
def P(src):
    global seq
    b = src.encode(); n = (len(b) + 199) // 200; seq = (seq + 1) & 255
    for i in range(n):
        e.send(BC, bytes([82, seq, i, n]) + b[i * 200:(i + 1) * 200])
    print('SENT', n, len(b) + 4 * n)
print('TXREADY')
'''
RULE = ("from machine import Pin\nTH = {th}\ntemp = 26.5\nPin({pin}, Pin.OUT).value(1 if temp > TH else 0)\n"
        "print('{tag}', 1 if temp > TH else 0)\n")


def sized(size, tag):
    head = f"x = 0\nprint('{tag}', 1)\n# "
    return head + "p" * max(0, size - len(head))


class Con:
    def __init__(self, port):
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 115200, 0.01
        self.s.dtr = self.s.rts = False     # opening must not reset the board
        self.s.open()
        self.buf = b""
        self.lines = []

    def pump(self):
        d = self.s.read(4096)
        if d:
            now = time.perf_counter()
            self.buf += d
            while b"\n" in self.buf:
                ln, self.buf = self.buf.split(b"\n", 1)
                self.lines.append((now, ln.decode("utf-8", "replace").strip()))

    def wait(self, pred, timeout, i=None):
        end = time.time() + timeout
        self.pump()
        i = len(self.lines) if i is None else i
        while time.time() < end:
            self.pump()
            for t, ln in self.lines[i:]:
                if pred(ln):
                    return t, ln
            i = len(self.lines)
            time.sleep(0.002)
        return None

    def raw_enter(self):
        for _ in range(20):                # wait for the REPL (first boot formats the filesystem)
            self.s.write(b"\r\x03")
            time.sleep(0.25)
            if b">>>" in self.s.read(65536):
                break
        self.s.write(b"\r\x03\x03")
        time.sleep(0.2)
        self.s.write(b"\x01")
        time.sleep(0.2)
        self.s.read(65536)
        self.buf, self.lines = b"", []

    def raw_exec(self, code, paced=True):
        b = code.encode()
        for i in range(0, len(b), 32):
            self.s.write(b[i:i + 32])
            if paced:
                time.sleep(0.005)          # the paper paces USB input 32 B / 5 ms for every system
        self.s.write(b"\x04")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tx", required=True)
    ap.add_argument("--rx", required=True)
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--pin", type=int, default=4)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    rx, tx = Con(a.rx), Con(a.tx)
    # receiver: write main.py, reset
    rx.raw_enter()
    rx.raw_exec("f=open('main.py','w')\nf.write(" + repr(RX_MAIN) + ")\nf.close()\nprint('W')\n")
    assert rx.wait(lambda l: "W" in l, 5, 0), "could not write main.py on the receiver"
    rx.s.write(b"\x02")
    time.sleep(0.1)
    rx.s.write(b"\x04")                   # soft reset -> main.py runs
    assert rx.wait(lambda l: "RXREADY" in l, 10, 0), "receiver main.py did not start"
    # sender: set up in the raw REPL
    tx.raw_enter()
    tx.raw_exec(TX_SETUP)
    assert tx.wait(lambda l: "TXREADY" in l, 10, 0), "sender setup failed"
    time.sleep(0.3)

    rows = []

    def push(kind, src, tag):
        rx.pump(); tx.pump()
        ri, ti = len(rx.lines), len(tx.lines)
        cmd = "P(" + repr(src) + ")\n"
        t0 = time.perf_counter()
        tx.raw_exec(cmd)
        sent = tx.wait(lambda l: "SENT" in l or "Error" in l, 5, ti)
        got = None
        end = time.time() + 6
        while time.time() < end and not got:
            rx.pump()
            for t, ln in rx.lines[ri:]:
                if ln.startswith(tag):
                    got = (t, ln)
                    break
            time.sleep(0.002)
        frames = on_air = None
        if sent and "SENT" in sent[1]:
            _, frames, on_air = sent[1][sent[1].index("SENT"):].split()[:3]
        rows.append({"kind": kind, "source_B": len(src.encode()), "frames": int(frames) if frames else None,
                     "on_air_B": int(on_air) if on_air else None, "delivered": got is not None,
                     "ms": round((got[0] - t0) * 1000, 1) if got else None})
        time.sleep(0.6)
        return rows[-1]

    for t in range(a.trials):
        tag = f"MP{t}r{int(time.time() * 1000) % 100000}"
        r = push("rule", RULE.format(th=20.0 if t % 2 else 30.0, pin=a.pin, tag=tag), tag)
        print("rule", t, r)
    for size in (1794,):
        for t in range(max(1, a.trials // 2)):
            tag = f"MS{t}r{int(time.time() * 1000) % 100000}"
            r = push(f"sized{size}", sized(size, tag), tag)
            print("sized", size, t, r)

    summ = {}
    for kind in sorted({r["kind"] for r in rows}):
        rs = [r for r in rows if r["kind"] == kind]
        ok = [r["ms"] for r in rs if r["delivered"]]
        summ[kind] = {"source_B": rs[0]["source_B"], "frames": rs[0]["frames"], "on_air_B": rs[0]["on_air_B"],
                      "delivered": f"{len(ok)}/{len(rs)}", "median_ms": statistics.median(ok) if ok else None,
                      "min_ms": min(ok) if ok else None, "max_ms": max(ok) if ok else None}
    json.dump({"system": "stock MicroPython v1.29.0 espnow", "tx": a.tx, "rx": a.rx, "rows": rows, "summary": summ},
              open(os.path.join(a.out, "summary.json"), "w"), indent=1)
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
