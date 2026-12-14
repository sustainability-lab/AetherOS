"""Board-to-board rule update with wasm3 v0.5.0 (wasm3_espnow firmware).

The control rule is the paper's wasm3 baseline program (as_program 'control'), compiled
with the same AssemblyScript flags on the host. The framed module (0x22 + LEB128 + module)
goes to the sender over USB as one hex line prefixed with 'S'; the sender broadcasts it over
ESP-NOW in 200 B fragments; the receiver loads it and runs main() on arrival.
Timing: first byte to the sender until the receiver prints "WDR <tag>" (host clock).
Host compile time is reported separately.

usage: python b2b_wasm3.py --tx COM29 --rx COM8 --trials 20 --out results/wasm3
"""
import argparse, json, os, statistics, sys, time
import serial

HERE = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.join(HERE, "..", "..", "bench")
sys.path.insert(0, BENCH)
import aetheros_benchmark as B          # noqa: E402

# AssemblyScript toolchain (as-warduino); set up as in bench/aetheros_benchmark.py warduino-setup
TC = os.environ.get("WD_TOOLCHAIN", os.path.join(HERE, "wd_toolchain"))


class Con:
    def __init__(self, port):
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 115200, 0.01
        self.s.dtr = self.s.rts = False
        self.s.open()
        self.buf, self.lines = b"", []

    def pump(self):
        d = self.s.read(8192)
        if d:
            now = time.perf_counter()
            self.buf += d
            while b"\n" in self.buf:
                ln, self.buf = self.buf.split(b"\n", 1)
                self.lines.append((now, ln.decode("utf-8", "replace").strip()))

    def wait(self, pred, timeout, i=None):
        self.pump()
        i = len(self.lines) if i is None else i
        end = time.time() + timeout
        while time.time() < end:
            self.pump()
            for t, ln in self.lines[i:]:
                if pred(ln):
                    return t, ln
            time.sleep(0.002)
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tx", required=True)
    ap.add_argument("--rx", required=True)
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--pin", type=int, default=4)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    tx, rx = Con(a.tx), Con(a.rx)
    for c in (tx, rx):
        c.s.write(b"P\n")
        assert c.wait(lambda l: "W3 pong" in l, 5, 0), f"{c.s.port}: no answer"

    rows = []
    for t in range(a.trials):
        tag = f"W3B{t}r{int(time.time() * 1000) % 100000}"
        src = B.as_program("control", tag, pin=a.pin, th=20.0 if t % 2 else 30.0)
        wasm, c_ms = B.asc_compile(TC, src, f"b2b_{t}")
        framed = bytes([0x22]) + B.leb128(len(wasm)) + wasm
        line = b"S" + framed.hex().upper().encode() + b"\n"
        ti, ri = len(tx.lines), len(rx.lines)
        t0 = time.perf_counter()
        tx.s.write(line)
        sent = tx.wait(lambda l: l.startswith("W3 SENT") or l.startswith("W3 ERROR"), 10, ti)
        got = rx.wait(lambda l: l.startswith("WDR " + tag) or l.startswith("W3 ERROR") or l.startswith("W3 TRAP"), 10, ri)
        ok = bool(got and got[1].startswith("WDR " + tag))
        frames = on_air = None
        if sent and sent[1].startswith("W3 SENT"):
            _, _, frames, on_air = sent[1].split()[:4]
        rows.append({"module_B": len(wasm), "usb_line_B": len(line), "compile_ms": round(c_ms, 1),
                     "frames": int(frames) if frames else None, "on_air_B": int(on_air) if on_air else None,
                     "delivered": ok, "ms": round((got[0] - t0) * 1000, 1) if ok else None,
                     "rx_line": got[1] if got else None})
        print(t, {k: v for k, v in rows[-1].items() if k != "rx_line"}, (got or ("", ""))[1][:60])
        time.sleep(0.6)
    ok = [r["ms"] for r in rows if r["delivered"]]
    summ = {"module_B": statistics.median(r["module_B"] for r in rows), "frames": rows[0]["frames"],
            "on_air_B": rows[0]["on_air_B"], "usb_line_B": rows[0]["usb_line_B"],
            "delivered": f"{len(ok)}/{len(rows)}", "median_ms": statistics.median(ok) if ok else None,
            "min_ms": min(ok) if ok else None, "max_ms": max(ok) if ok else None,
            "compile_ms_median": statistics.median(r["compile_ms"] for r in rows)}
    json.dump({"system": "wasm3 v0.5.0 + ESP-NOW (b2b)", "tx": a.tx, "rx": a.rx, "rows": rows, "summary": summ},
              open(os.path.join(a.out, "summary.json"), "w"), indent=1)
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
