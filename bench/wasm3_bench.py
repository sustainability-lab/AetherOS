"""wasm3 baseline on the same ESP32: the WARDuino head-to-head programs on the wasm3 interpreter.

Everything that defines the measurement is taken from aetheros_benchmark.py unchanged:
the AssemblyScript programs (as_program), the compiler and its flags (asc_compile, ASC_FLAGS),
the workloads (loop N in SIZES, the 8-reading control rule, CALLS base/call iterations), the
serial channel (SerialChannel: DTR/RTS low), the update framing (0x22 + LEB128 + module, hex),
the CSV columns (H2H_HEADER) and the summary formulas (as in _compare_section). Only the
interpreter differs: wasm3 v0.5.0 in a small ESP-IDF host (wasm3_work/fw), flashed beforehand.

usage: python bench/wasm3_bench.py --serial COM8 --trials 20 --build "<firmware description>"
writes results/final/wasm3/{runs.csv, meta.json, section_wasm3.md}
"""
import argparse, csv, json, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aetheros_benchmark as ab                     # noqa: E402


class Wasm3Board:
    def __init__(self, ch):
        self.ch = ch

    def update_and_run(self, wasm, tag, timeout=30):
        """Same message and timing points as aetheros_benchmark.WARDuino.update_and_run."""
        msg = (bytes([0x22]) + ab.leb128(len(wasm)) + wasm).hex().upper().encode() + b"\n"
        t0 = time.perf_counter()
        self.ch.write(msg)
        ack = self.ch.read_until(lambda s: "W3 CHANGE Module" in s or s.startswith("W3 ERROR"), timeout)
        t_ack = time.perf_counter()
        if ack is None or ack.startswith("W3 ERROR"):
            return None, False, (t_ack - t0) * 1000, -1.0, len(msg), ack
        self.ch.write(b"01\n")
        line = self.ch.read_until(lambda s: s.startswith("WDR " + tag) or s.startswith("W3 TRAP"), timeout)
        t_out = time.perf_counter()
        if line and line.startswith("W3 TRAP"):
            return None, True, (t_ack - t0) * 1000, (t_out - t0) * 1000, len(msg), line
        return line, True, (t_ack - t0) * 1000, (t_out - t0) * 1000, len(msg), None


def summary(rows):
    """The workload rows of _compare_section, for this one system."""
    def sel(kind, n=None):
        return [r for r in rows if r[1] == "wasm" and r[2] == kind and r[12] == 1 and (n is None or int(r[3]) == n)]

    out = ["| workload | wasm3 |", "|---|---|"]
    for n in ab.SIZES:
        rs = [r for r in sel("loop", n) if len(r[11].split()) >= 3 and r[11].split()[1].lstrip("-").isdigit()
              and int(r[11].split()[1]) == n * (n - 1)]
        out.append(f"| loop N={n} | " + (f"{ab.fnum(ab.med([float(r[11].split()[2]) / n for r in rs]), '{:.3f}')} us/iter (n={len(rs)})" if rs else "n/a") + " |")
    rs = [r for r in sel("control") if len(r[11].split()) >= 2 and r[11].split()[0] == "1"]
    out.append("| control rule | " + (f"{ab.fnum(ab.med([float(r[11].split()[1]) for r in rs]), '{:.0f}')} us (n={len(rs)})" if rs else "n/a") + " |")
    b = [float(r[11].split()[2]) for r in sel("base") if len(r[11].split()) >= 3]
    c = [float(r[11].split()[2]) for r in sel("call") if len(r[11].split()) >= 3]
    per = (ab.med(c) - ab.med(b)) / ab.CALLS if b and c else float("nan")
    out.append("| GPIO call | " + (f"{per:.2f} us/call" if per == per and per > 0 else ("below resolution" if b and c else "n/a")) + " |")
    rs = sel("control")
    tot = [float(r[8]) for r in rs if float(r[8]) > 0]
    out.append("| edit to new behaviour | " + (f"{ab.fnum(ab.med(tot) / 1000, '{:.2f}')} s" if tot else "n/a") + " |")
    cm = [float(r[5]) for r in rs]
    out.append("| of which host compile/build | " + (f"{ab.fnum(ab.med(cm) / 1000, '{:.2f}')} s" if cm else "n/a") + " |")
    tr = [float(r[7]) for r in rs if float(r[7]) > 0]
    out.append("| of which transfer + run | " + (f"{ab.fnum(ab.med(tr) / 1000, '{:.2f}')} s" if tr else "n/a") + " |")
    out.append("| bytes sent per update | " + (f"{ab.fnum(ab.med([int(r[10]) for r in rs]), '{:.0f}')} B" if rs else "n/a") + " |")
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--serial", required=True)
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--trials", type=int, default=20)
    p.add_argument("--pin", type=int, default=2)
    p.add_argument("--toolchain", default=os.path.join("..", "wasm3_work", "wd_toolchain"))
    p.add_argument("--out", default=os.path.join("results", "final"))
    p.add_argument("--build", default="not recorded")
    a = p.parse_args()
    tc = os.path.abspath(a.toolchain)
    if not os.path.isdir(os.path.join(tc, "node_modules", "as-warduino")):
        sys.exit(f"no AssemblyScript toolchain in {tc}")
    ab.asc_compile(tc, ab.as_program("loop", "BOOT", n=10, pin=a.pin), "boot")      # warm-up, as cmd_warduino does
    ch = ab.SerialChannel(a.serial, a.baud)
    time.sleep(1.0)
    ch.drain()
    ch.write(b"P\n")
    if not ch.read_until(lambda s: s.startswith("W3 pong"), 5):
        sys.exit("no 'W3 pong' from the board: is the wasm3 firmware flashed?")
    board, rows, errors = Wasm3Board(ch), [], []
    print(f"[wasm3] wasm3 on {a.serial}; {a.build}")
    for trial in range(a.trials):
        for kind, n in [("loop", s) for s in ab.SIZES] + [("control", 1), ("base", ab.CALLS), ("call", ab.CALLS)]:
            tag = f"{kind[0].upper()}{n}x{trial}r{int(time.time() * 1000) % 100000}"
            wasm, c_ms = ab.asc_compile(tc, ab.as_program(kind, tag, n=n, pin=a.pin, th=24.0), "bench")
            line, acked, ack_ms, total_ms, sent, err = board.update_and_run(wasm, tag)
            f = line.split() if line else []
            rows.append(["wasm3", "wasm", kind, n, trial, round(c_ms, 1), round(ack_ms, 1), round(total_ms, 1),
                         round(c_ms + total_ms, 1) if line else -1, len(wasm), sent, " ".join(f[3:]), int(line is not None)])
            if err:
                errors.append(f"trial {trial} {kind} {n}: {err}")
            if kind == "loop":
                ok = len(f) >= 6 and f[4].lstrip("-").isdigit() and int(f[4]) == n * (n - 1)
                print(f"  trial {trial} loop N={n:<5d} {'ok' if ok else 'WRONG/NO OUTPUT ' + str(err)}")
    ch.s.close()
    d = os.path.join(a.out, "wasm3")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "runs.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh); w.writerow(ab.H2H_HEADER); w.writerows(rows)
    with open(os.path.join(d, "meta.json"), "w", encoding="utf-8") as fh:
        json.dump({"target": f"wasm3 on {a.serial}", "build": a.build, "trials": a.trials,
                   "when": time.strftime("%Y-%m-%d %H:%M:%S"), "asc_flags": ab.ASC_FLAGS, "pin": a.pin,
                   "errors": errors}, fh, indent=2)
    sm = summary(rows)
    with open(os.path.join(d, "section_wasm3.md"), "w", encoding="utf-8") as fh:
        fh.write("## wasm3: the WARDuino head-to-head modules on wasm3\n\n"
                 f"wasm3 on {a.serial} ({a.build}); same AssemblyScript programs and asc flags as the WARDuino "
                 f"comparison; {a.trials} trials; medians, timed on the chip inside each program.\n\n" + "\n".join(sm) + "\n")
    ok_n = sum(r[-1] for r in rows)
    print(f"  -> {d}/runs.csv ({ok_n}/{len(rows)} runs produced their result line; {len(errors)} errors)")
    print("\n".join(sm))


if __name__ == "__main__":
    main()
