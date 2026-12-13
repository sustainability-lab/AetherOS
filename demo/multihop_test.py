"""paper_demo branch (test-only firmware). multi-hop AetherWire test (relay build in testonly_nobrownout/).

Puts the boards in a line with `wire hear` (each board accepts frames only from its
neighbours), turns the relay on, pushes signed scripts from the first board as a
broadcast, and records on the host when each board reports the script and after how
many hops.

usage: python multihop_test.py --ports COM14 COM19 ... --trials 10 --sizes 40 900 --out DIR
The device password comes from AETHEROS_PASSWORD, or else from the config header the
firmware was built with (--config). It is never printed or written.
"""
import argparse, csv, json, os, re, statistics, sys, threading, time
import serial

sys.stdout.reconfigure(encoding="utf-8", errors="replace")
ARRIVE = re.compile(r"\[AetherWire relay\] script from origin (\S+) counter (\d+) arrived after (\d+) hop\(s\) via (\S+)")
READY = re.compile(r"\[AetherWire\] ready on channel \d+, MAC ([0-9A-F:]{17})")
STATUS = re.compile(r"\[AetherWire relay\] relay=(\w+) .*relayed=(\d+) dups=(\d+) heard_dropped=(\d+) hear=(\S+)")


def password(config):
    pw = os.environ.get("AETHEROS_PASSWORD", "aether-test-7")
    if pw:
        return pw
    m = re.search(r'#define\s+CONFIG_DEVICE_PASS\s+"([^"]*)"', open(config, encoding="utf-8").read())
    if not m:
        sys.exit("no password: set AETHEROS_PASSWORD")
    return m.group(1)


class Board:
    def __init__(self, port, pw):
        self.port = port
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 115200, 0.05
        self.s.dtr = self.s.rts = False          # do not reset the board
        self.s.open()
        self.lines = []                           # (t, line)
        self.lock = threading.Lock()
        self.stop = False
        self.pw = pw
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()

    def _reader(self):
        buf = b""
        while not self.stop:
            try:
                d = self.s.read(4096)
            except serial.SerialException:
                break
            if not d:
                continue
            now = time.perf_counter()
            buf += d
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                txt = ln.decode("utf-8", "replace").strip()
                if txt:
                    with self.lock:
                        self.lines.append((now, txt))

    def mark(self):
        with self.lock:
            return len(self.lines)

    def since(self, i):
        with self.lock:
            return list(self.lines[i:])

    def send(self, cmd):
        self.s.write((cmd + "\n").encode())
        self.s.flush()

    def cmd(self, cmd, pattern, timeout=4.0):
        i = self.mark()
        self.send(cmd)
        rx = re.compile(pattern)
        end = time.time() + timeout
        while time.time() < end:
            for _, ln in self.since(i):
                m = rx.search(ln)
                if m:
                    return m
            time.sleep(0.02)
        return None

    def auth(self):
        i = self.mark()
        self.send("AUTH " + self.pw)
        end = time.time() + 4
        while time.time() < end:
            for _, ln in self.since(i):
                if "UNLOCKED" in ln.upper() or "authenticated" in ln.lower():
                    return True
            time.sleep(0.05)
        return self.cmd("free", r"SRAM Free", 3) is not None

    def close(self):
        self.stop = True
        time.sleep(0.1)
        self.s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ports", nargs="+", required=True, help="chain order; first port is the origin")
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--sizes", type=int, nargs="+", default=[40, 900], help="script source bytes")
    ap.add_argument("--gap", type=float, default=1.5, help="seconds between pushes")
    ap.add_argument("--wait", type=float, default=3.0, help="seconds to collect arrivals")
    ap.add_argument("--config", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                      "AetherOS", "src", "aetheros_config.h"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--control", action="store_true", help="also run with the relay off")
    ap.add_argument("--builtin-chain", action="store_true",
                    help="chain is set in firmware; --ports are just the boards on USB (first = origin)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    pw = password(a.config)

    boards = [Board(p, pw) for p in a.ports]
    try:
        macs = []
        for b in boards:
            if not b.auth():
                sys.exit(f"{b.port}: could not unlock the console")
            m = b.cmd("wire init", READY.pattern, 5)
            if not m:
                sys.exit(f"{b.port}: wire init gave no MAC")
            macs.append(m.group(1))
            print(f"{b.port}: radio MAC {m.group(1)}")

        def topology(relay):
            if a.builtin_chain:
                for b in boards:
                    st = b.cmd("wire relay", STATUS.pattern)
                    if not st:
                        sys.exit(f"{b.port}: relay status not available (is the chain build flashed?)")
                    print(f"{b.port}: built-in chain, relay={st.group(1)} hears {st.group(5)}")
                return
            for k, b in enumerate(boards):
                nb = [macs[j] for j in (k - 1, k + 1) if 0 <= j < len(boards)]
                st = b.cmd("wire hear " + " ".join(nb), STATUS.pattern)
                st = b.cmd("wire relay " + ("on" if relay else "off"), STATUS.pattern)
                if not st:
                    sys.exit(f"{b.port}: relay command not recognised (is the relay build flashed?)")
                print(f"{b.port}: relay={st.group(1)} hears {st.group(5)}")

        rows = []

        def run(label, relay):
            topology(relay)
            for size in a.sizes:
                for t in range(a.trials):
                    name = f"mh{size}_{t}.py"
                    body = "x = 0\\n" + "# " + "p" * max(0, size - 10)
                    body = body[:size + 2]
                    marks = [b.mark() for b in boards]
                    t0 = time.perf_counter()
                    boards[0].send(f"wire push * {name} {body}")
                    time.sleep(a.wait)
                    for k, b in enumerate(boards[1:], start=1):
                        hit = None
                        for ts, ln in b.since(marks[k]):
                            m = ARRIVE.search(ln)
                            if m:
                                hit = (ts, m)
                                break
                        rows.append({
                            "run": label, "size": size, "trial": t, "board": b.port, "chain_pos": k,
                            "delivered": int(hit is not None),
                            "hops": int(hit[1].group(3)) if hit else "",
                            "via": hit[1].group(4) if hit else "",
                            "host_ms": round((hit[0] - t0) * 1000, 1) if hit else "",
                        })
                    got = sum(r["delivered"] for r in rows[-(len(boards) - 1):])
                    print(f"[{label}] size {size} trial {t}: {got}/{len(boards) - 1} boards")
                    time.sleep(max(0.0, a.gap - 0.0))

        run("relay", True)
        if a.control:
            run("control_no_relay", False)

        stats = []
        for b in boards:
            st = b.cmd("wire relay", STATUS.pattern)
            stats.append({"port": b.port, "relayed": st.group(2) if st else "", "dups": st.group(3) if st else "",
                          "heard_dropped": st.group(4) if st else ""})
            if not a.builtin_chain:
                b.cmd("wire hear clear", STATUS.pattern)
                b.cmd("wire relay off", STATUS.pattern)

        with open(os.path.join(a.out, "runs.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        summary = {"ports": a.ports, "radio_macs": macs, "relay_counters": stats, "by_position": []}
        for label in sorted({r["run"] for r in rows}):
            for size in a.sizes:
                for k in range(1, len(boards)):
                    rs = [r for r in rows if r["run"] == label and r["size"] == size and r["chain_pos"] == k]
                    ok = [r for r in rs if r["delivered"]]
                    ms = sorted(r["host_ms"] for r in ok)
                    summary["by_position"].append({
                        "run": label, "size": size, "chain_pos": k, "port": a.ports[k],
                        "delivered": f"{len(ok)}/{len(rs)}",
                        "hops": sorted({r["hops"] for r in ok}),
                        "host_ms_median": statistics.median(ms) if ms else None,
                        "host_ms_min": ms[0] if ms else None, "host_ms_max": ms[-1] if ms else None,
                    })
        with open(os.path.join(a.out, "summary.json"), "w") as f:
            json.dump(summary, f, indent=1)
        for s in summary["by_position"]:
            print(f"{s['run']:17s} size {s['size']:4d} pos {s['chain_pos']} {s['port']:6s} "
                  f"delivered {s['delivered']:6s} hops {s['hops']} median {s['host_ms_median']} ms")
        for s in stats:
            print(f"{s['port']}: relayed={s['relayed']} dups={s['dups']} heard_dropped={s['heard_dropped']}")
    finally:
        for b in boards:
            b.close()


if __name__ == "__main__":
    main()
