"""The experiments behind the paper's Table IV and the booth demo, as steps the UI can watch.

Each experiment publishes events while it runs and returns a result dict that is saved
under results/. Times are host times, as in the paper: from the push command at the
first board to the last board's arrival message, including USB serial at both ends.
"""
import json, os, re, statistics, threading, time
from hw import ARRIVE, PUSHED, PING, NOISE

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(HERE, "results")

# Measured on the 10-board chain (demo/README.md, paper Table IV)
PAPER = {
    "sizes": {40: 119, 400: 179, 800: 310, 1200: 434, 1600: 561, 1900: 630},
    "reverse": {40: 119, 900: 369},
    "burst50": 526,
    "gaps": {20: 820, 50: 594, 150: 425, 300: 229},
    "ping_ms": 6.9,
}
EXT = {"python": "py", "c": "c", "aether": "ae"}


class Stopped(Exception):
    pass


def body_of(size):
    """A Python program of about `size` bytes (same filler as the paper's tests)."""
    return "x = 0\\n# " + "p" * max(0, size - 9)


def enc(code):
    """Console form: one line, newlines as \\n."""
    return code.replace("\r\n", "\n").replace("\n", "\\n")


def med(v):
    return round(statistics.median(v), 1) if v else None


class Runner:
    def __init__(self, fleet, publish):
        self.fleet = fleet
        self.publish = publish
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.current = None
        self.seq = 0

    # ------------------------------------------------------------ plumbing
    def start(self, name, params):
        if not self.lock.acquire(blocking=False):
            return {"error": f"'{self.current}' is still running"}
        fn = getattr(self, "x_" + name, None)
        if fn is None:
            self.lock.release()
            return {"error": f"unknown experiment {name}"}
        self.stop.clear()
        self.current = name
        self.seq += 1
        run_id = f"{time.strftime('%Y%m%d-%H%M%S')}_{name}"

        def go():
            self.publish({"t": "exp_start", "exp": name, "id": run_id, "params": params})
            try:
                res = fn(**params)
                res.update({"experiment": name, "id": run_id, "mode": self.fleet.mode, "params": params,
                            "time": time.strftime("%Y-%m-%d %H:%M:%S")})
                os.makedirs(RESULTS, exist_ok=True)
                with open(os.path.join(RESULTS, run_id + ".json"), "w") as f:
                    json.dump(res, f, indent=1)
                self.publish({"t": "exp_done", "exp": name, "id": run_id, "result": res})
            except Stopped:
                self.publish({"t": "exp_done", "exp": name, "id": run_id, "stopped": True})
            except Exception as e:
                self.publish({"t": "exp_done", "exp": name, "id": run_id, "error": str(e)})
            finally:
                self.current = None
                self.lock.release()
        threading.Thread(target=go, daemon=True).start()
        return {"ok": True, "id": run_id}

    def check(self):
        if self.stop.is_set():
            raise Stopped()

    def sleep(self, s):
        if self.stop.wait(s):
            raise Stopped()

    def ends(self, direction="forward"):
        a, b = self.fleet.ends()
        if not a:
            raise RuntimeError("Need two boards on USB with chain positions (normally P0 and P9).")
        return (a, b) if direction == "forward" else (b, a)

    def one_push(self, src, dst, name, code, wait=4.0, want_output=False):
        """Send one signed push from src; wait for dst to report it. Returns a dict."""
        self.publish({"t": "push", "src": src.pos, "dst": dst.pos, "name": name, "bytes": len(code)})
        m_src, m_dst = src.mark(), dst.mark()
        t0 = time.perf_counter()
        src.send(f"wire push * {name} {code}")
        hit = None
        end = time.time() + wait
        while time.time() < end and hit is None:
            for ts, ln in dst.since(m_dst):
                m = ARRIVE.search(ln)
                if m:
                    hit = (ts, m)
                    break
            if hit is None:
                time.sleep(0.005)
        frames = on_air = None
        for _, ln in src.since(m_src):
            m = PUSHED.search(ln)
            if m:
                frames, on_air = int(m.group(3)), int(m.group(4))
        r = {"name": name, "src": src.pos, "dst": dst.pos, "source_B": len(code.replace("\\n", "\n")),
             "frames": frames, "on_air_B": on_air, "delivered": hit is not None,
             "ms": round((hit[0] - t0) * 1000, 1) if hit else None,
             "hops": int(hit[1].group(3)) if hit else None, "counter": int(hit[1].group(2)) if hit else None}
        self.publish({"t": "arrive", **r})
        if hit and want_output:
            r["output"] = self.collect_ota(dst, m_dst, name, 4.0)
        return r

    def collect_ota(self, board, mark, name, wait):
        """Lines between "[AetherWire OTA] Ran 'name'" and "Done 'name'" on the receiver."""
        end = time.time() + wait
        while time.time() < end:
            out, inside = [], False
            for _, ln in board.since(mark):
                if f"Ran '{name}'" in ln:
                    inside = True
                    continue
                if f"Done '{name}'" in ln:
                    return out
                if inside and not NOISE.search(ln):
                    out.append(ln)
            time.sleep(0.02)
        return out + ["(no end marker yet; the rule may still be running)"]

    # ------------------------------------------------------------ experiments
    def x_push(self, code, lang="python", direction="forward"):
        """Push one rule end to end and show what it printed on the far board."""
        src, dst = self.ends(direction)
        name = f"ui{self.seq}.{EXT.get(lang, 'py')}"
        r = self.one_push(src, dst, name, enc(code), wait=6.0, want_output=True)
        return {"push": r}

    def x_run_local(self, port, code, lang="python", budget_wait=40):
        """Run a program on one USB board (RUN:<lang>:<code>), then check the node still answers."""
        b = self.fleet.get(port)
        if not b:
            raise RuntimeError(f"no board on {port}")
        i = b.mark()
        t0 = time.perf_counter()
        b.send(f"RUN:{lang}:{enc(code)}")
        out, last, first = [], None, None
        end = time.time() + budget_wait
        while time.time() < end:
            self.check()
            got = [(ts, ln) for ts, ln in b.since(i) if not NOISE.search(ln)]
            if got:
                first = first or got[0][0]
                if len(got) != len(out):
                    out = got
                    last = time.time()
                    self.publish({"t": "local_out", "port": port, "lines": [ln for _, ln in out],
                                  "elapsed_s": round(time.perf_counter() - t0, 2)})
                if any("interpreted on-device" in ln or "node still running" in ln for _, ln in out) or \
                        (last and time.time() - last > 0.8):
                    break
            else:
                self.publish({"t": "local_wait", "port": port, "elapsed_s": round(time.perf_counter() - t0, 1)})
            time.sleep(0.1)
        alive = b.cmd("free", r"SRAM Free|Free", 3)
        return {"port": port, "lang": lang, "output": [ln for _, ln in out],
                "seconds_to_output": round(first - t0, 3) if first else None,
                "node_alive_after": alive is not None}

    def x_ping(self, count=100, interval_ms=20, size=32):
        """ESP-NOW round trip from each end to its neighbour (one hop)."""
        from hw import CHAIN, radio_mac
        a, b = self.ends()
        res = []
        for bd, nb in ((a, a.pos + 1), (b, b.pos - 1)):
            self.check()
            m = bd.cmd(f"wire ping {radio_mac(CHAIN[nb])} {count} {interval_ms} {size}", PING, count * interval_ms / 1000 + 10)
            row = {"from": bd.pos, "to": nb}
            if m:
                v = [int(x) for x in m.groups()]
                row.update({"sent": v[0], "recv": v[1], "min_ms": v[2] / 1000, "p50_ms": v[3] / 1000,
                            "p95_ms": v[4] / 1000, "max_ms": v[5] / 1000})
            res.append(row)
            self.publish({"t": "row", "exp": "ping", "row": row})
        return {"rows": res, "paper_ms": PAPER["ping_ms"]}

    def _sweep(self, exp, src, dst, sizes, reps, gap):
        rows = []
        for size in sizes:
            lat, frames, hops = [], None, set()
            for r in range(reps):
                self.check()
                p = self.one_push(src, dst, f"{exp[:2]}{size}_{r}_{self.seq}.py", body_of(size))
                frames = p["frames"] or frames
                if p["delivered"]:
                    lat.append(p["ms"])
                    hops.add(p["hops"])
                self.publish({"t": "point", "exp": exp, "x": size, "y": p["ms"], "ok": p["delivered"]})
                self.sleep(gap)
            row = {"size_B": size, "frames": frames, "delivered": len(lat), "of": reps, "hops": sorted(hops),
                   "median_ms": med(lat), "min_ms": min(lat) if lat else None, "max_ms": max(lat) if lat else None,
                   "paper_ms": PAPER["sizes" if exp == "sizes" else "reverse"].get(size)}
            rows.append(row)
            self.publish({"t": "row", "exp": exp, "row": row})
        return rows

    def x_sizes(self, sizes=(40, 400, 800, 1200, 1600, 1900), reps=10, gap=0.8):
        """Push sizes first board to last (paper Table IV, first block)."""
        a, b = self.ends()
        return {"rows": self._sweep("sizes", a, b, [int(s) for s in sizes], int(reps), float(gap))}

    def x_reverse(self, sizes=(40, 900), reps=10, gap=0.8):
        """The same pushes from the last board to the first."""
        b, a = self.ends("reverse")
        return {"rows": self._sweep("reverse", b, a, [int(s) for s in sizes], int(reps), float(gap))}

    def _burst(self, count, gap_ms, exp="burst"):
        a, b = self.ends()
        m_b = b.mark()
        sends = []
        self.publish({"t": "burst_start", "exp": exp, "count": count, "gap_ms": gap_ms})
        for i in range(count):
            self.check()
            sends.append(time.perf_counter())
            self.publish({"t": "push", "src": a.pos, "dst": b.pos, "name": f"burst_{i}", "bytes": 40, "burst": True})
            a.send(f"wire push * b{i}_{self.seq}.py {body_of(40)}")
            time.sleep(gap_ms / 1000)
        # collect arrivals while they come in; stop 3 s after the last one
        seen, last_new, end = {}, time.time(), time.time() + 30
        while time.time() < end and time.time() - last_new < 3 and len(seen) < count:
            for ts, ln in b.since(m_b):
                m = ARRIVE.search(ln)
                if m and int(m.group(2)) not in seen:
                    seen[int(m.group(2))] = (ts, int(m.group(3)))
                    last_new = time.time()
                    k = len(seen) - 1
                    self.publish({"t": "point", "exp": exp, "x": k, "y": round((ts - sends[min(k, len(sends) - 1)]) * 1000, 1),
                                  "ok": True, "gap_ms": gap_ms})
                    self.publish({"t": "arrive", "src": a.pos, "dst": b.pos, "delivered": True, "hops": int(m.group(3)),
                                  "ms": None, "burst": True})
            time.sleep(0.02)
        ctrs = sorted(seen)
        lat = []
        if len(ctrs) == count:      # counters are in send order, so latencies line up
            lat = [(seen[c][0] - sends[i]) * 1000 for i, c in enumerate(ctrs)]
        return {"count": count, "gap_ms": gap_ms, "delivered": len(seen),
                "send_span_ms": round((sends[-1] - sends[0]) * 1000), "hops": sorted({h for _, h in seen.values()}),
                "median_ms": med(lat), "max_ms": round(max(lat), 1) if lat else None,
                "counters_last_board": b.relay_counters()}

    def x_burst(self, count=50, gap_ms=60):
        """N pushes back to back from the first board."""
        r = self._burst(int(count), float(gap_ms))
        r["paper_ms"] = PAPER["burst50"] if int(count) == 50 else None
        self.publish({"t": "row", "exp": "burst", "row": r})
        return r

    def x_gaps(self, gaps=(20, 50, 150, 300), count=30, pause=4):
        """Bursts of `count` pushes at several gaps (README table)."""
        rows = []
        for g in gaps:
            self.check()
            r = self._burst(int(count), float(g), exp="gaps")
            r["paper_ms"] = PAPER["gaps"].get(int(g))
            rows.append(r)
            self.publish({"t": "row", "exp": "gaps", "row": r})
            self.sleep(float(pause))
        return {"rows": rows}

    def x_counters(self):
        """Relay counters of every board on USB."""
        rows = []
        for b in list(self.fleet.boards.values()):
            c = b.relay_counters()
            row = {"port": b.port, "pos": b.pos, **(c or {"error": "no answer"})}
            rows.append(row)
            self.publish({"t": "row", "exp": "counters", "row": row})
        return {"rows": rows}

    def x_wifi(self, tester, targets=(1,), trials=5, reboots=1):
        """A USB board joins each target's AetherOS_P<k> network and times its HTTP API (wtest)."""
        b = self.fleet.get(tester)
        if not b:
            raise RuntimeError(f"no board on {tester}")
        out = []
        for pos in targets:
            self.check()
            i = b.mark()
            b.send(f"wtest {int(pos)} {int(trials)} {int(reboots)}")
            r = {"target": int(pos), "join_ms": None, "ping_ms": [], "upload_Bps": [], "reboot_ms": [], "errors": []}
            end = time.time() + 60 + int(reboots) * 100
            seen = 0
            done = False
            while time.time() < end and not done:
                self.check()
                lines = [ln for _, ln in b.since(i) if ln.startswith("WT ")]
                for t in lines[seen:]:
                    if m := re.match(r"WT join \S+ ms=(\d+)", t):
                        r["join_ms"] = int(m.group(1))
                    elif m := re.match(r"WT ping (\d+) us=(\d+) status=(\d+)(.*)", t):
                        if m.group(3) == "200" and "err" not in m.group(4).lower():
                            r["ping_ms"].append(int(m.group(2)) / 1000)
                    elif m := re.match(r"WT link (\d+) bytes=(\d+) us=(\d+) Bps=(\d+) status=(\d+)(.*)", t):
                        if m.group(5) == "200" and "err" not in m.group(6).lower():   # extra timing fields follow
                            r["upload_Bps"].append(int(m.group(4)))
                    elif m := re.match(r"WT reboot (\d+) to_service_ms=(-?\d+)", t):
                        if int(m.group(2)) >= 0:
                            r["reboot_ms"].append(int(m.group(2)))
                    elif t.startswith("WT error"):
                        r["errors"].append(t[3:])
                    if t.startswith("WT done") or (t.startswith("WT error") and "relogin" not in t):
                        done = True
                    self.publish({"t": "wifi_line", "target": int(pos), "line": t})
                seen = len(lines)
                time.sleep(0.1)
            row = {"target": f"P{pos}", "join_ms": r["join_ms"], "ping_ok": f"{len(r['ping_ms'])}/{trials}",
                   "ping_ms_median": med(r["ping_ms"]), "upload_ok": f"{len(r['upload_Bps'])}/{trials}",
                   "upload_KiBps_median": round(statistics.median(r["upload_Bps"]) / 1024, 1) if r["upload_Bps"] else None,
                   "reboots_ok": f"{len(r['reboot_ms'])}/{reboots}", "reboot_ms": r["reboot_ms"], "errors": r["errors"]}
            out.append(row)
            self.publish({"t": "row", "exp": "wifi", "row": row})
            self.sleep(2)
        return {"rows": out}
