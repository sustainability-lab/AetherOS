"""paper_demo branch (test-only firmware). AetherWire tests on the built-in 6-board chain (relay build).
Ends of the chain are on USB: --a (position 0) and --b (position 5).

1 per-hop ESP-NOW ping from each end to its neighbour
2 push size sweep, position 0 -> 5 (5 hops)
3 reverse direction, position 5 -> 0
4 burst: N pushes back to back, 0 -> 5

usage: python aetherwire_tests.py --a COM9 --b COM8 --out DIR
Password from AETHEROS_PASSWORD (never printed or written).
"""
import argparse, json, os, re, statistics, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from multihop_test import Board, ARRIVE  # noqa: E402

sys.stdout.reconfigure(encoding="utf-8", errors="replace")
def _ap(mac):   # radio (SoftAP) MAC = base MAC + 1
    v = int(mac.replace(":", ""), 16) + 1
    return ":".join(f"{(v >> s) & 0xFF:02X}" for s in range(40, -8, -8))
CHAIN = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "chain.json")))["positions"]
P1_AP = _ap(CHAIN[1])     # neighbour of the first board
P4_AP = _ap(CHAIN[-2])    # neighbour of the last board
PING = re.compile(r"ping sent=(\d+) recv=(\d+) rtt_us min=(-?\d+) p50=(-?\d+) p95=(-?\d+) max=(-?\d+)")
PUSHED = re.compile(r"pushed '(\S+)' \((\d+) B source\) to \S+: (\d+) frames, (\d+) B to ESP-NOW")


def body_of(size):
    b = "x = 0\\n# " + "p" * max(0, size - 9)
    return b


def med(v):
    return statistics.median(v) if v else None


def push_and_wait(src, dst, name, size, wait):
    m_src, m_dst = src.mark(), dst.mark()
    t0 = time.perf_counter()
    src.send(f"wire push * {name} {body_of(size)}")
    end = time.time() + wait
    hit, frames = None, None
    while time.time() < end and hit is None:
        for ts, ln in dst.since(m_dst):
            m = ARRIVE.search(ln)
            if m:
                hit = (ts, m)
                break
        time.sleep(0.01)
    for _, ln in src.since(m_src):
        m = PUSHED.search(ln)
        if m:
            frames = (int(m.group(3)), int(m.group(4)))
    return hit, t0, frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", required=True, help="port of chain position 0")
    ap.add_argument("--b", required=True, help="port of the last chain position")
    ap.add_argument("--sizes", type=int, nargs="+", default=[40, 400, 800, 1200, 1600, 1900])
    ap.add_argument("--reps", type=int, default=10)
    ap.add_argument("--burst", type=int, default=50)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    pw = os.environ.get("AETHEROS_PASSWORD", "aether-test-7")
    if not pw:
        sys.exit("set AETHEROS_PASSWORD")
    os.makedirs(a.out, exist_ok=True)
    A, B = Board(a.a, pw), Board(a.b, pw)
    res = {}
    try:
        for bd in (A, B):
            if not bd.auth():
                sys.exit(f"{bd.port}: console did not unlock")
            st = bd.cmd("wire relay", r"relay=(\w+)")
            print(f"{bd.port}: relay {st.group(1) if st else '?'}")

        # 1 per-hop radio ping
        print("\n[1] ESP-NOW ping, 100 x 32 B, 20 ms apart")
        res["ping"] = {}
        for bd, mac, label in ((A, P1_AP, "first->next"), (B, P4_AP, "last->previous")):
            m = bd.cmd(f"wire ping {mac} 100 20 32", PING.pattern, 20)
            if m:
                v = [int(x) for x in m.groups()]
                res["ping"][label] = {"sent": v[0], "recv": v[1], "min_ms": v[2] / 1000, "p50_ms": v[3] / 1000,
                                      "p95_ms": v[4] / 1000, "max_ms": v[5] / 1000}
                print(f"  {label}: {v[1]}/{v[0]} replies, RTT p50 {v[3]/1000:.2f} ms, p95 {v[4]/1000:.2f} ms, max {v[5]/1000:.2f} ms")
            else:
                res["ping"][label] = None
                print(f"  {label}: no result")

        # 2 size sweep 0 -> 5, 3 reverse 5 -> 0
        for test, src, dst, sizes in (("sizes_first_to_last", A, B, a.sizes), ("reverse_last_to_first", B, A, [40, 900])):
            print(f"\n[{'2' if test.startswith('sizes') else '3'}] {test.replace('_', ' ')}")
            res[test] = []
            for size in sizes:
                lat, hops, frames = [], set(), None
                for r in range(a.reps):
                    hit, t0, fr = push_and_wait(src, dst, f"aw{size}_{r}.py", size, 4.0)
                    frames = fr or frames
                    if hit:
                        lat.append((hit[0] - t0) * 1000)
                        hops.add(int(hit[1].group(3)))
                    time.sleep(0.8)
                row = {"size_B": size, "frames": frames[0] if frames else None, "bytes_on_air": frames[1] if frames else None,
                       "delivered": f"{len(lat)}/{a.reps}", "hops": sorted(hops),
                       "median_ms": round(med(lat), 1) if lat else None,
                       "min_ms": round(min(lat), 1) if lat else None, "max_ms": round(max(lat), 1) if lat else None}
                res[test].append(row)
                print(f"  {size:5d} B ({row['frames']} frames/hop): {row['delivered']} delivered, hops {row['hops']}, "
                      f"median {row['median_ms']} ms (min {row['min_ms']}, max {row['max_ms']})")

        # 4 burst
        print(f"\n[4] burst: {a.burst} pushes back to back, first -> last")
        m_b = B.mark()
        sends = []
        for i in range(a.burst):
            sends.append(time.perf_counter())
            A.send(f"wire push * burst_{i}.py {body_of(40)}")
            time.sleep(0.05)
        time.sleep(8)
        arr = {}
        for ts, ln in B.since(m_b):
            m = ARRIVE.search(ln)
            if m and int(m.group(2)) not in arr:
                arr[int(m.group(2))] = (ts, int(m.group(3)))
        ctrs = sorted(arr)
        got = len(ctrs)
        lat = []
        if got == a.burst:
            lat = [(arr[c][0] - sends[i]) * 1000 for i, c in enumerate(ctrs)]
        res["burst"] = {"pushes": a.burst, "delivered": got, "send_span_ms": round((sends[-1] - sends[0]) * 1000),
                        "hops": sorted({h for _, h in arr.values()}),
                        "latency_median_ms": round(med(lat), 1) if lat else None,
                        "latency_max_ms": round(max(lat), 1) if lat else None,
                        "last_arrival_after_last_send_ms": round((max(t for t, _ in arr.values()) - sends[-1]) * 1000) if arr else None}
        print(f"  delivered {got}/{a.burst} (sent over {res['burst']['send_span_ms']} ms), hops {res['burst']['hops']}, "
              f"latency median {res['burst']['latency_median_ms']} ms, max {res['burst']['latency_max_ms']} ms")

        for bd, label in ((A, "first"), (B, "last")):
            st = bd.cmd("wire relay", r"relayed=(\d+) dups=(\d+) heard_dropped=(\d+)")
            res.setdefault("counters", {})[label] = st.groups() if st else None
        with open(os.path.join(a.out, "summary.json"), "w") as f:
            json.dump(res, f, indent=1)
        print(f"\nsaved {os.path.join(a.out, 'summary.json')}")
    finally:
        A.close(); B.close()


if __name__ == "__main__":
    main()
