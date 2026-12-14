"""Board-to-board rule update with AetherOS (paper_demo firmware), on the same two boards as the
baselines. The two boards are made temporary chain neighbours, so a push is one hop of signed
AetherWire over acknowledged ESP-NOW unicast. The rule is the paper's Python wire rule.
Timing: first byte of the push command to the sender until the receiver prints the rule's tag.
Afterwards both boards get their real chain settings back (from chain.json).

usage: python b2b_aetheros.py --tx COM29 --tx-pos 0 --rx COM8 --rx-pos 3 --trials 20 --out results/aetheros
"""
import argparse, json, os, re, statistics, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "..", "bench"))
from multihop_test import Board                       # noqa: E402
import aetheros_benchmark as B                         # noqa: E402

CHAIN = json.load(open(os.path.join(HERE, "..", "chain.json")))["positions"]
PW = os.environ.get("AETHEROS_PASSWORD", "aether-test-7")
PUSHED = re.compile(r"pushed '(\S+)' \((\d+) B source\) to \S+: (\d+) frames, (\d+) B")


def chain_cmd(pos, prev, nxt):
    return f"chain set {pos} {prev or '-'} {nxt or '-'}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tx", required=True); ap.add_argument("--tx-pos", type=int, required=True)
    ap.add_argument("--rx", required=True); ap.add_argument("--rx-pos", type=int, required=True)
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--pin", type=int, default=4)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    tx, rx = Board(a.tx, PW), Board(a.rx, PW)
    rows = []
    try:
        for b in (tx, rx):
            assert b.auth(), f"{b.port}: console did not unlock"
            m = b.cmd("chain", r"chain position (\d+)", 3)
            print(b.port, "was", m.group(0) if m else "no chain")
        # temporary pair: tx <-> rx neighbours
        tx.cmd(chain_cmd(a.tx_pos, None, CHAIN[a.rx_pos]), r"saved", 4)
        rx.cmd(chain_cmd(a.rx_pos, CHAIN[a.tx_pos], None), r"saved", 4)
        time.sleep(0.5)
        for t in range(a.trials):
            tag = f"AWB{t}r{int(time.time() * 1000) % 100000}"
            src = B.WIRE_RULE["python"].format(th=20.0 if t % 2 else 30.0, pin=a.pin, tag=tag)
            mt, mr = tx.mark(), rx.mark()
            t0 = time.perf_counter()
            tx.send(f"wire push * b2b{t}.py " + src.replace("\n", "\\n"))
            got = None
            end = time.time() + 6
            while time.time() < end and not got:
                for ts, ln in rx.since(mr):
                    if ln.startswith(tag):
                        got = (ts, ln)
                        break
                time.sleep(0.002)
            fr = None
            for _, ln in tx.since(mt):
                m = PUSHED.search(ln)
                if m:
                    fr = (int(m.group(3)), int(m.group(4)))
            rows.append({"source_B": len(src.encode()), "frames": fr[0] if fr else None, "on_air_B": fr[1] if fr else None,
                         "delivered": got is not None, "ms": round((got[0] - t0) * 1000, 1) if got else None})
            print(t, rows[-1])
            time.sleep(0.8)
    finally:
        # real chain settings back
        for b, pos in ((tx, a.tx_pos), (rx, a.rx_pos)):
            prev = CHAIN[pos - 1] if pos > 0 else None
            nxt = CHAIN[pos + 1] if pos < len(CHAIN) - 1 else None
            m = b.cmd(chain_cmd(pos, prev, nxt), r"saved", 4)
            print(b.port, "restored chain position", pos, "ok" if m else "FAILED")
        tx.close(); rx.close()
    ok = [r["ms"] for r in rows if r["delivered"]]
    summ = {"source_B": rows[0]["source_B"], "frames": rows[0]["frames"], "on_air_B": rows[0]["on_air_B"],
            "delivered": f"{len(ok)}/{len(rows)}", "median_ms": statistics.median(ok) if ok else None,
            "min_ms": min(ok) if ok else None, "max_ms": max(ok) if ok else None}
    json.dump({"system": "AetherOS paper_demo, signed AetherWire, one hop acked unicast", "rows": rows, "summary": summ},
              open(os.path.join(a.out, "summary.json"), "w"), indent=1)
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
