"""paper_demo branch (test-only firmware). board-to-board Wi-Fi test. A USB-connected board (the tester) joins each
target board's SoftAP (AetherOS_P<k>) and runs `wtest` against its HTTP API: /api/ping
round trip, 4000-byte upload goodput, and reboot-to-service.

usage: python wifi_test.py --tester COM8 --targets 1 2 3 4 5 --trials 10 --reboots 3 --out DIR
Password from AETHEROS_PASSWORD (never printed or written).
"""
import argparse, csv, json, os, re, statistics, sys, time
import serial

sys.stdout.reconfigure(encoding="utf-8", errors="replace")


def med(v):
    return statistics.median(v) if v else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tester", required=True)
    ap.add_argument("--targets", type=int, nargs="+", required=True)
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--reboots", type=int, default=3)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    pw = os.environ.get("AETHEROS_PASSWORD", "aether-test-7")
    if not pw:
        sys.exit("set AETHEROS_PASSWORD")
    os.makedirs(a.out, exist_ok=True)

    s = serial.Serial()
    s.port, s.baudrate, s.timeout = a.tester, 115200, 0.2
    s.dtr = s.rts = False
    s.open()
    time.sleep(0.3)
    s.read(65536)
    s.write(("AUTH " + pw + "\r\n").encode())
    time.sleep(1.2)
    if b"UNLOCKED" not in s.read(65536).upper():
        sys.exit(f"{a.tester}: console did not unlock")

    rows, summary = [], []
    raw = open(os.path.join(a.out, "console.log"), "w", encoding="utf-8")
    for pos in a.targets:
        s.write(f"wtest {pos} {a.trials} {a.reboots}\r\n".encode())
        buf, t0, done = b"", time.time(), False
        lines = []
        while time.time() - t0 < 60 + a.reboots * 100 and not done:
            buf += s.read(4096)
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                txt = ln.decode("utf-8", "replace").strip()
                if not txt:
                    continue
                raw.write(txt.replace(pw, "<pw>") + "\n")
                if txt.startswith("WT "):
                    lines.append(txt)
                    print(f"  [P{pos}] {txt}")
                    if txt.startswith("WT done") or (txt.startswith("WT error") and "relogin" not in txt):
                        done = True
        r = {"target": f"P{pos}", "join_ms": None, "ping_ms": [], "link_Bps": [], "reboot_ms": [], "errors": []}
        for t in lines:
            if m := re.match(r"WT join \S+ ms=(\d+)", t):
                r["join_ms"] = int(m.group(1))
            elif m := re.match(r"WT ping (\d+) us=(\d+) status=(\d+)(.*)", t):
                rows.append(["ping", pos, int(m.group(1)), int(m.group(2)) / 1000, int(m.group(3))])
                if not m.group(4).strip():
                    r["ping_ms"].append(int(m.group(2)) / 1000)
            elif m := re.match(r"WT link (\d+) bytes=(\d+) us=(\d+) Bps=(\d+) status=(\d+)(.*)", t):
                rows.append(["link", pos, int(m.group(1)), int(m.group(3)) / 1000, int(m.group(5)), int(m.group(4))])
                if not m.group(6).strip() and m.group(5) == "200":
                    r["link_Bps"].append(int(m.group(4)))
            elif m := re.match(r"WT reboot (\d+) to_service_ms=(-?\d+)", t):
                rows.append(["reboot", pos, int(m.group(1)), int(m.group(2)), ""])
                if int(m.group(2)) >= 0:
                    r["reboot_ms"].append(int(m.group(2)))
            elif t.startswith("WT error"):
                r["errors"].append(t[3:])
        if not done:
            r["errors"].append("no WT done line (timeout)")
        summary.append({"target": r["target"], "join_ms": r["join_ms"],
                        "ping_ok": f"{len(r['ping_ms'])}/{a.trials}", "ping_ms_median": med(r["ping_ms"]),
                        "link_ok": f"{len(r['link_Bps'])}/{a.trials}",
                        "link_KiBps_median": round(med(r["link_Bps"]) / 1024, 1) if r["link_Bps"] else None,
                        "reboots_ok": f"{len(r['reboot_ms'])}/{a.reboots}", "reboot_ms": r["reboot_ms"],
                        "errors": r["errors"]})
        time.sleep(2)
    s.close()
    raw.close()
    with open(os.path.join(a.out, "runs.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["test", "target_pos", "trial", "ms", "http_status", "bytes_per_s"])
        w.writerows(rows)
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump({"tester": a.tester, "results": summary}, f, indent=1)
    for x in summary:
        print(f"{x['target']}: join {x['join_ms']} ms | ping {x['ping_ok']} median {x['ping_ms_median']} ms | "
              f"upload {x['link_ok']} median {x['link_KiBps_median']} KiB/s | reboot {x['reboots_ok']} {x['reboot_ms']} ms"
              + (f" | errors {x['errors']}" if x["errors"] else ""))


if __name__ == "__main__":
    main()
