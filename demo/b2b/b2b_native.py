"""Board-to-board rule update with native C: a whole new firmware image over ESP-NOW (native_ota).

The sender holds two staged images (rule with threshold 20 -> tag NB2B_A, 30 -> NB2B_B). Each trial
sends the image the receiver is not running. Timing: from the first byte of the SEND command
to the sender until the receiver, after writing, verifying and rebooting into the new image,
prints "NAT <tag> control" (host clock). Not included: rebuilding the image on the host and
loading it onto the sender (reported separately).

usage: python b2b_native.py --tx COM29 --rx COM8 --rx-mac b4a64a71fdc4 --size 774912 --trials 10 --out results/native
"""
import argparse, json, os, re, statistics, time
import serial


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
    ap.add_argument("--rx-mac", required=True)
    ap.add_argument("--size", type=int, required=True)
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    tx, rx = Con(a.tx), Con(a.rx)
    tx.s.write(b"P\n")
    assert tx.wait(lambda l: "NOTA pong" in l, 5, 0), "sender does not answer"
    rx.s.write(b"P\n")
    cur = rx.wait(lambda l: "NOTA pong" in l, 5, 0)
    assert cur, "receiver does not answer"
    running = cur[1].split()[-1]                     # NB2B_A or NB2B_B
    rows = []
    for t in range(a.trials):
        which = "b" if running.endswith("A") else "a"
        want = "NB2B_" + which.upper()
        ti, ri = len(tx.lines), len(rx.lines)
        t0 = time.perf_counter()
        tx.s.write(f"SEND {which} {a.size} {a.rx_mac}\n".encode())
        got = rx.wait(lambda l: l.startswith(f"NAT {want} control"), 120, ri)
        sent = tx.wait(lambda l: l.startswith("NOTA SENT") or l.startswith("NOTA ERROR"), 10, ti)
        info = dict(re.findall(r"(\w+)=(\d+)", sent[1])) if sent else {}
        begin = next((tt for tt, ln in rx.lines[ri:] if ln.startswith("NOTA BEGIN")), None)
        endl = next((tt for tt, ln in rx.lines[ri:] if ln.startswith("NOTA END")), None)
        row = {"image": which, "image_B": a.size, "delivered": got is not None,
               "ms": round((got[0] - t0) * 1000, 1) if got else None,
               "transfer_end_ms": round((endl - t0) * 1000, 1) if endl else None,
               "reboot_to_rule_ms": round((got[0] - endl) * 1000, 1) if got and endl else None,
               "sender": {k: int(v) for k, v in info.items()}, "sender_line": sent[1] if sent else None}
        rows.append(row)
        print(t, row)
        if got:
            running = want
        time.sleep(2)
    ok = [r["ms"] for r in rows if r["delivered"]]
    summ = {"image_B": a.size, "frames": rows[0]["sender"].get("frames"), "on_air_B": rows[0]["sender"].get("bytes"),
            "delivered": f"{len(ok)}/{len(rows)}", "median_ms": statistics.median(ok) if ok else None,
            "min_ms": min(ok) if ok else None, "max_ms": max(ok) if ok else None,
            "reboot_to_rule_ms_median": statistics.median(r["reboot_to_rule_ms"] for r in rows if r["reboot_to_rule_ms"]) if ok else None,
            "retries_median": statistics.median(r["sender"].get("retries", 0) for r in rows),
            "resent_frames_median": statistics.median(r["sender"].get("resent", 0) for r in rows)}
    json.dump({"system": "native C (ESP-IDF) image over ESP-NOW (b2b)", "tx": a.tx, "rx": a.rx, "rows": rows,
               "summary": summ}, open(os.path.join(a.out, "summary.json"), "w"), indent=1)
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
