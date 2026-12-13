"""Give positions to boards in the order you plug them in, and set up their chain links.

Positions 0..(start-1) are kept from chain.json; new boards get start, start+1, ... in
plug-in order. A board's link to its next neighbour can only be written once that
neighbour is known, so: plug board k and LEAVE IT IN, then plug board k+1. The script
then configures k and tells you to unplug it. The last board is configured at once.
Finally plug the board at position start-1 once, so it learns its new next neighbour.

usage: python demo/assign_chain.py --start 6 --end 10
"""
import argparse, json, os, re, subprocess, sys, time
import serial
from serial.tools import list_ports

sys.stdout.reconfigure(encoding="utf-8", errors="replace", line_buffering=True)
HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "firmware")
LOGS = os.path.join(HERE, "logs")
CHAIN_FILE = os.path.join(HERE, "chain.json")
PW = os.environ.get("AETHEROS_PASSWORD", "aether-test-7")


def esptool(args, log):
    r = subprocess.run([sys.executable, "-m", "esptool", "--chip", "esp32"] + args,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
    with open(log, "a", encoding="utf-8") as f:
        f.write(r.stdout)
    return r.stdout


def reset(port):
    try:
        s = serial.Serial(); s.port, s.baudrate = port, 115200; s.dtr = s.rts = False
        s.open(); s.rts = True; time.sleep(0.1); s.rts = False; s.close()
    except serial.SerialException:
        pass


def chain_set(port, pos, prev, nxt):
    reset(port); time.sleep(5)
    s = serial.Serial(); s.port, s.baudrate, s.timeout = port, 115200, 0.2; s.dtr = s.rts = False
    s.open()
    ok = False
    for _ in range(6):
        time.sleep(1.0); s.read(65536)
        s.write(f"AUTH {PW}\r\n".encode()); time.sleep(1.2)
        if b"UNLOCKED" in s.read(65536).upper():
            ok = True
            break
    if not ok:
        s.close(); return False
    s.write(f"chain set {pos} {prev} {nxt}\r\n".encode())
    out, t = b"", time.time()
    while time.time() - t < 4 and b"saved" not in out:
        out += s.read(4096)
    s.close()
    reset(port)
    return b"saved" in out


def flash(port, mac):
    log = os.path.join(LOGS, f"flash_{mac.replace(':', '')}.log")
    esptool(["--port", port, "erase-flash"], log)
    out = esptool(["--port", port, "--baud", "230400", "write-flash", "-z",
                   "0x1000", os.path.join(FW, "bootloader.bin"), "0x8000", os.path.join(FW, "partitions.bin"),
                   "0x10000", os.path.join(FW, "firmware.bin")], log)
    reset(port)
    return out.count("Hash of data verified") == 3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--start", type=int, required=True)
    ap.add_argument("--end", type=int, required=True)
    ap.add_argument("--minutes", type=float, default=30)
    a = ap.parse_args()
    os.makedirs(LOGS, exist_ok=True)
    data = json.load(open(CHAIN_FILE))
    chain = [m.lower() for m in data["positions"][:a.start]]       # positions kept
    nxt_pos = a.start
    configured = set()
    plugged = {}                                                     # port -> mac
    end = time.time() + a.minutes * 60

    def save():
        data["positions"] = chain
        with open(CHAIN_FILE, "w") as f:
            json.dump(data, f, indent=2); f.write("\n")

    def link(pos):
        prev = chain[pos - 1] if pos > 0 else "-"
        nx = chain[pos + 1] if pos + 1 < len(chain) else "-"
        return prev, nx

    def try_configure(pos, port):
        prev, nx = link(pos)
        if chain_set(port, pos, prev, nx):
            configured.add(pos)
            print(f"{port}: position {pos} configured (prev {prev}, next {nx}) -> you can unplug it")
            return True
        print(f"{port}: position {pos}: could not write its chain setting (will retry)")
        return False

    print(f"plug boards one at a time; new boards become positions {a.start}..{a.end} in plug-in order")
    while time.time() < end:
        ports = {p.device for p in list_ports.comports() if p.vid == 0x10C4}
        for gone in [p for p in plugged if p not in ports]:
            del plugged[gone]
        for port in sorted(ports - set(plugged)):
            out = esptool(["--port", port, "read-mac"], os.path.join(LOGS, f"readmac_{port}.log"))
            reset(port)
            m = re.search(r"MAC:\s+([0-9a-f:]{17})", out)
            if not m:
                print(f"{port}: no answer (hold BOOT, or try another cable/port)")
                continue
            mac = m.group(1)
            plugged[port] = mac
            if mac in chain:
                pos = chain.index(mac)
                print(f"{port}: {mac} is POSITION {pos}")
            elif nxt_pos <= a.end:
                pos = nxt_pos
                nxt_pos += 1
                chain.append(mac)
                save()
                print(f"{port}: {mac} -> assigned POSITION {pos} (label it {pos}); saved to chain.json")
                time.sleep(4)
                # check it runs the demo firmware; flash it if not
                if not chain_set(port, pos, "-", "-"):
                    print(f"{port}: position {pos} has no demo firmware, flashing...")
                    if not flash(port, mac):
                        print(f"{port}: flash FAILED; replug to retry"); continue
                    time.sleep(4)
            else:
                print(f"{port}: {mac} is a spare (positions {a.start}..{a.end} already assigned)")
                continue
            # configure whatever is now possible on plugged boards
        for port, mac in list(plugged.items()):
            if mac not in chain:
                continue
            pos = chain.index(mac)
            if pos in configured:
                continue
            last = pos == a.end
            next_known = pos + 1 < len(chain)
            if pos >= a.start - 1 and (next_known or last):
                try_configure(pos, port)
            elif pos >= a.start:
                print(f"{port}: position {pos} waiting: leave it in and plug in the next board") if pos not in getattr(main, "_told", set()) else None
                main._told = getattr(main, "_told", set()) | {pos}
        todo = [p for p in range(a.start - 1, a.end + 1) if p < len(chain) and p not in configured]
        if len(chain) > a.end and not todo:
            print("all links written; chain.json has", len(chain), "boards")
            return
        time.sleep(2)
    print("stopped; configured", sorted(configured))


if __name__ == "__main__":
    main()
