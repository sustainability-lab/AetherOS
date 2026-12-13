"""Flash demo/firmware onto chain boards as they are plugged in, and set each board's
chain position and neighbours over USB (`chain set`, stored in the board's NVS).

The chain order is demo/chain.json (base MACs, position 0 first). Plug boards in one or
two at a time; the script reads each board's MAC and handles it.

usage:
  python demo/flash_chain.py                     flash + configure every chain board
  python demo/flash_chain.py --only 7 8          only these positions
  python demo/flash_chain.py --configure-only    do not flash, only (re)write the chain setting
Needs: pip install esptool pyserial. Password: AETHEROS_PASSWORD (default aether-test-7).
"""
import argparse, json, os, re, subprocess, sys, time
import serial
from serial.tools import list_ports

sys.stdout.reconfigure(encoding="utf-8", errors="replace", line_buffering=True)
HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "firmware")
LOGS = os.path.join(HERE, "logs")
CHAIN = [m.lower() for m in json.load(open(os.path.join(HERE, "chain.json")))["positions"]]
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
        pass                          # board unplugged meanwhile


def configure(port, pos):
    prev = CHAIN[pos - 1] if pos > 0 else "-"
    nxt = CHAIN[pos + 1] if pos + 1 < len(CHAIN) else "-"
    reset(port)                       # esptool leaves the chip in its ROM bootloader
    time.sleep(5)                     # boot
    s = serial.Serial(); s.port, s.baudrate, s.timeout = port, 115200, 0.2; s.dtr = s.rts = False
    s.open()
    unlocked = False
    for _ in range(6):                 # the console answers only once boot has finished
        time.sleep(1.0); s.read(65536)
        s.write(f"AUTH {PW}\r\n".encode()); time.sleep(1.2)
        if b"UNLOCKED" in s.read(65536).upper():
            unlocked = True
            break
    if not unlocked:
        s.close(); return "console did not unlock"
    s.write(f"chain set {pos} {prev} {nxt}\r\n".encode())
    out, t = b"", time.time()
    while time.time() - t < 4 and b"saved" not in out:
        out += s.read(4096)
    s.close()
    reset(port)                       # reboot so the per-position SSID/subnet applies
    return "ok" if b"saved" in out else "no reply to chain set"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--minutes", type=float, default=30)
    ap.add_argument("--only", type=int, nargs="+", help="chain positions to handle (default: all)")
    ap.add_argument("--configure-only", action="store_true", help="skip flashing; only write the chain setting")
    ap.add_argument("--flash-unknown", action="store_true", help="also flash boards not in chain.json (no chain setting)")
    a = ap.parse_args()
    want = set(a.only) if a.only else set(range(len(CHAIN)))
    os.makedirs(LOGS, exist_ok=True)
    done, skipped, tried, flashed = set(), set(), {}, set()
    end = time.time() + a.minutes * 60
    print(f"chain of {len(CHAIN)} boards; positions to handle: {sorted(want)}")
    while time.time() < end and not want <= done:
        for port in [p.device for p in list_ports.comports() if p.vid == 0x10C4]:
            if time.time() - tried.get(port, 0) < 20:
                continue
            tried[port] = time.time()
            out = esptool(["--port", port, "read-mac"], os.path.join(LOGS, f"readmac_{port}.log"))
            reset(port)               # leave the ROM bootloader
            m = re.search(r"MAC:\s+([0-9a-f:]{17})", out)
            if not m:
                print(f"{port}: no answer (hold BOOT, or try another cable/port)")
                continue
            mac = m.group(1)
            pos = CHAIN.index(mac) if mac in CHAIN else None
            if pos is None and a.flash_unknown and mac not in skipped and not a.configure_only:
                print(f"{port}: {mac} is not in chain.json (spare), flashing without a chain setting...")
                log = os.path.join(LOGS, f"flash_{mac.replace(':', '')}.log")
                esptool(["--port", port, "erase-flash"], log)
                out = esptool(["--port", port, "--baud", "230400", "write-flash", "-z",
                               "0x1000", os.path.join(FW, "bootloader.bin"),
                               "0x8000", os.path.join(FW, "partitions.bin"),
                               "0x10000", os.path.join(FW, "firmware.bin")], log)
                reset(port)
                ok = out.count("Hash of data verified") == 3
                print(f"{port}: spare {mac} " + ("FLASHED OK (relay off until added to chain.json); you can unplug it" if ok else f"flash FAILED (see {log}); replug to retry"))
                if ok:
                    skipped.add(mac)
                continue
            if pos is None or pos not in want or pos in done:
                if mac not in skipped:
                    print(f"{port}: {mac} " + ("is not in chain.json" if pos is None else f"is POSITION {pos} (nothing to do now; label it {pos})") + ", skipped")
                    skipped.add(mac)
                continue
            if not a.configure_only and pos not in flashed:
                print(f"{port}: {mac} = chain position {pos}, flashing...")
                log = os.path.join(LOGS, f"flash_{mac.replace(':', '')}.log")
                ok = False
                for _ in range(2):
                    esptool(["--port", port, "erase-flash"], log)
                    out = esptool(["--port", port, "--baud", "230400", "write-flash", "-z",
                                   "0x1000", os.path.join(FW, "bootloader.bin"),
                                   "0x8000", os.path.join(FW, "partitions.bin"),
                                   "0x10000", os.path.join(FW, "firmware.bin")], log)
                    if out.count("Hash of data verified") == 3:
                        ok = True
                        break
                    time.sleep(3)
                if not ok:
                    print(f"{port}: position {pos} flash FAILED twice (see {log}); replug to retry")
                    continue
                flashed.add(pos)
                time.sleep(4)         # let it boot
            try:
                r = configure(port, pos)
            except serial.SerialException:
                r = "port disappeared"
            if r == "ok":
                done.add(pos)
                print(f"{port}: position {pos} {'configured' if a.configure_only else 'FLASHED + configured'}, you can unplug it; "
                      f"still needed: {sorted(want - done) or 'none'}")
            else:
                print(f"{port}: position {pos} chain setting failed ({r}); will retry")
        time.sleep(2)
    print("all requested positions done" if want <= done else f"stopped; done {sorted(done)}")


if __name__ == "__main__":
    main()
