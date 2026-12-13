# paper_demo: multi-board AetherWire demo

![How a push flows through the 10-board chain](chain_flow.svg)

This branch is the demo setup used after the paper: a chain of ESP32 boards that relays
signed script pushes over AetherWire (ESP-NOW), plus board-to-board Wi-Fi tests. It is a
**test-only build**. The firmware measured for the paper is on `main`.

## Demo credentials

| What | Value |
|---|---|
| Password (USB console `AUTH`, SoftAP WPA2, AetherWire signing key) | `aether-test-7` |
| SoftAP of chain position *k* | SSID `AetherOS_P<k>`, board at `192.168.(10+k).1` |
| ESP-NOW channel | 1 |

The scripts use `AETHEROS_PASSWORD` if it is set, otherwise `aether-test-7`.

## Boards

All boards are ESP32-D0WD-V3. "Base MAC" is what `esptool read-mac` prints; the radio
sends ESP-NOW from the SoftAP interface, whose MAC is base + 1. Current chain (10 boards,
9 hops):

| Chain position | Base MAC | Radio (SoftAP) MAC | Power during tests |
|---|---|---|---|
| 0 (first end) | 54:9d:ea:b3:71:2c | 54:9d:ea:b3:71:2d | laptop USB |
| 1 | b4:a6:4a:72:0f:2c | b4:a6:4a:72:0f:2d | charger |
| 2 | b4:a6:4a:71:d0:2c | b4:a6:4a:71:d0:2d | charger |
| 3 | b4:a6:4a:71:fd:c4 | b4:a6:4a:71:fd:c5 | charger (USB in the run below) |
| 4 | b8:bb:11:2e:a7:38 | b8:bb:11:2e:a7:39 | charger |
| 5 | 54:9d:ea:b3:72:e0 | 54:9d:ea:b3:72:e1 | charger |
| 6 | b4:a6:4a:76:d7:5c | b4:a6:4a:76:d7:5d | charger |
| 7 | 8c:94:df:f2:ea:5c | 8c:94:df:f2:ea:5d | charger |
| 8 | b0:3f:d3:52:cf:90 | b0:3f:d3:52:cf:91 | charger |
| 9 (last end) | f4:65:0b:54:9d:c8 | f4:65:0b:54:9d:c9 | laptop USB |

The chain order is in [`chain.json`](chain.json). Spares (flashed, not in the chain):
`20:50:0d:77:5f:b4` and `70:4b:ca:03:4a:68`. Chains of up to 13 boards work (hop limit 12).

These results are the *Extended results* (Table IV) of the camera-ready paper in
[`../paper/`](../paper/).

## What this build changes (vs `main`)

All changes are marked `TEST-ONLY` in `src/main.c`, `src/aetherwire.h` and `sdkconfig.esp32`.

- **Multi-hop relay.** A board with the relay on forwards a signed script push to its
  neighbours with the hop limit (TTL, 12 at the origin) reduced by one. The body and the
  signature trailer are forwarded unchanged, so every board verifies the original sender;
  duplicates are dropped by the per-sender replay counter. Each receiving board prints
  `[AetherWire relay] script from origin <MAC> counter <n> arrived after <h> hop(s) via <MAC>`.
- **Chain topology.** Each board listens only to its two neighbours, so on one desk a
  push can only reach the far end by being relayed. The position and neighbours are set
  over USB (`chain set`, stored in NVS); boards in the built-in table get them by MAC.
- **Relay work off the radio task.** The radio receive path only verifies, de-duplicates
  and queues a push (queue of 48); a worker task forwards it at once. The slow local work
  (replay-counter NVS write, flash write, script hand-off) runs once the queue has been
  idle for 20 ms, and only for the newest push: in a burst the newer script replaces the
  older one anyway (`coalesced` counter).
- **Per-hop acknowledgement.** With neighbours set, pushes go to each neighbour as
  ESP-NOW unicast (802.11 ACK and hardware retries); the sender also waits for the
  send-done callback for every fragment and retries it up to 3 more times.
- **One Wi-Fi network per board** (`AetherOS_P<k>`, `192.168.(10+k).0/24`) and a `wtest`
  command, so one board can join another's network and test its HTTP API over USB control.
- **Power:** brownout reset disabled (several of these boards reset at Wi-Fi start-up on
  USB power). Full Wi-Fi TX power; `txpower <quarter-dBm>` changes it at run time.

## Console commands added (USB, 115200 baud, after `AUTH aether-test-7`)

| Command | What it does |
|---|---|
| `chain` | show position, neighbours and relay counters |
| `chain set <pos> <prev-mac\|-> <next-mac\|->` | set this board's place in the chain (base MACs); saved in NVS |
| `chain clear` | forget the setting (built-in table applies after reboot) |
| `wire relay [on\|off]` | relay on/off and counters (`relayed`, `dups`, `heard_dropped`, `tx_retries`, `tx_fail`, `jobs_dropped`, `coalesced`) |
| `wire hear <mac> [mac...]` / `wire hear clear` | accept frames only from these radios |
| `wire push * <file> <code>` | signed push from this board (`\n` for newlines) |
| `wire ping <radio-mac> <count> <interval_ms> <bytes>` | ESP-NOW round trip to a neighbour |
| `wtest <pos> [trials] [reboots] [bytes]` | join board `<pos>`'s Wi-Fi, time `/api/ping`, uploads and reboot-to-service |
| `txpower [8..84]` | Wi-Fi TX power limit in 0.25 dBm |

## Running it

Requirements: Python 3.8+, `pip install esptool pyserial`. For building: PlatformIO.

### 1. Flash the boards

Prebuilt images are in [`firmware/`](firmware) (hashes in `HASHES.txt`). Plug boards in one
or two at a time (directly into the laptop or a hub with its own power supply):

```bash
python demo/flash_chain.py                   # flash + set the chain position of every board in chain.json
python demo/flash_chain.py --only 6 7        # only some positions
python demo/flash_chain.py --configure-only  # rewrite chain settings without flashing
python demo/assign_chain.py --start 6 --end 9  # new boards get positions 6..9 in plug-in order
```

`assign_chain.py` keeps positions below `--start` from `chain.json` and numbers new boards in
the order you plug them in. A board's link to its next neighbour is written once that
neighbour is known, so keep board k plugged in until board k+1 is in and the script says k
can be unplugged. Afterwards run `flash_chain.py --configure-only --only <start-1>` so the
board before the new ones learns its new neighbour.

The script reads each board's MAC, flashes it, resets it and writes its chain setting. If a
board does not answer, hold its BOOT button until it starts. After flashing, the two end
boards go on the laptop and the others on any USB power (charger or power bank).

To build the image yourself instead:

```bash
python provision.py --profile baremetal --suffix NODE_01 --password aether-test-7 --mesh-key aether-test-7 --no-flash
pio run -e esp32        # images in .pio/build/esp32/
```

### 2. Multi-hop push through the chain

```bash
python demo/multihop_test.py --builtin-chain --ports COM9 COM8 --trials 10 --sizes 40 900 --out demo/results/multihop
```

`--ports`: first the origin (position 0), then the last board. Each push is sent from the
origin; the last board reports when it arrived and after how many hops.

### 3. AetherWire tests

```bash
python demo/aetherwire_tests.py --a COM9 --b COM8 --out demo/results/aetherwire
```

`--a` is position 0, `--b` the last position. Runs: ESP-NOW ping to each end's neighbour,
push sizes 40 to 1900 B first to last, the reverse direction, and a burst of 50 pushes.

### 4. Board-to-board Wi-Fi

```bash
python demo/wifi_test.py --tester COM9 --targets 1 2 3 4 5 --trials 10 --reboots 3 --out demo/results/wifi
```

The tester board (on USB) joins each target's `AetherOS_P<k>` network and measures
`/api/ping`, 4 KB uploads and reboot-to-service. The laptop stays on its own network.

### Host tests

```bash
gcc -O1 -I src tests/test_aetherwire_host.c -o t_aw && ./t_aw
```

## Results

### 10-board chain, current firmware (9 hops)

Run with `demo/aetherwire_tests.py --a COM9 --b COM8` (positions 0 and 9 on USB); raw numbers
in [`results_10board/aetherwire_v2/summary.json`](results_10board/aetherwire_v2/summary.json)
and [`results_10board/burst_v2.txt`](results_10board/burst_v2.txt).

| Test | Delivered | Hops | Median (min to max) |
|---|---|---|---|
| ESP-NOW ping, position 0 to 1 | 100/100 | 1 | RTT 6.92 ms |
| ESP-NOW ping, position 9 to 8 | 100/100 | 1 | RTT 6.97 ms |
| Push 40 B, first to last | 10/10 | 9 | 119 ms (111 to 124) |
| Push 400 B | 10/10 | 9 | 179 ms (157 to 248) |
| Push 800 B | 10/10 | 9 | 310 ms (305 to 370) |
| Push 1200 B | 10/10 | 9 | 434 ms (426 to 489) |
| Push 1600 B | 10/10 | 9 | 561 ms (504 to 572) |
| Push 1900 B | 10/10 | 9 | 630 ms (610 to 744) |
| Reverse, last to first, 40 B | 10/10 | 9 | 119 ms (111 to 126) |
| Reverse, 900 B | 10/10 | 9 | 369 ms (315 to 373) |
| Burst of 50 pushes in 3 s | 50/50 | 9 | 526 ms (max 777) |

Pushes sent back to back (30 each, 40 B), with position 3's counters:

| Time between pushes | Delivered to position 9 | Median (max) | Position 3: tx_fail / jobs_dropped / coalesced |
|---|---|---|---|
| 20 ms | 30/30 | 820 ms (904) | 0 / 0 / 27 |
| 50 ms | 30/30 | 594 ms (866) | 0 / 0 / 23 |
| 150 ms | 30/30 | 425 ms (599) | 0 / 0 / 10 |
| 300 ms | 30/30 | 229 ms (412) | 0 / 0 / 0 |

Delivery time grows in fast bursts because pushes queue at each hop; none are lost.

The previous firmware (no write coalescing, queue of 16) delivered 24/30 at 50 ms and 32/50
in the 50-push burst; the losses were before position 3, where the first relays could not
write every script to flash as fast as pushes arrived. Its single-push results were the same
as above within a few ms.

### Things to know

- **Replay counters survive in NVS.** Every board remembers the highest message counter
  it has accepted from each origin. If you erase and reflash the origin board but not all
  the others, its counter starts again from 1 and boards that still hold the old value drop
  its pushes as replays (silently, in relay mode). Either erase every board when you erase
  one, or send pushes from the origin until one gets through: in our run, 276 pushes
  (`wire push` every 100 ms) moved the counter past the old value of about 490.
- **One unpowered board cuts the chain.** It is a line, not a mesh; the board before the
  gap shows `tx_fail` rising in `wire relay`.

### Before the two relay fixes (6-board chain, 5 hops)

Multi-hop (relay build without the fixes, middle boards at 8 dBm):

| Push | Delivered first to last | Hops | Median |
|---|---|---|---|
| ~40 B (1 frame) | 10/10 | 5 | 561 ms |
| ~900 B (5 frames) | 10/10 | 5 | 762 ms |

AetherWire tests (before the fixes):

| Test | Result |
|---|---|
| ESP-NOW ping, one hop | 100/100 both ends, RTT median 6.35 ms |
| Push 40 / 400 / 800 / 1200 / 1600 / 1900 B over 5 hops | 10, 9, 10, 7, 8, 8 of 10 delivered |
| Reverse direction 40 B / 900 B | 10/10, 10/10 |
| Burst of 50 pushes in 3 s | 3/50 delivered |

The losses on large pushes and in the burst are what the two fixes address.

Board-to-board Wi-Fi (low-power build): 60/60 pings, 60/60 uploads, 18/18 reboots
recovered. The timings in that run were limited by the test client (about 250 ms per
HTTP request), so they are not comparable with the paper's laptop measurements.

Times measured on the laptop include USB serial delay at both ends.
