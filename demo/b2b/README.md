# Board to board: every system on two ESP32s

The first block of the camera-ready paper's Table IV. One rule change is sent from board A
(on USB) to board B over ESP-NOW, for each system. Each update is timed on the laptop from
the first byte of the command to A until B prints the rule's output. Both boards were
ESP32-D0WD-V3: chain positions 0 (54:9d:ea:b3:71:2c) and 3 (b4:a6:4a:71:fd:c4).

| System | How B gets the new logic | Script | Sent over ESP-NOW | Rule runs on B (median) | Delivered |
|---|---|---|---|---|---|
| AetherOS (`demo/firmware`) | signed AetherWire push, one hop, acked unicast | `b2b_aetheros.py` | 212 B, 1 frame | 259 ms | 20/20 |
| Stock MicroPython v1.29.0 | its `espnow` module, B runs `exec()`; unsigned broadcast | `b2b_micropython.py` | 137 B, 1 frame | 78 ms | 20/20 |
| wasm3 v0.5.0 (`wasm3_espnow/`) | module broadcast in 200 B fragments; B loads and runs it; unsigned. Plus 5.0 s AssemblyScript compile on the laptop | `b2b_wasm3.py` | 2,336 B, 12 frames | 550 ms | 20/20 |
| Native C, ESP-IDF (`native_ota/`) | whole 775 kB image (it must include the radio stack) over acked unicast, written to the spare OTA slot, reboot. Plus a 26 s rebuild | `b2b_native.py` | 786,537 B, 3,875 frames | 16.2 s | 10/10 |

Raw results are in `results_b2b/*/summary.json`. For a 1,794 B program, stock MicroPython took
405 ms (9 frames). Native breakdown: 2.4 s erasing the receiver's spare slot, about 13.3 s of
transfer, then 0.55 s from reboot to the rule's output.

AetherOS is slower than stock MicroPython here because it checks the HMAC tag and stores the
script and the replay counter in flash before running the rule; MicroPython does neither.

## Running it

Each baseline needs its own firmware on both boards (erase first). Back up the AetherOS NVS
partition first (`esptool read-flash 0x9000 0x6000 nvs.bin`) and write it back with the
AetherOS images afterwards, so chain position and replay counters survive.

```bash
# stock MicroPython: flash ESP32_GENERIC v1.29.0 at 0x1000 on both boards
python demo/b2b/b2b_micropython.py --tx COM29 --rx COM8 --trials 20 --out results/micropython

# wasm3: pio run in wasm3_espnow/, flash both boards; WD_TOOLCHAIN = AssemblyScript toolchain dir
python demo/b2b/b2b_wasm3.py --tx COM29 --rx COM8 --trials 20 --out results/wasm3

# native: build native_ota/ twice (BENCH_TAG NB2B_A, th 20 and NB2B_B, th 30 in main/bench_params.h),
# flash image A at 0x20000 on both boards, stage A at 0x220000 and B at 0x300000 on the sender
python demo/b2b/b2b_native.py --tx COM29 --rx COM8 --rx-mac b4a64a71fdc4 --size 774912 --trials 10 --out results/native

# AetherOS (demo firmware): makes the two boards temporary chain neighbours, then restores them
python demo/b2b/b2b_aetheros.py --tx COM29 --tx-pos 0 --rx COM8 --rx-pos 3 --trials 20 --out results/aetheros
```

`wasm3_espnow/` is the paper's wasm3 baseline plus an ESP-NOW sender and receiver; Wi-Fi's own
IRAM speed-ups are turned off so that wasm3 keeps its IRAM placement. `native_ota/` is the
native baseline's control rule plus a small ESP-NOW image transfer (go-back-N every 64 frames).
