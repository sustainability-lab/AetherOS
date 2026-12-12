# Benchmarks

`aetheros_benchmark.py` runs every experiment (Python 3.8+). The wasm3 baseline has
its own script, `wasm3_bench.py`.

```bash
pip install pyserial matplotlib
export AETHEROS_PASSWORD=<device password>      # Windows: set AETHEROS_PASSWORD=...
```

All commands take the board's serial port (`--serial COM8`). Every value is read
from the board, and a reply that cannot be parsed is reported as an error, never
replaced by a default.

## AetherOS

```bash
python bench/aetheros_benchmark.py run --serial COM8
```

This takes about 20 minutes. `--only` and `--skip` select experiments, and `--quick`
skips the three 30 s budget faults.

| Experiment | Command |
|---|---|
| Language probes, loop and control-rule timing, update time | `run` (default set) |
| Each fault type injected N times | `run --only faults --fault-reps 10` |
| Escape attempts | `run --only escape` |
| Fuzzed programs | `run --only fuzz --fuzz 200` |
| Two-hour soak | `run --only soak --soak-minutes 120` |
| ESP-NOW push to N boards | `wire --sender COM8 --receiver COM9 COM10 --trials 10 --ping 100` |
| Wi-Fi availability during an update and a reboot | `run --host 192.168.4.1 --only downtime` |

The escape attempts write a harmless RTC scratch register (`RTC_CNTL_STORE0`) back
with the value just read.

## Baselines on the same board

Each baseline replaces the firmware, so reflash AetherOS afterwards.

**Native C** (rebuild, flash and reboot after each change). Needs `idf.py` on the
PATH, or PlatformIO with `--builder pio`:

```bash
python bench/aetheros_benchmark.py native --serial COM8 --trials 5
python bench/aetheros_benchmark.py native-faults --serial COM8 --fault-reps 10
```

**Stock MicroPython.** Flash the official ESP32_GENERIC image from micropython.org,
then:

```bash
python bench/aetheros_benchmark.py micropython --serial COM8 --trials 20 --faults --escape --fuzz 200 --fault-reps 10
```

**wasm3.** See [`wasm3_fw/README.md`](wasm3_fw/README.md).

## Report

```bash
python bench/aetheros_benchmark.py report
```

This writes `results/final/RESULTS.md` with all tables. Latencies are measured on
the host clock over USB serial at 115,200 baud.
