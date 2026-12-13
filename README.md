# AetherOS

> **Branch `paper_demo`:** multi-board AetherWire demo (test-only build). See [`demo/README.md`](demo/README.md) for the setup, board MAC addresses, credentials and how to run everything, and [`paper/`](paper/) for the camera-ready paper. The code measured for the paper is on `main`.

Firmware and benchmark code for the demo paper *AetherOS: Reboot-Free Python and C
with Per-Run Limits on Live Microcontroller Nodes*, COMSNETS 2027 (demo track).

Ojas Gupta (Indian Institute of Technology Gandhinagar, India), Nipun Batra (IIT
Gandhinagar, India), Gautam Gupta and Gulprit Singh (Reliance Industries Limited,
India).

AetherOS runs on an ESP32 and accepts new logic as source code, in Python
(MicroPython), C (a C89 subset, PicoC) or a small DSL (Aether), over USB, Wi-Fi or
ESP-NOW. The node interprets the program without a rebuild or a reboot. Every run
gets its own heap, a time budget, a stack limit and a guard on pointers and
registers, so a faulty program is stopped and reported while the node keeps running.

This repository holds the code as measured for the paper.

## Layout

| Path | Contents |
|---|---|
| `src/` | Firmware (ESP-IDF component): console, HTTP server and browser IDE, scheduler, AetherWire (ESP-NOW) |
| `src/lang/` | Language runtimes: MicroPython embed package, PicoC, per-run limits and hardware bindings |
| `provision.py` | Writes the device configuration (SSID suffix, password, fleet key), then builds and flashes |
| `bench/` | Benchmark harness for AetherOS and the baselines (native C, stock MicroPython, wasm3) |
| `bench/wasm3_fw/` | wasm3 v0.5.0 baseline firmware |
| `tests/` | Host tests (no board needed) for AetherWire framing and signing, and for output limits |

## Build and flash

Requirements: an ESP32 board, Python 3.8+, `pip install pyserial`, and PlatformIO
(`pio`) with the ESP-IDF framework.

```bash
python provision.py --profile baremetal --suffix NODE_01 --port COM8
```

The paper used the `baremetal` profile (one cooperative loop with Wi-Fi). The script
asks for a password if none is given and stores the credentials in
`device_vault.json`, which is git-ignored. All boards provisioned from one vault share
the fleet key that signs ESP-NOW pushes. `--no-flash` writes `src/aetheros_config.h`
without building.

The time budget is `AE_EXEC_BUDGET_MS` in `src/aetheros_engine.h` (30,000 ms by
default).

## Use

USB console at 115,200 baud. The console stays locked until you authenticate:

```text
AUTH <password>
RUN:python:print(sum([1, 2, 3]))
RUN:c:int main() { printf("%d", 6 * 7); return 0; }
wire push * rule.py <code>
```

`wire push` signs a program and broadcasts it over ESP-NOW (`*`) or sends it to one
MAC address. `help` lists the other commands.

Over Wi-Fi, join the access point `AetherOS_<suffix>` and open `http://192.168.4.1`
for the editor, the output pane and the live pin map.

Python programs get GPIO, timing, pin labels and guarded register access from
`import aether`, and C programs get the same calls from `#include <aether.h>`.
Python has no `machine` or `uctypes` module, and a C pointer may only point into the
run's own memory or an allow-listed register.

## Reproducing the measurements

See [`bench/README.md`](bench/README.md). The scripts read the device password from
the `AETHEROS_PASSWORD` environment variable.

## Host tests

```bash
gcc -O1 -g -fsanitize=address,undefined -I src tests/test_aetherwire_host.c -o t_aw && ./t_aw
gcc -O1 -g -fsanitize=address,undefined -I src tests/test_aetherwire_push_host.c -o t_push && ./t_push
```

The build line for `tests/test_lang_output_overflow.c` is at the top of that file.

## Third-party code

MicroPython (MIT) and PicoC 2.3.2 (BSD 3-Clause) are under `src/lang/`, and wasm3
v0.5.0 (MIT) is under `bench/wasm3_fw/components/wasm3/`. See
[`THIRD_PARTY.md`](THIRD_PARTY.md).

## Citation

```bibtex
@inproceedings{gupta2027aetheros,
  title     = {{AetherOS}: Reboot-Free {Python} and {C} with Per-Run Limits on Live Microcontroller Nodes},
  author    = {Gupta, Ojas and Batra, Nipun and Gupta, Gautam and Singh, Gulprit},
  booktitle = {Proceedings of the International Conference on COMmunication Systems and NETworkS (COMSNETS), Demo Track},
  year      = {2027}
}
```

## License

Apache License 2.0, see [`LICENSE`](LICENSE) and [`NOTICE`](NOTICE). Third-party code
keeps its own license.
