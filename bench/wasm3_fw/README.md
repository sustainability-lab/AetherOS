# wasm3 baseline (same-board comparison)

Runs the WebAssembly modules of the WARDuino head-to-head (the AssemblyScript programs
`as_program()` in `bench/aetheros_benchmark.py`, compiled on the host with the same
`asc` flags) on the unmodified **wasm3 v0.5.0** interpreter, on the same ESP32.

- `components/wasm3/`: the `.c`/`.h` files of wasm3 v0.5.0, unmodified
  (https://github.com/wasm3/wasm3/archive/refs/tags/v0.5.0.zip; MIT, see `LICENSE`),
  built as an ESP-IDF component with the flags and IRAM mapping of wasm3's own ESP32
  example (`-O3 -freorder-blocks`, `m3_core`/`m3_exec`/`m3_compile` in IRAM).
- `main/main.c`: the host. It provides the seven imports the modules use (as-warduino's
  `env.*` API: `millis`, `micros`, `abort`, `print_string`, `chip_delay`, `chip_pin_mode`,
  `chip_digital_write`) and takes updates in WARDuino's serial framing
  (hex of `0x22` + LEB128 length + module, then `01` to run), so the bytes sent match.

## Build and flash (PlatformIO, ESP-IDF)

    cd bench/wasm3_fw
    pio run -t upload --upload-port COM8

## Run the benchmark (from the repository root)

The AssemblyScript toolchain is the one `warduino-setup` installs:

    python bench/aetheros_benchmark.py warduino-setup --warduino-dir <WARDuino checkout>
    python bench/wasm3_bench.py --serial COM8 --trials 20 --toolchain results/final/wd_toolchain

Results: `results/final/wasm3/` (`runs.csv` with the same columns as the other
baselines, `meta.json`, `section_wasm3.md`). Reflash AetherOS afterwards.
