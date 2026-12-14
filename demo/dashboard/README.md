# Demo dashboard

A browser UI for the ten-board AetherWire demo. It runs every experiment from
[`../README.md`](../README.md) with one click and shows the results as they come in,
next to the numbers in the paper.

```bash
pip install flask pyserial esptool
python demo/dashboard/app.py          # real boards on USB
python demo/dashboard/app.py --sim    # no hardware: simulated chain (labelled as such)
```

Open http://127.0.0.1:5000. Plug in the two end boards (positions 0 and 9) and power the
others from chargers. Any other chain board you plug in (for example P3) shows up too,
and its relay counters can be read.

| Tab | What it does | Console command used |
|---|---|---|
| Push a rule | pushes your Python, C or Aether rule from P0 to P9 (or back) and shows what the far board printed | `wire push * <file> <code>` |
| Try to break it | runs a program on one USB board: infinite loop, division by zero, recursion, NULL dereference, register write. Then checks the node still answers | `RUN:<lang>:<code>`, `free` |
| Size sweep | 40 to 1,900 B pushes over nine hops, with the paper's Table IV as a dashed line | `wire push` |
| Reverse | the same from P9 to P0 | `wire push` |
| Burst | N pushes back to back; delivered count and per-push latency | `wire push` |
| Burst speed | bursts of 30 at 20/50/150/300 ms apart | `wire push`, `wire relay` |
| Radio ping | one-hop ESP-NOW round trip from each end | `wire ping` |
| Wi-Fi | a USB board joins another board's `AetherOS_P<k>` network and times its HTTP API | `wtest` |
| Setup | boards on USB, reset, set chain position, flash with `flash_chain.py` | `chain set`, esptool |

The chain picture replays each push hop by hop, slowed down so it can be followed. The
caption gives the real time. Only the boards on USB report to the laptop; the boards in
between relay without a console. Times are host times: from the push command at the first
board to the last board's arrival message, including USB serial at both ends, as in the paper.

Every finished run is saved as JSON in `demo/dashboard/results/` (listed under *Saved runs*).
The password is `AETHEROS_PASSWORD`, or `aether-test-7` if it is not set; the UI never shows it.
