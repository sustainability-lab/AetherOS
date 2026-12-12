# MicroPython baseline on the SAME ESP32 (flash MicroPython, then run this file).
#   mpremote connect /dev/ttyUSB0 run bench/micropython_bench.py > results/<label>/micropython.csv
# Times exec() of the source text, so compilation is included, as in AetherOS,
# which parses source on every run. Same workloads as bench/workloads.py.
import time, gc

LOOP = "s = 0\nfor i in range({N}):\n    s = s + i * 2\nresult = s\n"
CONTROL = ("r = [21.5, 22.0, 22.4, 23.1, 24.8, 26.2, 27.9, 29.5]\navg = sum(r) / len(r)\n"
           "result = 'ALARM' if avg > 24.0 else 'OK'\n")
TRIALS = 30

print("workload,lang,n,trial,us,ok")
for n in (100, 1000, 5000):
    src = LOOP.replace("{N}", str(n))
    for t in range(TRIALS):
        g = {}
        gc.collect()
        t0 = time.ticks_us()
        exec(src, g)
        dt = time.ticks_diff(time.ticks_us(), t0)
        print("loop,micropython,%d,%d,%d,%d" % (n, t, dt, int(g.get("result") == n * (n - 1))))
for t in range(TRIALS):
    g = {}
    gc.collect()
    t0 = time.ticks_us()
    exec(CONTROL, g)
    dt = time.ticks_diff(time.ticks_us(), t0)
    print("control,micropython,1,%d,%d,%d" % (t, dt, int(g.get("result") == "ALARM")))
