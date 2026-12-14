"""AetherOS 10-board demo dashboard.

    pip install flask pyserial esptool
    python demo/dashboard/app.py            # boards on USB (normally chain positions 0 and 9)
    python demo/dashboard/app.py --sim      # no hardware: simulated chain, clearly labelled

Then open http://127.0.0.1:5000
"""
import argparse, json, os, queue, subprocess, sys, threading, time
from flask import Flask, Response, jsonify, render_template, request, send_from_directory, abort

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from hw import Fleet, CHAIN, radio_mac, PW                    # noqa: E402
from experiments import Runner, PAPER, RESULTS                 # noqa: E402

app = Flask(__name__)


class Bus:
    def __init__(self):
        self.subs = []
        self.lock = threading.Lock()

    def publish(self, evt):
        evt.setdefault("ts", time.time())
        with self.lock:
            for q in list(self.subs):
                try:
                    q.put_nowait(evt)
                except queue.Full:
                    pass

    def subscribe(self):
        q = queue.Queue(maxsize=5000)
        with self.lock:
            self.subs.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.subs:
                self.subs.remove(q)


bus = Bus()
fleet = Fleet(bus.publish)
runner = Runner(fleet, bus.publish)


def boards_event():
    bus.publish({"t": "boards", "mode": fleet.mode, "boards": fleet.infos()})


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/events")
def events():
    q = bus.subscribe()

    def stream():
        try:
            yield "retry: 2000\n\n"
            while True:
                try:
                    evt = q.get(timeout=15)
                    yield f"data: {json.dumps(evt)}\n\n"
                except queue.Empty:
                    yield ": keep-alive\n\n"
        finally:
            bus.unsubscribe(q)
    return Response(stream(), mimetype="text/event-stream", headers={"Cache-Control": "no-cache"})


@app.get("/api/state")
def state():
    return jsonify({"mode": fleet.mode, "boards": fleet.infos(), "running": runner.current,
                    "chain": [{"pos": i, "mac": m, "radio": radio_mac(m)} for i, m in enumerate(CHAIN)],
                    "paper": PAPER})


@app.post("/api/scan")
def scan():
    if runner.current:
        return jsonify({"error": "an experiment is running"}), 409
    fleet.scan()
    boards_event()
    return jsonify({"boards": fleet.infos(), "mode": fleet.mode})


@app.post("/api/mode")
def mode():
    if runner.current:
        return jsonify({"error": "an experiment is running"}), 409
    m = (request.json or {}).get("mode", "live")
    fleet.set_mode("sim" if m == "sim" else "live")
    boards_event()
    return jsonify({"boards": fleet.infos(), "mode": fleet.mode})


@app.post("/api/run/<name>")
def run(name):
    r = runner.start(name, request.json or {})
    return jsonify(r), (409 if "error" in r else 200)


@app.post("/api/stop")
def stop():
    runner.stop.set()
    return jsonify({"ok": True})


@app.post("/api/console")
def console():
    d = request.json or {}
    b = fleet.get(d.get("port"))
    if not b:
        return jsonify({"error": "no such board"}), 404
    b.send(d.get("cmd", ""))
    return jsonify({"ok": True})


@app.post("/api/reset")
def reset():
    b = fleet.get((request.json or {}).get("port"))
    if not b:
        return jsonify({"error": "no such board"}), 404
    b.reset()

    def later():
        time.sleep(4)
        b.identify()
        boards_event()
    threading.Thread(target=later, daemon=True).start()
    return jsonify({"ok": True})


@app.post("/api/configure")
def configure():
    """Write a board's chain position and neighbours (chain set), from chain.json."""
    d = request.json or {}
    b = fleet.get(d.get("port"))
    pos = int(d.get("pos", -1))
    if not b or not 0 <= pos < len(CHAIN):
        return jsonify({"error": "bad port or position"}), 400
    prev = CHAIN[pos - 1] if pos > 0 else "-"
    nxt = CHAIN[pos + 1] if pos < len(CHAIN) - 1 else "-"
    m = b.cmd(f"chain set {pos} {prev} {nxt}", r"saved|bad MAC|usage", 4)
    b.identify()
    boards_event()
    return jsonify({"ok": bool(m and "saved" in m.group(0)), "board": b.info()})


@app.post("/api/flash")
def flash():
    """Flash the demo firmware onto chain position(s) with demo/flash_chain.py."""
    if fleet.mode != "live":
        return jsonify({"error": "flashing needs real boards"}), 400
    if runner.current:
        return jsonify({"error": "an experiment is running"}), 409
    d = request.json or {}
    only = [str(int(p)) for p in d.get("positions", [])]
    args = [sys.executable, "-u", os.path.join(HERE, "..", "flash_chain.py"), "--minutes", str(d.get("minutes", 3))]
    if only:
        args += ["--only"] + only
    if d.get("configure_only"):
        args.append("--configure-only")
    fleet.close_all()                     # esptool needs the ports
    boards_event()

    def go():
        bus.publish({"t": "flash", "line": "starting: flash_chain.py " + " ".join(args[3:])})
        p = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             encoding="utf-8", errors="replace", env={**os.environ, "AETHEROS_PASSWORD": PW})
        for ln in p.stdout:
            bus.publish({"t": "flash", "line": ln.rstrip().replace(PW, "••••")})
        p.wait()
        bus.publish({"t": "flash", "line": f"flash_chain.py finished (exit {p.returncode}); rescanning boards", "done": True})
        fleet.scan()
        boards_event()
    threading.Thread(target=go, daemon=True).start()
    return jsonify({"ok": True})


@app.get("/api/results")
def results():
    out = []
    if os.path.isdir(RESULTS):
        for f in sorted(os.listdir(RESULTS), reverse=True)[:200]:
            if f.endswith(".json"):
                try:
                    r = json.load(open(os.path.join(RESULTS, f)))
                    out.append({"id": r.get("id"), "experiment": r.get("experiment"), "mode": r.get("mode"),
                                "time": r.get("time")})
                except Exception:
                    pass
    return jsonify(out)


@app.get("/api/results/<rid>")
def result(rid):
    if "/" in rid or "\\" in rid or ".." in rid:
        abort(400)
    return send_from_directory(RESULTS, rid + ".json", as_attachment=request.args.get("dl") == "1")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="simulated 10-board chain, no hardware")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--host", default="127.0.0.1")
    a = ap.parse_args()
    fleet.mode = "sim" if a.sim else "live"
    fleet.scan()
    print(f"AetherOS demo dashboard ({fleet.mode}): http://{a.host}:{a.port}  boards: "
          + (", ".join(f"{b['port']}=P{b['pos']}" for b in fleet.infos()) or "none found"))
    app.run(host=a.host, port=a.port, threaded=True, debug=False)
