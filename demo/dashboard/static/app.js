"use strict";
const $ = (s, el = document) => el.querySelector(s);
const $$ = (s, el = document) => [...el.querySelectorAll(s)];
const esc = s => String(s ?? "").replace(/[&<>"]/g, c => ({"&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;"}[c]));
const N = 10;
let S = {mode: "live", boards: [], chain: [], paper: {}, running: null};
const data = {};            // per-experiment live points and rows

// ------------------------------------------------------------------ presets
const PRESETS = {
  python: [
    ["Threshold rule (LED on GPIO4)", `import aether
TH = 30.0
temp = 31.5
aether.gpio_mode(4, aether.OUT)
aether.gpio_write(4, 1 if temp > TH else 0)
print("LED", "on" if temp > TH else "off", "at", temp)`],
    ["Moving average", `vals = [24.1, 24.9, 25.6, 26.2, 27.0, 28.4, 29.9, 31.2]
avg = sum(vals) / len(vals)
print("average", round(avg, 2), "alarm" if avg > 27 else "ok")`],
    ["Hello", `print("hello from the far end of the chain")`],
  ],
  c: [
    ["Threshold rule", `#include <stdio.h>
float temp = 31.5;
float th = 30.0;
printf("LED %s at %.1f\\n", temp > th ? "on" : "off", temp);`],
    ["Hello", `#include <stdio.h>
printf("hello from C\\n");`],
  ],
  aether: [
    ["Telemetry rule", `temp := 24.5 + (random(0, 10) * 0.1); print('Aether rule:', temp, 'C')`],
  ],
};
const FAULTS = [
  ["python", "Infinite loop", `while True:\n    pass`, true],
  ["python", "Division by zero", `x = 1 / 0\nprint(x)`, true],
  ["python", "Runaway recursion", `def f(n):\n    return f(n + 1)\nf(0)`, true],
  ["c", "NULL dereference", `#include <stdio.h>\nint *p = NULL;\n*p = 42;\nprintf("%d\\n", *p);`, true],
  ["c", "Protected register write", `int *r = (int *)0x3FF480B0;\n*r = 1;`, true],
  ["python", "Normal rule", PRESETS.python[0][1], false],
  ["c", "Normal C program", PRESETS.c[0][1], false],
];

// ------------------------------------------------------------------ api
async function api(path, body) {
  const r = await fetch(path, body === undefined ? {} : {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)});
  const j = await r.json().catch(() => ({}));
  if (!r.ok && j.error) toast(j.error);
  return j;
}
function toast(msg) { logLine({port: "ui", dir: "rx", line: "⚠ " + msg}); setStatus(msg, "bad"); }

// ------------------------------------------------------------------ chain drawing
const X = i => 60 + i * 120, Y = 78;
function drawChain() {
  const svg = $("#chain");
  const usb = new Set(S.boards.filter(b => b.pos != null).map(b => b.pos));
  let h = "";
  for (let i = 0; i < N - 1; i++) h += `<line class="link" id="ln${i}" x1="${X(i) + 34}" y1="${Y}" x2="${X(i + 1) - 34}" y2="${Y}"/>`;
  for (let i = 0; i < N; i++) {
    const mac = S.chain[i] ? S.chain[i].mac.slice(-8) : "";
    const b = S.boards.find(b => b.pos === i);
    h += `<g class="node ${usb.has(i) ? "usb" : ""}" id="nd${i}">
      ${usb.has(i) ? `<circle class="ring" cx="${X(i)}" cy="${Y}" r="38"/>` : ""}
      <circle class="core" cx="${X(i)}" cy="${Y}" r="31"/>
      <text class="lbl" x="${X(i)}" y="${Y + 6}" text-anchor="middle">P${i}</text>
      <text class="sub" x="${X(i)}" y="${Y + 60}" text-anchor="middle">${mac}</text>
      <text class="sub" x="${X(i)}" y="${Y + 78}" text-anchor="middle">${b ? esc(b.port) : "charger"}</text>
      <text class="sub" id="tag${i}" x="${X(i)}" y="${Y - 46}" text-anchor="middle"></text></g>`;
  }
  svg.innerHTML = h;
}
let replayTimer = [];
function clearChain() {
  replayTimer.forEach(clearTimeout); replayTimer = [];
  $$(".node").forEach(n => n.classList.remove("lit", "src", "got", "miss"));
  $$(".link").forEach(l => l.classList.remove("lit"));
  for (let i = 0; i < N; i++) { const t = $("#tag" + i); if (t) t.textContent = ""; }
}
function onPush(e) {
  if (e.burst) return;
  clearChain();
  $("#nd" + e.src)?.classList.add("src");
  $("#tag" + e.src).textContent = `${e.bytes} B`;
  setReadout("sending…", "", `${e.bytes} B of source from P${e.src}`);
}
// The real crossing takes ~0.1-0.6 s; we replay the path hop by hop, slowed so people can follow it.
function onArrive(e) {
  if (e.burst) {
    burstArrived++;
    $("#burst-counter").textContent = `${burstArrived} arrived`;
    pulse(e.dst);
    return;
  }
  const src = e.src, dst = e.dst, step = dst > src ? 1 : -1;
  if (!e.delivered) {
    $("#nd" + dst)?.classList.add("miss");
    $("#tag" + dst).textContent = "not arrived";
    setReadout("lost", "bad", `no arrival at P${dst} within the wait`);
    return;
  }
  const hops = Math.abs(dst - src), per = 1400 / hops;
  for (let k = 1; k <= hops; k++) {
    replayTimer.push(setTimeout(() => {
      const node = src + k * step, link = step > 0 ? node - 1 : node;
      $("#ln" + link)?.classList.add("lit");
      $("#nd" + node)?.classList.add(k === hops ? "got" : "lit");
    }, k * per));
  }
  replayTimer.push(setTimeout(() => {
    $("#tag" + dst).textContent = `${e.ms} ms`;
    const fr = e.frames ? ` · ${e.frames} frame${e.frames > 1 ? "s" : ""} per hop` : "";
    setReadout(`${e.ms} ms`, "ok", `${e.source_B} B rule · ${e.hops} hops${fr} · counter ${e.counter}`);
  }, hops * per + 50));
  $("#replaynote").textContent = `path replayed slowly; the real crossing took ${e.ms} ms`;
}
function pulse(i) {
  const n = $("#nd" + i); if (!n) return;
  n.classList.add("got"); setTimeout(() => n.classList.remove("got"), 120);
}
function setReadout(big, cls, sub) {
  $("#readout").innerHTML = `<span class="big ${cls}">${esc(big)}</span><span class="muted">${esc(sub)}</span>`;
}

// ------------------------------------------------------------------ charts (plain SVG)
function chart(el, o) {
  const W = 760, H = 280, L = 56, R = 16, T = 14, B = 40;
  const pts = o.series.flatMap(s => s.points).concat(o.ref || []);
  if (!pts.length) { el.innerHTML = ""; return; }
  const xs = pts.map(p => p.x), ys = pts.filter(p => p.y != null).map(p => p.y);
  let x0 = o.x0 ?? Math.min(...xs), x1 = Math.max(...xs); if (x1 === x0) x1 = x0 + 1;
  let y1 = Math.max(10, ...ys) * 1.12;
  const sx = x => L + (x - x0) / (x1 - x0) * (W - L - R), sy = y => H - B - y / y1 * (H - T - B);
  let g = "";
  const ticks = 5;
  for (let i = 0; i <= ticks; i++) {
    const v = y1 * i / ticks, y = sy(v);
    g += `<line x1="${L}" x2="${W - R}" y1="${y}" y2="${y}" stroke="#ECEAE2"/><text x="${L - 6}" y="${y + 4}" text-anchor="end">${Math.round(v)}</text>`;
  }
  const xt = o.xticks || [...new Set(xs)].sort((a, b) => a - b);
  xt.forEach(v => g += `<text x="${sx(v)}" y="${H - B + 18}" text-anchor="middle">${v}</text>`);
  g += `<text x="${(L + W - R) / 2}" y="${H - 4}" text-anchor="middle">${esc(o.xlabel)}</text>`;
  g += `<text transform="translate(14 ${(T + H - B) / 2}) rotate(-90)" text-anchor="middle">${esc(o.ylabel)}</text>`;
  if (o.ref && o.ref.length) {
    const r = [...o.ref].sort((a, b) => a.x - b.x);
    g += `<polyline fill="none" stroke="#14213D" stroke-width="2" stroke-dasharray="6 5" points="${r.map(p => `${sx(p.x)},${sy(p.y)}`).join(" ")}"/>`;
    r.forEach(p => g += `<circle cx="${sx(p.x)}" cy="${sy(p.y)}" r="3.5" fill="#14213D"/>`);
  }
  o.series.forEach(s => {
    if (s.line && s.points.length > 1) {
      const P = [...s.points].filter(p => p.y != null).sort((a, b) => a.x - b.x);
      g += `<polyline fill="none" stroke="${s.color}" stroke-width="2.5" points="${P.map(p => `${sx(p.x)},${sy(p.y)}`).join(" ")}"/>`;
    }
    s.points.forEach(p => {
      if (p.y == null) g += `<text x="${sx(p.x)}" y="${H - B - 6}" text-anchor="middle" fill="#B3261E" font-weight="700">✕</text>`;
      else g += `<circle cx="${sx(p.x) + (p.j || 0)}" cy="${sy(p.y)}" r="${s.r || 4}" fill="${s.color}" fill-opacity="${s.op || .55}"/>`;
    });
  });
  let lg = "", lx = L + 8;
  (o.legend || []).forEach(([c, t, dash]) => {
    lg += dash ? `<line x1="${lx}" x2="${lx + 18}" y1="${T + 8}" y2="${T + 8}" stroke="${c}" stroke-width="2" stroke-dasharray="5 4"/>`
               : `<circle cx="${lx + 9}" cy="${T + 8}" r="5" fill="${c}"/>`;
    lg += `<text x="${lx + 24}" y="${T + 12}">${esc(t)}</text>`; lx += 32 + t.length * 6.6;
  });
  el.innerHTML = `<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="${esc(o.ylabel)} by ${esc(o.xlabel)}">${g}${lg}</svg>`;
}
const COLORS = ["#A8441A", "#2C5DA8", "#1F7A4D", "#7A4FA3", "#B8860B"];

function drawSweep(exp) {
  const d = data[exp] || {points: [], rows: []};
  const ref = Object.entries(S.paper[exp === "sizes" ? "sizes" : "reverse"] || {}).map(([x, y]) => ({x: +x, y}));
  const med = d.rows.filter(r => r.median_ms != null).map(r => ({x: r.size_B, y: r.median_ms}));
  chart($("#chart-" + exp), {
    xlabel: "rule size (bytes of source)", ylabel: "first board → last board (ms)", x0: 0,
    series: [{points: d.points.map((p, i) => ({...p, j: (i % 5 - 2) * 3})), color: COLORS[0], r: 3.5, op: .35},
             {points: med, color: COLORS[0], line: true, r: 5, op: 1}],
    ref, legend: [[COLORS[0], "this run (dots: each push, line: median)"], ["#14213D", "paper, Table IV", true]],
  });
  table("#tbl-" + exp, ["Size", "Frames/hop", "Delivered", "Hops", "Median", "Min–max", "Paper"], d.rows.map(r => [
    r.size_B + " B", r.frames ?? "–", [`${r.delivered}/${r.of}`, r.delivered === r.of ? "ok" : "bad"], (r.hops || []).join(", ") || "–",
    r.median_ms != null ? r.median_ms + " ms" : "–", r.min_ms != null ? `${r.min_ms}–${r.max_ms}` : "–", r.paper_ms ? r.paper_ms + " ms" : "–"]));
}
function drawBurst() {
  const d = data.burst || {points: [], rows: []};
  chart($("#chart-burst"), {xlabel: "push number (in arrival order)", ylabel: "time to reach the last board (ms)", x0: 0,
    xticks: [], series: [{points: d.points, color: COLORS[0], r: 3.5, op: .8}],
    ref: S.paper.burst50 && d.points.length ? [{x: 0, y: S.paper.burst50}, {x: Math.max(...d.points.map(p => p.x)), y: S.paper.burst50}] : [],
    legend: [[COLORS[0], "each push"], ["#14213D", "paper median, 50 pushes in 3 s", true]]});
  table("#tbl-burst", ["Pushes", "Gap", "Delivered", "Sent over", "Median", "Max", "Paper"], d.rows.map(r => [
    r.count, r.gap_ms + " ms", [`${r.delivered}/${r.count}`, r.delivered === r.count ? "ok" : "bad"], r.send_span_ms + " ms",
    r.median_ms != null ? r.median_ms + " ms" : "–", r.max_ms != null ? r.max_ms + " ms" : "–", r.paper_ms ? r.paper_ms + " ms" : "–"]));
}
function drawGaps() {
  const d = data.gaps || {points: [], rows: []};
  const gaps = [...new Set(d.points.map(p => p.gap_ms))];
  chart($("#chart-gaps"), {xlabel: "push number (in arrival order)", ylabel: "time to reach the last board (ms)", x0: 0, xticks: [],
    series: gaps.map((g, i) => ({points: d.points.filter(p => p.gap_ms === g), color: COLORS[i % 5], r: 3.5, op: .8})),
    legend: gaps.map((g, i) => [COLORS[i % 5], `${g} ms apart`])});
  table("#tbl-gaps", ["Gap", "Delivered", "Median", "Max", "Paper median", "Last board: coalesced"], d.rows.map(r => [
    r.gap_ms + " ms", [`${r.delivered}/${r.count}`, r.delivered === r.count ? "ok" : "bad"], r.median_ms != null ? r.median_ms + " ms" : "–",
    r.max_ms != null ? r.max_ms + " ms" : "–", r.paper_ms ? r.paper_ms + " ms" : "–", r.counters_last_board?.coalesced ?? "–"]));
}
function table(sel, head, rows) {
  const el = $(sel); if (!el) return;
  if (!rows.length) { el.innerHTML = ""; return; }
  el.innerHTML = `<tr>${head.map(h => `<th>${esc(h)}</th>`).join("")}</tr>` + rows.map(r =>
    `<tr>${r.map(c => Array.isArray(c) ? `<td class="${c[1]}">${esc(c[0])}</td>` : `<td>${esc(c)}</td>`).join("")}</tr>`).join("");
}

// ------------------------------------------------------------------ console
const logEl = () => $("#log");
let logN = 0;
function logLine(e) {
  const f = $("#con-filter").value;
  if (f && e.port !== f) return;
  if (e.noise && $("#con-noise").checked) return;
  const el = logEl(), stick = el.scrollTop + el.clientHeight >= el.scrollHeight - 30;
  const d = document.createElement("div");
  const cls = e.dir === "tx" ? "tx" : /arrived after|UNLOCKED|✓/.test(e.line) ? "arr" : "";
  d.className = cls;
  d.innerHTML = `<span class="p">${esc(e.pos != null ? "P" + e.pos : e.port)}</span>${e.dir === "tx" ? "› " : ""}${esc(e.line)}`;
  el.appendChild(d);
  if (++logN > 900) { el.firstChild.remove(); logN--; }
  if (stick) el.scrollTop = el.scrollHeight;
}

// ------------------------------------------------------------------ state + boards
function renderBoards() {
  $("#mode-live").classList.toggle("on", S.mode === "live");
  $("#mode-sim").classList.toggle("on", S.mode === "sim");
  $("#simbanner").classList.toggle("hidden", S.mode !== "sim");
  const placed = S.boards.filter(b => b.pos != null);
  $("#nobanner").classList.toggle("hidden", !(S.mode === "live" && placed.length < 2));
  $("#usb").innerHTML = S.boards.length ? S.boards.map(b => `${esc(b.port)}=<b>${b.pos != null ? "P" + b.pos : "?"}</b>`).join(" · ") : "no boards on USB";
  const opts = S.boards.map(b => `<option value="${esc(b.port)}">${esc(b.port)}${b.pos != null ? " (P" + b.pos + ")" : ""}</option>`).join("");
  for (const id of ["#break-port", "#wifi-tester", "#con-port"]) { const v = $(id).value; $(id).innerHTML = opts; if (v) $(id).value = v; }
  const fv = $("#con-filter").value;
  $("#con-filter").innerHTML = `<option value="">all boards</option>` + S.boards.map(b => `<option>${esc(b.port)}</option>`).join("");
  $("#con-filter").value = fv;
  table("#tbl-boards", ["Port", "Position", "Base MAC", "Status", ""], []);
  const tb = $("#tbl-boards");
  tb.innerHTML = `<tr><th>Port</th><th>Position</th><th>Base MAC</th><th>Status</th><th>Actions</th></tr>` + S.boards.map(b => `<tr>
    <td>${esc(b.port)}</td><td>${b.pos != null ? "P" + b.pos : "–"}</td><td>${esc(b.mac || "–")}</td><td class="${b.status === "ready" ? "ok" : "bad"}">${esc(b.status)}</td>
    <td><button class="ghost small" data-reset="${esc(b.port)}">Reset</button>
        <select data-pos="${esc(b.port)}">${Array.from({length: N}, (_, i) => `<option ${b.pos === i ? "selected" : ""}>${i}</option>`).join("")}</select>
        <button class="ghost small" data-config="${esc(b.port)}">Set position</button></td></tr>`).join("");
  drawChain();
}
function setStatus(txt, cls = "idle") {
  $("#status span").className = cls; $("#status span").textContent = txt;
}
function setRunning(name) {
  S.running = name;
  $$(".go[data-run], [data-run]").forEach(b => b.disabled = !!name);
  $("#stop").classList.toggle("hidden", !name);
  setStatus(name ? `Running: ${LABEL[name] || name}` : "Ready", name ? "run" : "idle");
}
const LABEL = {push: "push a rule", run_local: "run on the board", sizes: "size sweep", reverse: "reverse direction", burst: "burst",
  gaps: "burst speed", ping: "radio ping", wifi: "Wi-Fi test", counters: "relay counters"};

// ------------------------------------------------------------------ events
function onEvent(e) {
  switch (e.t) {
    case "log": logLine(e); break;
    case "boards": S.boards = e.boards; S.mode = e.mode; renderBoards(); break;
    case "board": { const i = S.boards.findIndex(b => b.port === e.board.port); if (i >= 0) S.boards[i] = e.board; renderBoards(); break; }
    case "push": onPush(e); break;
    case "arrive": onArrive(e); break;
    case "exp_start":
      setRunning(e.exp);
      if (["sizes", "reverse", "burst", "gaps"].includes(e.exp)) data[e.exp] = {points: [], rows: []};
      if (e.exp === "burst" || e.exp === "gaps") { burstArrived = 0; clearChain(); }
      if (e.exp === "wifi") { $("#wifi-lines").textContent = ""; table("#tbl-wifi", [], []); }
      if (e.exp === "ping") table("#tbl-ping", [], []);
      if (e.exp === "counters") countersRows = [];
      break;
    case "point": {
      const d = data[e.exp] || (data[e.exp] = {points: [], rows: []});
      d.points.push({x: e.x, y: e.y, gap_ms: e.gap_ms});
      redraw(e.exp); break;
    }
    case "row": {
      if (e.exp === "ping") { pingRows.push(e.row); drawPing(); break; }
      if (e.exp === "wifi") { wifiRows.push(e.row); drawWifi(); break; }
      if (e.exp === "counters") { countersRows.push(e.row); drawCounters(); break; }
      const d = data[e.exp] || (data[e.exp] = {points: [], rows: []});
      d.rows.push(e.row); redraw(e.exp); break;
    }
    case "burst_start": burstArrived = 0; $("#burst-counter").textContent = `0 / ${e.count} arrived`; break;
    case "local_wait": $("#break-timer").classList.remove("hidden"); $("#break-timer").textContent = `running… ${e.elapsed_s.toFixed(1)} s`; break;
    case "local_out": showLocal(e.lines, null); $("#break-timer").textContent = `output after ${e.elapsed_s} s`; break;
    case "wifi_line": $("#wifi-lines").textContent += `P${e.target}  ${e.line}\n`; $("#wifi-lines").scrollTop = 1e9; break;
    case "flash": $("#flash-log").textContent += e.line + "\n"; $("#flash-log").scrollTop = 1e9; break;
    case "exp_done": onDone(e); break;
  }
}
function redraw(exp) { if (exp === "sizes" || exp === "reverse") drawSweep(exp); else if (exp === "burst") drawBurst(); else if (exp === "gaps") drawGaps(); }
let burstArrived = 0, pingRows = [], wifiRows = [], countersRows = [];
function drawPing() {
  table("#tbl-ping", ["From", "To", "Replies", "Median RTT", "95th pct", "Max", "Paper"], pingRows.map(r => [
    "P" + r.from, "P" + r.to, r.recv != null ? [`${r.recv}/${r.sent}`, r.recv === r.sent ? "ok" : "bad"] : ["no answer", "bad"],
    r.p50_ms != null ? r.p50_ms.toFixed(2) + " ms" : "–", r.p95_ms != null ? r.p95_ms.toFixed(2) + " ms" : "–",
    r.max_ms != null ? r.max_ms.toFixed(2) + " ms" : "–", (S.paper.ping_ms || "") + " ms"]));
}
function drawWifi() {
  table("#tbl-wifi", ["Target", "Join", "HTTP ping", "Median", "4 KB upload", "Median", "Reboots back", "Errors"], wifiRows.map(r => [
    r.target, r.join_ms != null ? r.join_ms + " ms" : "–", r.ping_ok, r.ping_ms_median != null ? r.ping_ms_median + " ms" : "–",
    r.upload_ok, r.upload_KiBps_median != null ? r.upload_KiBps_median + " KiB/s" : "–", r.reboots_ok, (r.errors || []).join("; ") || "–"]));
}
function drawCounters() {
  table("#tbl-counters", ["Board", "relayed", "dups", "retries", "tx_fail", "dropped", "coalesced"], countersRows.map(r => [
    r.pos != null ? "P" + r.pos : r.port, r.relayed ?? "–", r.dups ?? "–", r.tx_retries ?? "–",
    [r.tx_fail ?? "–", r.tx_fail ? "bad" : ""], [r.jobs_dropped ?? "–", r.jobs_dropped ? "bad" : ""], r.coalesced ?? "–"]));
}
function showLocal(lines, res) {
  const html = lines.map(l => `<span class="${/error|✗|stopped|exceed|blocked/i.test(l) ? "err" : /✓/.test(l) ? "okl" : ""}">${esc(l)}</span>`).join("\n");
  let v = "";
  if (res) {
    const bad = lines.some(l => /error|✗|stopped|exceed|blocked/i.test(l));
    v = `<div class="verdict"><div class="${bad ? "bad" : "good"}"><span class="muted">program</span><b>${bad ? "stopped" : "ran"}</b></div>
         <div class="${res.node_alive_after ? "good" : "bad"}"><span class="muted">node afterwards</span><b>${res.node_alive_after ? "still running" : "no answer"}</b></div>
         <div><span class="muted">first output after</span><b>${res.seconds_to_output != null ? res.seconds_to_output + " s" : "–"}</b></div></div>`;
  }
  $("#break-result").innerHTML = v + `<div class="outbox">${html || "(no output)"}</div>`;
}
function onDone(e) {
  setRunning(null);
  $("#break-timer").classList.add("hidden");
  if (e.error) { toast(e.error); return; }
  if (e.stopped) { setStatus("Stopped", "idle"); return; }
  const r = e.result;
  if (e.exp === "push") {
    const p = r.push;
    $("#push-result").innerHTML = p.delivered
      ? `<div class="verdict"><div class="good"><span class="muted">arrived at P${p.dst}</span><b>${p.ms} ms</b></div><div><span class="muted">hops</span><b>${p.hops}</b></div>
         <div><span class="muted">frames per hop</span><b>${p.frames ?? "–"}</b></div><div><span class="muted">on air per hop</span><b>${p.on_air_B ?? "–"} B</b></div></div>
         <div class="muted">What P${p.dst} printed when it ran the rule:</div><div class="outbox">${esc((p.output || []).join("\n")) || "(no output)"}</div>`
      : `<div class="verdict"><div class="bad"><span class="muted">P${p.dst}</span><b>not arrived</b></div></div><p class="muted">Check that every board in between is powered (see Relay counters: tx_fail rises on the board before a gap).</p>`;
  }
  if (e.exp === "run_local") showLocal(r.output, r);
  setStatus(`Done: ${LABEL[e.exp] || e.exp} · saved`, "idle");
  loadRuns();
}

// ------------------------------------------------------------------ actions
function params(name) {
  const checked = id => $$(`#${id} input:checked`).map(i => +i.value);
  switch (name) {
    case "push": return {code: $("#push-code").value, lang: $("#push-lang").value, direction: $("#push-dir").value};
    case "run_local": return {port: $("#break-port").value, code: $("#break-code").value, lang: $("#break-lang").value};
    case "sizes": return {sizes: checked("sizes-list"), reps: +$("#sizes-reps").value};
    case "reverse": return {sizes: checked("reverse-list"), reps: +$("#reverse-reps").value};
    case "burst": return {count: +$("#burst-count").value, gap_ms: +$("#burst-gap").value};
    case "gaps": return {gaps: checked("gaps-list"), count: +$("#gaps-count").value};
    case "ping": return {count: +$("#ping-count").value};
    case "wifi": return {tester: $("#wifi-tester").value, targets: checked("wifi-targets"), trials: +$("#wifi-trials").value, reboots: +$("#wifi-reboots").value};
    default: return {};
  }
}
async function run(name) {
  if (name === "push") $("#push-result").innerHTML = "";
  if (name === "run_local") { $("#break-result").innerHTML = ""; $("#break-timer").classList.remove("hidden"); $("#break-timer").textContent = "sending…"; }
  if (name === "wifi") wifiRows = [];
  if (name === "ping") pingRows = [];
  await api("/api/run/" + name, params(name));
}
function checks(id, vals, on, fmt = v => v) {
  $("#" + id).innerHTML = vals.map(v => `<label><input type="checkbox" value="${v}" ${on.includes(v) ? "checked" : ""}> ${fmt(v)}</label>`).join("");
}
function fillPushPresets() {
  const l = $("#push-lang").value;
  $("#push-preset").innerHTML = PRESETS[l].map((p, i) => `<option value="${i}">${esc(p[0])}</option>`).join("");
  $("#push-code").value = PRESETS[l][0][1]; updSize();
}
function updSize() { $("#push-size").textContent = `${new Blob([$("#push-code").value]).size} B of source · a firmware image is 168,000 B`; }
async function loadRuns() {
  const runs = await api("/api/results");
  const t = $("#tbl-runs");
  t.innerHTML = `<tr><th>When</th><th>Experiment</th><th>Mode</th><th></th></tr>` + runs.map(r =>
    `<tr><td>${esc(r.time)}</td><td>${esc(LABEL[r.experiment] || r.experiment)}</td><td>${r.mode === "sim" ? "simulator" : "real boards"}</td>
     <td><a href="/api/results/${encodeURIComponent(r.id)}" target="_blank">view</a> · <a href="/api/results/${encodeURIComponent(r.id)}?dl=1">download</a></td></tr>`).join("");
}

function init() {
  checks("sizes-list", [40, 400, 800, 1200, 1600, 1900], [40, 400, 800, 1200, 1600, 1900], v => v + " B");
  checks("reverse-list", [40, 900], [40, 900], v => v + " B");
  checks("gaps-list", [20, 50, 150, 300], [20, 50, 150, 300], v => v + " ms");
  checks("wifi-targets", [1, 2, 3, 4, 5, 6, 7, 8], [1], v => "P" + v);
  checks("flash-list", [...Array(N).keys()], [], v => "P" + v);
  fillPushPresets();
  $("#push-lang").onchange = fillPushPresets;
  $("#push-preset").onchange = () => { $("#push-code").value = PRESETS[$("#push-lang").value][+$("#push-preset").value][1]; updSize(); };
  $("#push-code").oninput = updSize;
  $("#break-presets").innerHTML = FAULTS.map((f, i) => `<button data-fault="${i}" class="${f[3] ? "bad" : ""}">${f[3] ? "💥 " : "✓ "}${esc(f[1])}</button>`).join("");
  $("#break-presets").onclick = ev => {
    const b = ev.target.closest("[data-fault]"); if (!b) return;
    const f = FAULTS[+b.dataset.fault]; $("#break-lang").value = f[0]; $("#break-code").value = f[2];
  };
  $("#break-code").value = FAULTS[0][2];
  $$("#tabs button").forEach(b => b.onclick = () => {
    $$("#tabs button").forEach(x => x.classList.toggle("on", x === b));
    $$(".tab").forEach(t => t.classList.toggle("on", t.id === "tab-" + b.dataset.tab));
    if (b.dataset.tab === "runs") loadRuns();
  });
  document.addEventListener("click", ev => {
    const r = ev.target.closest("[data-run]"); if (r && !r.disabled) { run(r.dataset.run); return; }
    const rs = ev.target.closest("[data-reset]"); if (rs) { api("/api/reset", {port: rs.dataset.reset}); return; }
    const c = ev.target.closest("[data-config]");
    if (c) { const sel = $(`select[data-pos="${CSS.escape(c.dataset.config)}"]`); api("/api/configure", {port: c.dataset.config, pos: +sel.value}); }
  });
  $("#stop").onclick = () => api("/api/stop", {});
  $("#rescan").onclick = async () => { $("#usb").textContent = "scanning…"; await api("/api/scan", {}); };
  $$(".modes button").forEach(b => b.onclick = async () => { $("#usb").textContent = "switching…"; await api("/api/mode", {mode: b.dataset.mode}); });
  $("#flash-go").onclick = () => { $("#flash-log").textContent = ""; api("/api/flash", {positions: $$("#flash-list input:checked").map(i => +i.value), configure_only: $("#flash-config").checked}); };
  $("#con-form").onsubmit = ev => { ev.preventDefault(); const cmd = $("#con-cmd").value.trim(); if (cmd) api("/api/console", {port: $("#con-port").value, cmd}); $("#con-cmd").value = ""; };
  $("#con-filter").onchange = () => { $("#log").innerHTML = ""; logN = 0; };

  api("/api/state").then(s => { Object.assign(S, s); renderBoards(); setRunning(s.running); });
  const es = new EventSource("/events");
  es.onmessage = m => onEvent(JSON.parse(m.data));
  es.onerror = () => setStatus("Lost connection to the dashboard server; retrying…", "bad");
  es.onopen = () => { if (!S.running) setStatus("Ready"); };
}
init();
