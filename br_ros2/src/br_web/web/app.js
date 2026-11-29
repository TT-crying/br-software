"use strict";
// BR console: live view of the ROS 2 graph. All state comes from /events (SSE); all actions go to /api/cmd.
const $ = (id) => document.getElementById(id);
const C = { bg: "#10151a", ground: "#2b3642", edge: "#6b7d8f", steel: "#8794a1", chassis: "#5b6b7a", load: "#e3a63a",
  free: "#56616d", accent: "#3fb6a8", bad: "#e5534b", ok: "#4cc38a", text: "#d6dde5", dim: "#8593a1", tof: "#ff5ca8" };
let cfg = null, plan = null, S = null, lastLogId = 0, wheelAng = [0, 0, 0, 0], lastT = 0;
const trail = []; const hist = [];  // top-view trail, strip-chart history

// ------------------------------------------------------------------ plumbing
async function post(c) {
  try {
    const r = await fetch("/api/cmd", { method: "POST", headers: { "Content-Type": "application/json", "X-BR": "1" }, body: JSON.stringify(c) });
    const j = await r.json();
    if (!j.ok) addLog({ lvl: "warn", node: "dashboard", msg: j.error || "command rejected", t: Date.now() / 1e3 });
  } catch (e) { addLog({ lvl: "error", node: "dashboard", msg: "bridge unreachable: " + e, t: Date.now() / 1e3 }); }
}
function addLog(l) {
  const box = $("log"), d = document.createElement("div");
  d.className = l.lvl;
  const t = new Date(l.t * 1e3).toLocaleTimeString();
  d.innerHTML = `<span class="node">${t} ${l.node}</span> ${l.msg.replace(/</g, "&lt;")}`;
  const stick = box.scrollTop + box.clientHeight >= box.scrollHeight - 8;
  box.appendChild(d); while (box.children.length > 200) box.removeChild(box.firstChild);
  if (stick) box.scrollTop = box.scrollHeight;
}
function fit(cv) { const r = cv.getBoundingClientRect(), k = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(r.width * k) || cv.height !== Math.round(r.height * k)) { cv.width = Math.round(r.width * k); cv.height = Math.round(r.height * k); }
  const g = cv.getContext("2d"); g.setTransform(k, 0, 0, k, 0, 0); return [g, r.width, r.height]; }

// ------------------------------------------------------------------ setup
async function init() {
  cfg = await (await fetch("/api/config")).json();
  const sc = $("scenario"); for (const k of Object.keys(cfg.scenarios)) sc.add(new Option(k + " - " + cfg.scenarios[k].description, k));
  sc.value = cfg.scenario; sc.onchange = () => { post({ type: "scenario", name: sc.value }); trail.length = 0; };
  const pl = $("plan"); cfg.plans.forEach((p) => pl.add(new Option(p, p))); pl.onchange = loadPlan; loadPlan();
  $("btn-climb").onclick = () => post({ type: "climb", plan: pl.value, speed: +$("speed").value });
  $("btn-cancel").onclick = () => post({ type: "cancel" });
  $("btn-reset").onclick = () => { post({ type: "reset" }); trail.length = 0; hist.length = 0; };
  $("btn-estop").onclick = () => post(S && S.estop ? { type: "estop", value: false } : { type: "estop", value: true });
  $("speed").oninput = () => ($("speed-o").textContent = (+$("speed").value).toFixed(1) + "x");
  $("tele-speed").oninput = () => ($("tele-o").textContent = (+$("tele-speed").value).toFixed(2) + " m/s");
  for (const n of ["front", "rear"]) { const s = $("tgt-" + n);
    s.oninput = () => ($("tgt-" + n + "-o").textContent = s.value + " mm");
    s.onchange = () => post({ type: "leg", name: n, target: +s.value / 1000 }); }
  for (const n of ["front", "rear"]) $("leg-" + n).innerHTML = `<h3><span>${n}</span><span class="chip" id="${n}-phase">-</span></h3><canvas id="${n}-cv"></canvas>
    <div class="meta"><div class="big" id="${n}-pos">-</div><div class="dim" id="${n}-tgt">-</div>
    <div class="tq"><i id="${n}-tq"></i><u id="${n}-rated"></u></div><div class="dim" id="${n}-tqt">-</div>
    <div class="chips"><span class="chip" id="${n}-latch">-</span><span class="chip" id="${n}-motor">-</span></div><div class="dim" id="${n}-fault"></div></div>`;
  new EventSource("/events").onmessage = (e) => { S = JSON.parse(e.data); $("conn").textContent = "live"; $("conn").className = "chip ok"; };
  const es = new EventSource("/events"); es.onerror = () => { $("conn").textContent = "offline"; $("conn").className = "chip off"; };
  requestAnimationFrame(frame);
}
async function loadPlan() {
  try { plan = await (await fetch("/api/plan/" + $("plan").value)).json(); } catch (e) { plan = null; }
  const ol = $("timeline"); ol.innerHTML = "";
  if (!plan) return;
  plan.ops.forEach((o, i) => { const li = document.createElement("li"); li.id = "op" + i;
    li.innerHTML = `<span class="n">${i + 1}</span><span>${o.note}</span><span class="sup">${o.loaded.join("+")}</span>`; ol.appendChild(li); });
}

// ------------------------------------------------------------------ keyboard / pad teleop
const keys = new Set();
const map = { w: [1, 0, 0], s: [-1, 0, 0], a: [0, 1, 0], d: [0, -1, 0], q: [0, 0, 1], e: [0, 0, -1] };
addEventListener("keydown", (e) => { const k = e.key.toLowerCase(); if (map[k] && !/INPUT|SELECT/.test(document.activeElement.tagName)) { keys.add(k); e.preventDefault(); }
  if (e.key === " ") { post({ type: "estop", value: true }); e.preventDefault(); } });
addEventListener("keyup", (e) => keys.delete(e.key.toLowerCase()));
document.querySelectorAll("#pad button").forEach((b) => { const k = b.dataset.k;
  const on = () => keys.add(k), off = () => keys.delete(k);
  b.onpointerdown = on; b.onpointerup = off; b.onpointerleave = off; b.onpointercancel = off; });
setInterval(() => {
  document.querySelectorAll("#pad button").forEach((b) => b.classList.toggle("on", keys.has(b.dataset.k)));
  if (!keys.size) { if (teleActive) { post({ type: "cmd_vel", vx: 0, vy: 0, wz: 0 }); teleActive = false; } return; }
  let v = [0, 0, 0]; keys.forEach((k) => (v = v.map((x, i) => x + map[k][i])));
  const sp = +$("tele-speed").value; teleActive = true;
  post({ type: "cmd_vel", vx: v[0] * sp, vy: v[1] * sp, wz: v[2] * Math.min(1.2, sp * 3) });
}, 50);
let teleActive = false;

// ------------------------------------------------------------------ drawing: side view
// terrain as a polyline of [x, z] points (ramps), built from the risers for stepped scenarios
function terrainProfile() {
  const sc = cfg.scenarios[$("scenario").value] || { risers: [] };
  if (sc.profile) return sc.profile;
  const pts = [[-6, 0]]; let h = 0;
  for (const [xr, hr] of sc.risers) { pts.push([xr, h], [xr, hr]); h = hr; }
  pts.push([12, h]); return pts;
}
function drawSide() {
  const [g, W, H] = fit($("side")); g.fillStyle = C.bg; g.fillRect(0, 0, W, H);
  const b = S && S.body; const D = b ? b.x : 0, Hh = b ? b.h : 0, th = b ? (b.pitch || 0) : 0;
  const prof = terrainProfile(); const topZ = Math.max(0.9, ...prof.map((p) => p[1] + 0.5));
  const sc = Math.min(W / 2.6, (H - 40) / topZ), x0 = D + 0.35 - W / sc / 2, gy = H - 24;
  const X = (x) => (x - x0) * sc, Y = (z) => gy - z * sc;
  // terrain polygon
  g.fillStyle = C.ground; g.beginPath(); g.moveTo(X(prof[0][0] - 10), H); g.lineTo(X(prof[0][0] - 10), Y(prof[0][1]));
  for (const [px, pz] of prof) g.lineTo(X(px), Y(pz));
  const last = prof[prof.length - 1]; g.lineTo(X(last[0] + 10), Y(last[1])); g.lineTo(X(last[0] + 10), H); g.closePath(); g.fill();
  g.strokeStyle = C.edge; g.lineWidth = 1.5; g.beginPath(); g.moveTo(X(prof[0][0] - 10), Y(prof[0][1]));
  for (const [px, pz] of prof) g.lineTo(X(px), Y(pz)); g.lineTo(X(last[0] + 10), Y(last[1])); g.stroke();
  g.fillStyle = C.dim; g.font = "11px system-ui"; g.textAlign = "left";
  for (let i = 1; i < prof.length; i++) { const [xa, za] = prof[i - 1], [xb, zb] = prof[i];
    if (zb > za + 1e-6 && Math.abs(xb - xa) < 1e-6) g.fillText((zb * 1000).toFixed(0) + " mm", X(xb) + 6, Y(zb) - 5);
    else if (zb > za + 1e-6) g.fillText("ramp " + (Math.atan2(zb - za, xb - xa) * 180 / Math.PI).toFixed(1) + "°", X((xa + xb) / 2) - 30, Y((za + zb) / 2) - 18); }
  for (let m = Math.ceil(x0 * 2) / 2; X(m) < W; m += 0.5) { g.fillStyle = "#3a4651"; g.fillRect(X(m), gy + 2, 1, 6); g.fillStyle = C.dim; g.textAlign = "center"; g.fillText(m.toFixed(1) + " m", X(m), gy + 20); }
  if (!b) { g.fillStyle = C.dim; g.textAlign = "center"; g.fillText("waiting for /br/body_state ...", W / 2, H / 2); return; }
  const R = cfg.robot, loaded = new Set(b.loaded), legs = S.legs || {}, wr = R.wheels.radius;
  // everything on the robot is drawn in the chassis frame: origin = datum, rotated by the pitch
  g.save(); g.translate(X(D), Y(Hh)); g.rotate(-th);
  const bx = (x) => x * sc, bz = (z) => -z * sc;
  for (const p of R.body_parts) { g.fillStyle = "#44525f"; g.fillRect(bx(p.x0), bz(p.z + 0.03), (p.x1 - p.x0) * sc, 0.03 * sc); }
  g.fillStyle = "#3c4854"; g.fillRect(bx(-0.14), bz(0.65), 0.2 * sc, 0.53 * sc);               // mast
  for (const [n, xk, sup] of [["front", "x_front", "FW"], ["rear", "x_rear", "RW"]]) {
    const u = legs[n] ? legs[n].pos : 0, cx = R.wheels[xk];
    g.fillStyle = "#6c7a88"; g.fillRect(bx(cx - 0.025), bz(-u + 0.542), 0.05 * sc, 0.542 * sc);
    const on = loaded.has(sup); g.fillStyle = on ? C.load : "#2a323a"; g.strokeStyle = on ? "#ffd28a" : C.free; g.lineWidth = 2;
    g.beginPath(); g.arc(bx(cx), bz(wr - u), wr * sc, 0, 7); g.fill(); g.stroke();
    const a = wheelAng[n === "front" ? 0 : 2]; g.strokeStyle = on ? "#3a2a08" : "#7a8794"; g.beginPath();
    g.moveTo(bx(cx), bz(wr - u)); g.lineTo(bx(cx) + Math.sin(a) * wr * sc * 0.9, bz(wr - u) + Math.cos(a) * wr * sc * 0.9); g.stroke();
    if (b.load_n) { const F = b.load_n[n === "front" ? 0 : 1]; if (F > 1) arrow(g, bx(cx), bz(-u) - 2, F, C.load); }
  }
  for (const [c, sup, i] of [[R.casters.front, "FC", 2], [R.casters.rear, "RC", 3]]) {
    const on = loaded.has(sup); g.fillStyle = on ? C.load : "#2a323a"; g.strokeStyle = on ? "#ffd28a" : C.free; g.lineWidth = 2;
    g.beginPath(); g.arc(bx(c.x), bz(c.bottom_offset + c.radius), c.radius * sc, 0, 7); g.fill(); g.stroke();
    if (b.load_n && b.load_n[i] > 1) arrow(g, bx(c.x), bz(c.bottom_offset) - 2, b.load_n[i], C.load);
  }
  g.fillStyle = "#fff"; g.beginPath(); g.arc(bx(R.com_x), bz(R.com_z_base || 0.24), 5, 0, 7); g.fill();
  g.strokeStyle = "#000"; g.lineWidth = 1; g.beginPath(); g.arc(bx(R.com_x), bz(R.com_z_base || 0.24), 5, 0, 7); g.stroke();
  g.restore();
  // ToF beam: horizontal in the world, from the (pitched) sensor position
  if (S.tof) { const t = R.tof_front, sx = D + t.x * Math.cos(th) - t.z * Math.sin(th), sz = Hh + t.x * Math.sin(th) + t.z * Math.cos(th);
    g.strokeStyle = C.tof; g.setLineDash([4, 3]); g.lineWidth = 1.5; g.beginPath(); g.moveTo(X(sx), Y(sz)); g.lineTo(X(sx + S.tof), Y(sz)); g.stroke(); g.setLineDash([]);
    g.fillStyle = C.tof; g.textAlign = "left"; g.fillText((S.tof * 1000).toFixed(0) + " mm", X(sx + S.tof / 2) - 14, Y(sz) - 6); }
  if (b.blocked) { g.fillStyle = "rgba(229,83,75,.25)"; g.fillRect(0, 0, W, H); g.fillStyle = "#ffb0aa"; g.font = "bold 14px system-ui"; g.textAlign = "center";
    g.fillText("BLOCKED by terrain (" + b.blocked_by + ")", W / 2, 22); }
  $("view-info").textContent = `x ${(D * 1000).toFixed(0)} mm   H ${(Hh * 1000).toFixed(0)} mm   pitch ${(th * 180 / Math.PI).toFixed(1)}°   terrain ${(b.terrain * 1000).toFixed(0)} mm`;
}
function arrow(g, x, y, F, col) { const L = Math.min(46, 8 + F / 8); g.strokeStyle = col; g.fillStyle = col; g.lineWidth = 2;
  g.beginPath(); g.moveTo(x, y - L); g.lineTo(x, y - 3); g.stroke(); g.beginPath(); g.moveTo(x - 4, y - 8); g.lineTo(x, y - 2); g.lineTo(x + 4, y - 8); g.fill(); }

// ------------------------------------------------------------------ drawing: top view
function drawTop() {
  const [g, W, H] = fit($("top")); g.fillStyle = C.bg; g.fillRect(0, 0, W, H);
  const o = S && S.odom, w = S && S.wheels; if (!o) return;
  const R = cfg.robot, sc = Math.min(W / 1.6, H / 0.8);
  if (!trail.length || Math.hypot(trail[trail.length - 1][0] - o.x, trail[trail.length - 1][1] - o.y) > 0.01) trail.push([o.x, o.y]); if (trail.length > 400) trail.shift();
  const cx = W / 2, cy = H / 2;
  g.strokeStyle = "#2f3a44"; g.lineWidth = 1; g.beginPath(); g.moveTo(0, cy); g.lineTo(W, cy); g.stroke();
  g.fillStyle = "#3a4651"; g.fillRect(cx - 0.29 * sc, cy - 0.19 * sc, 0.58 * sc, 0.38 * sc);   // chassis footprint
  const pos = [[R.wheels.x_front, R.wheels.y_half], [R.wheels.x_front, -R.wheels.y_half], [R.wheels.x_rear, R.wheels.y_half], [R.wheels.x_rear, -R.wheels.y_half]];
  const names = ["FL", "FR", "RL", "RR"], maxw = R.wheels.max_rad_s;
  pos.forEach(([x, y], i) => { const px = cx + x * sc, py = cy - y * sc, ww = R.wheels.width * sc, wl = 2 * R.wheels.radius * sc;
    g.fillStyle = w && w.loaded[i] ? "#7a5a1c" : "#262d34"; g.strokeStyle = w && w.loaded[i] ? C.load : C.free; g.lineWidth = 2;
    g.fillRect(px - wl / 2, py - ww / 2, wl, ww); g.strokeRect(px - wl / 2, py - ww / 2, wl, ww);
    const v = w ? w.vel[i] : 0, L = (v / maxw) * 60; g.strokeStyle = v >= 0 ? C.ok : C.bad; g.lineWidth = 3;
    g.beginPath(); g.moveTo(px, py); g.lineTo(px + L, py); g.stroke();
    g.fillStyle = C.dim; g.font = "11px system-ui"; g.textAlign = "center"; g.fillText(names[i] + " " + v.toFixed(1), px, py + (y > 0 ? -ww / 2 - 6 : ww / 2 + 14)); });
  const sp = Math.hypot(o.vx, o.vy);   // body velocity vector
  g.strokeStyle = "#fff"; g.lineWidth = 2.5; g.beginPath(); g.moveTo(cx, cy); g.lineTo(cx + o.vx * 140, cy - o.vy * 140); g.stroke();
  $("drive-info").textContent = `v ${o.vx.toFixed(2)}, ${o.vy.toFixed(2)} m/s   w ${o.wz.toFixed(2)} rad/s` + (S.drive ? `   src ${S.drive.source}${S.drive.body_raised ? "  (speed capped: body raised)" : ""}` : "");
}

// ------------------------------------------------------------------ legs
function drawLeg(n) {
  const l = S.legs && S.legs[n]; if (!l) return; const [g, W, H] = fit($(n + "-cv")); g.fillStyle = C.bg; g.fillRect(0, 0, W, H);
  const [lo, hi] = cfg.robot.legs.stroke, Y = (u) => 8 + (1 - (u - lo) / (hi - lo)) * (H - 16);   // top = retracted? top = extended (body raised)
  g.fillStyle = "#222b33"; g.fillRect(W / 2 - 7, 8, 14, H - 16);
  for (const s of cfg.robot.legs.latch_slots) { g.fillStyle = C.dim; g.fillRect(W / 2 - 16, Y(s) - 1, 32, 2); g.font = "9px system-ui"; g.textAlign = "left"; g.fillText((s * 1000).toFixed(0), 2, Y(s) + 3); }
  g.fillStyle = C.accent; g.fillRect(W / 2 - 7, Y(l.pos), 14, H - 8 - Y(l.pos));
  g.strokeStyle = "#fff"; g.lineWidth = 2; g.beginPath(); g.moveTo(W / 2 - 14, Y(l.target)); g.lineTo(W / 2 + 14, Y(l.target)); g.stroke();
  if (l.latch) { g.fillStyle = C.load; g.fillRect(W / 2 + 8, Y(l.pos) - 3, 12, 6); }
  const set = (id, t, cls) => { const e = $(n + "-" + id); e.textContent = t; if (cls !== undefined) e.className = "chip " + cls; };
  set("phase", l.phase, l.phase === "FAULT" ? "bad" : l.phase === "IDLE" ? "ok" : "run");
  $(n + "-pos").textContent = (l.pos * 1000).toFixed(0) + " mm"; $(n + "-tgt").textContent = "target " + (l.target * 1000).toFixed(0) + " mm";
  const tq = Math.abs(l.torque), r = l.rated; $(n + "-tq").style.width = Math.min(100, (tq / (r * 1.5)) * 100) + "%";
  $(n + "-tq").style.background = tq > r ? C.bad : tq > 0.8 * r ? C.load : C.ok; $(n + "-rated").style.left = (r / (r * 1.5)) * 100 + "%";
  $(n + "-tqt").textContent = tq.toFixed(2) + " N.m  (rated " + r.toFixed(1) + ")";
  set("latch", l.latch ? "pin in hole " + (l.slot >= 0 ? (cfg.robot.legs.latch_slots[l.slot] * 1000).toFixed(0) : "") : "pin out", l.latch ? "ok" : "warn");
  set("motor", l.motor ? "motor on" : "motor off", l.motor ? "run" : "off"); $(n + "-fault").textContent = l.fault || "";
}

// ------------------------------------------------------------------ body panel, chart, climb panel
function drawBody() {
  const b = S.body; if (!b) return; const k = (a, v, c) => `<div><span>${a}</span><span class="${c || ""}">${v}</span></div>`;
  $("body-grid").innerHTML = k("Loaded", b.loaded.join(" + ") || "none") + k("Stable", b.stable ? "yes" : "NO", b.stable ? "ok" : "bad") +
    k("COM margin front", (b.mf * 1000).toFixed(0) + " mm", b.mf < 0.03 ? "bad" : "") + k("COM margin rear", (b.mr * 1000).toFixed(0) + " mm", b.mr < 0.03 ? "bad" : "") +
    k("Load FW / RW", b.load_n[0].toFixed(0) + " / " + b.load_n[1].toFixed(0) + " N") + k("Load FC / RC", b.load_n[2].toFixed(0) + " / " + b.load_n[3].toFixed(0) + " N") +
    k("Min clearance", (b.clear * 1000).toFixed(0) + " mm (" + b.clear_part + ")", b.clear < 0.01 ? "bad" : "") + k("ToF front", S.tof ? (S.tof * 1000).toFixed(0) + " mm" : "no echo") +
    k("E-stop", S.estop ? "PRESSED" : "released", S.estop ? "bad" : "ok");
  const ch = $("chart"), [g, W, H] = fit(ch); g.fillStyle = C.bg; g.fillRect(0, 0, W, H);
  const now = S.t, T = 20; hist.push([now, S.legs.front ? Math.abs(S.legs.front.torque) : 0, S.legs.rear ? Math.abs(S.legs.rear.torque) : 0, b.h]);
  while (hist.length && now - hist[0][0] > T) hist.shift();
  const X = (t) => W - ((now - t) / T) * W, Yt = (v) => H - 6 - (v / 5) * (H - 12), Yh = (v) => H - 6 - (v / 0.35) * (H - 12);
  g.strokeStyle = C.bad; g.setLineDash([4, 3]); g.beginPath(); g.moveTo(0, Yt(3)); g.lineTo(W, Yt(3)); g.stroke(); g.setLineDash([]);
  [[1, C.accent, Yt], [2, "#5aa2e6", Yt], [3, "#b79cf5", Yh]].forEach(([i, col, Y]) => { g.strokeStyle = col; g.lineWidth = 1.5; g.beginPath();
    hist.forEach((p, j) => (j ? g.lineTo(X(p[0]), Y(p[i])) : g.moveTo(X(p[0]), Y(p[i])))); g.stroke(); });
}
function updateClimb() {
  const c = S.climb; if (!c) return; const st = $("climb-state"); st.textContent = c.state;
  st.className = "chip " + ({ RUNNING: "run", DONE: "ok", FAILED: "bad", CANCELED: "warn" }[c.state] || "");
  $("climb-bar").style.width = (c.state === "DONE" ? 100 : c.progress * 100) + "%";
  $("climb-text").textContent = c.state === "IDLE" ? "idle" : `${c.phase}   ${c.elapsed.toFixed(1)} s` + (c.est ? ` (plan estimate ${c.est.toFixed(1)} s)` : "") + (c.message ? "\n" + c.message : "");
  $("climb-text").style.color = c.state === "FAILED" ? "#ff8a82" : c.state === "DONE" ? C.ok : "";
  $("climb-text").style.whiteSpace = "pre-wrap";
  if (!plan || c.plan !== $("plan").value) return;
  plan.ops.forEach((o, i) => { const li = $("op" + i); if (!li) return; const idx = i + 1;
    li.className = c.state === "DONE" || (c.state !== "IDLE" && idx < c.step) ? "done" : (c.state === "RUNNING" || c.state === "FAILED") && idx === c.step ? "cur" : "";
    if (li.className === "cur") li.scrollIntoView({ block: "nearest" }); });
}
function frame(t) {
  const dt = Math.min(0.1, (t - lastT) / 1e3); lastT = t;
  if (cfg && S) {
    if (S.wheels) S.wheels.vel.forEach((v, i) => (wheelAng[i] += v * dt));
    $("btn-estop").classList.toggle("on", S.estop); $("btn-estop").textContent = S.estop ? "E-STOP ACTIVE: release" : "E-STOP";
    drawSide(); drawTop(); drawLeg("front"); drawLeg("rear"); drawBody(); updateClimb();
    if (S.logs) for (const l of S.logs) if (l.id > lastLogId) { lastLogId = l.id; addLog(l); }
    $("topics").textContent = Object.entries(S.hz || {}).filter(([k]) => /body_state|wheel_state|odom|tof|climb_status/.test(k)).map(([k, v]) => k.split("/").pop() + " " + v + " Hz").join("  ·  ");
  } else if (cfg) drawSide();
  requestAnimationFrame(frame);
}
init();
