"use strict";

const $ = id => document.getElementById(id);
const token = location.hash.slice(1) || sessionStorage.getItem("neuroexo-token") || "";
if (token) {
  sessionStorage.setItem("neuroexo-token", token);
  history.replaceState(null, "", location.pathname);
}
let state = null;
let online = false;
let actionPending = false;
let librarySignature = "";

async function request(path, options = {}) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 3500);
  try {
    const response = await fetch(path, {
      ...options,
      signal: controller.signal,
      headers: {Authorization: `Bearer ${token}`, ...options.headers},
      cache: "no-store",
    });
    if (!response.ok) {
      const error = await response.json();
      throw new Error(error.error || `Request failed: ${response.status}`);
    }
    return response;
  } finally {
    clearTimeout(timeout);
  }
}

function message(text, error = false) {
  $("message").textContent = text;
  $("message").classList.toggle("error", error);
}

async function action(name, args = {}) {
  // Stop remains available while any other request is in flight.
  actionPending = true;
  updateControls();
  try {
    await request("/api/action", {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify({action: name, ...args})});
    message(name === "stop" ? "Stop requested; waiting for device confirmation." : "Request accepted; waiting for device telemetry.");
    await pollOnce();
  } catch (error) {
    message(`${error.message}. ${name === "stop" ? "Stop is unconfirmed; check the computer and device." : "Check the connection to the Python computer."}`, true);
  } finally {
    actionPending = false;
    updateControls();
  }
}

function start(mode = $("mode").value) {
  const target = ["demo", "home"].includes(mode) ? 0 : Number($("target").value);
  if (!Number.isInteger(target) || target < -150 || target > 80 || (!["demo", "home"].includes(mode) && $("target").value.trim() === "")) {
    message("Enter a whole target angle from −150° to 80°.", true);
    return;
  }
  const setting = ["assistive", "resistive"].includes(mode) ? Number($("level").value) : mode === "calibrate" ? 0 : Number($("speed").value);
  action("start", {mode, setting, target});
}

$("connect").addEventListener("click", () => state?.connected
  ? action("disconnect") : action("connect", {source: $("source").value, identifier: $("identifier").value}));
$("start").addEventListener("click", () => start());
$("end").addEventListener("click", () => action("stop", {reason: "operator_ended"}));
$("stop").addEventListener("click", () => action("stop"));
$("demo").addEventListener("click", () => start("demo"));
$("home").addEventListener("click", () => start("home"));
$("calibrate").addEventListener("click", () => start("calibrate"));
$("mode").addEventListener("change", () => {
  $("level-label").textContent = "Resistance";
  updateControls();
});

function updateControls() {
  const connected = online && state?.connected;
  const busy = Boolean(state?.active || state?.pending);
  const ready = Boolean(online && state?.can_start && !actionPending);
  if (state?.connected || state?.connecting) $("source").value = state.source;
  $("connect").disabled = !online || actionPending || Boolean(state?.connecting);
  $("connect").textContent = state?.connecting ? "Connecting…" : connected ? "Disconnect" : "Connect";
  $("source").disabled = Boolean(connected || state?.connecting);
  $("identifier").disabled = $("source").disabled;
  for (const id of ["mode", "target", "speed"]) $(id).disabled = busy || actionPending;
  $("level").disabled = busy || actionPending || $("mode").value === "neutral";
  $("start").disabled = !ready || ($("mode").value !== "neutral" && !state?.calibrated);
  for (const id of ["demo", "home", "calibrate"]) $(id).disabled = !ready;
  $("end").disabled = !connected || !busy;
  $("stop").disabled = !connected;
}

async function download(trial) {
  try {
    const response = await request(`/api/trials/${encodeURIComponent(trial.id)}`);
    const blob = await response.blob();
    const url = URL.createObjectURL(blob);
    const link = document.createElement("a");
    link.href = url;
    link.download = trial.file;
    document.body.appendChild(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 30000);
  } catch (error) {
    message(`Export failed: ${error.message}`, true);
  }
}

function renderLibrary(trials) {
  const signature = JSON.stringify(trials);
  if (signature === librarySignature) return;
  librarySignature = signature;
  const container = $("trials");
  container.replaceChildren();
  if (!trials.length) {
    const empty = document.createElement("p");
    empty.className = "empty";
    empty.textContent = "Completed and interrupted trials will appear here.";
    container.appendChild(empty);
    return;
  }
  for (const trial of trials) {
    const row = document.createElement("div");
    row.className = "trial-row";
    const name = document.createElement("div");
    const title = document.createElement("p");
    title.textContent = `${trial.mode} · ${trial.source}`;
    const detail = document.createElement("small");
    detail.textContent = trial.id.replace(/^trial_/, "");
    name.append(title, detail);
    const samples = document.createElement("span");
    samples.className = "samples";
    samples.textContent = `${trial.samples} samples`;
    const result = document.createElement("span");
    result.className = `result ${trial.result === "target_reached" ? "" : "interrupted"}`;
    result.textContent = trial.result.replaceAll("_", " ");
    const button = document.createElement("button");
    button.textContent = "Export CSV ↓";
    button.addEventListener("click", () => download(trial));
    row.append(name, samples, result, button);
    container.appendChild(row);
  }
}

async function pollOnce() {
  const response = await request("/api/state");
  state = await response.json();
  online = true;
  const live = state.connected && state.fresh;
  $("badge").textContent = `${state.source === "simulation" ? "SIMULATOR" : state.source === "bluetooth" ? "BLUETOOTH" : "DEVICE"} · ${live ? "LIVE" : "OFFLINE"}`;
  $("badge").classList.toggle("live", live);
  $("motion").textContent = state.pending ? `Awaiting ${state.pending} confirmation` : state.active ? `${state.mode || "Trial"} · ${state.elapsed_s.toFixed(1)} s` : live ? "Ready · motor idle" : "Waiting for telemetry";
  $("angle").textContent = live ? `${state.angle.toFixed(1)}°` : "—";
  $("current").textContent = live ? `${state.current_a.toFixed(3)} A` : "—";
  $("effort").textContent = live ? `${state.effort_nm.toFixed(2)} N·m` : "—";
  $("calibration").textContent = state.calibrated ? "Calibrated" : "Not calibrated";
  message(state.message, Boolean(state.status & 8));
  updateControls();
  renderLibrary(state.trials);
  renderArm();
  renderChart();
}

async function poll() {
  try {
    await pollOnce();
  } catch (error) {
    online = false;
    $("badge").textContent = "COMPUTER OFFLINE";
    $("badge").classList.remove("live");
    $("motion").textContent = "Connection unavailable · last known pose";
    for (const id of ["angle", "current", "effort"]) $(id).textContent = "—";
    message(`${error.message}. Open the complete phone link and keep the Python app running.`, true);
    updateControls();
  }
  setTimeout(poll, 200);
}

// Real 3D geometry with camera projection and depth-sorted, shaded polygons.
// Encoder 0° is drawn as the CAD pose (arm straight).
let azimuth = 35, elevation = 18, zoom = 1;
const armCanvas = $("arm");
let pointer = null;
armCanvas.addEventListener("pointerdown", event => {
  pointer = [event.clientX, event.clientY];
  armCanvas.setPointerCapture(event.pointerId);
});
armCanvas.addEventListener("pointermove", event => {
  if (!pointer) return;
  azimuth += (event.clientX - pointer[0]) * .5;
  elevation = Math.max(-75, Math.min(75, elevation + (event.clientY - pointer[1]) * .5));
  pointer = [event.clientX, event.clientY];
  renderArm();
});
armCanvas.addEventListener("pointerup", () => { pointer = null; });
armCanvas.addEventListener("pointercancel", () => { pointer = null; });
armCanvas.addEventListener("wheel", event => {
  event.preventDefault();
  zoom = Math.max(.5, Math.min(2.5, zoom * (event.deltaY < 0 ? 1.1 : .9)));
  renderArm();
}, {passive: false});
$("reset").addEventListener("click", () => { azimuth = 35; elevation = 18; zoom = 1; renderArm(); });

function prepare(canvas) {
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
    canvas.width = Math.round(w * ratio);
    canvas.height = Math.round(h * ratio);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return [ctx, w, h];
}

const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
// CAD assembly from arm_model.json (made by CAD/step_to_arm_model.py); forearm parts rotate with the encoder.
let model = null;
fetch("/arm_model.json").then(r => r.json()).then(m => {
  model = m;
  model.floor = Math.min(...m.groups.flatMap(g => g.vertices.map(v => v[2])));
  renderArm();
});

function renderArm() {
  const [ctx, w, h] = prepare(armCanvas);
  if (!model) return;
  const az = azimuth*Math.PI/180, el = elevation*Math.PI/180;
  const toward = [Math.sin(az)*Math.cos(el), Math.cos(az)*Math.cos(el), Math.sin(el)];
  const [cx, cy, cz] = model.center;
  function project([x, y, z]) {
    x -= cx; y -= cy; z -= cz;
    const horizontal = x*Math.cos(az)-y*Math.sin(az);
    const away = x*Math.sin(az)+y*Math.cos(az);
    const vertical = z*Math.cos(el)-away*Math.sin(el);
    const depth = away*Math.cos(el)+z*Math.sin(el);
    const scale = Math.min(w, h)*.31*zoom*5/(5-depth);
    return [w/2+horizontal*scale, h/2-vertical*scale, depth];
  }
  function line(a, b, color, dash = []) {
    a = project(a); b = project(b);
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]);
    ctx.strokeStyle = color; ctx.setLineDash(dash); ctx.stroke(); ctx.setLineDash([]);
  }
  ctx.lineWidth = 1;
  for (let i = -4; i <= 4; ++i) {
    line([cx+i*.3, cy-1.2, model.floor], [cx+i*.3, cy+1.2, model.floor], "#20364d");
    line([cx-1.2, cy+i*.3, model.floor], [cx+1.2, cy+i*.3, model.floor], "#20364d");
  }
  const angle = (state?.angle || 0)*Math.PI/180, c = Math.cos(angle), s = Math.sin(angle);
  const faces = [];
  for (const group of model.groups) {
    const verts = group.moving ? group.vertices.map(([x, y, z]) => [x*c-z*s, y, x*s+z*c]) : group.vertices;
    for (const [i, j, k] of group.faces) {
      const a = verts[i], b = verts[j], d = verts[k];
      const n = cross(b.map((v, q) => v-a[q]), d.map((v, q) => v-a[q]));
      const light = Math.abs(n[0]*toward[0]+n[1]*toward[1]+n[2]*toward[2])/(Math.hypot(...n) || 1);
      const points = [a, b, d].map(project);
      faces.push({points, color: group.color, light, depth: (points[0][2]+points[1][2]+points[2][2])/3});
    }
  }
  faces.sort((a, b) => a.depth-b.depth);
  for (const face of faces) {
    const shade = .5+.6*face.light;
    const rgb = [1,3,5].map(i => Math.min(255, Math.round(parseInt(face.color.slice(i,i+2),16)*shade)));
    ctx.fillStyle = ctx.strokeStyle = `rgb(${rgb.join(",")})`;
    ctx.beginPath(); face.points.forEach((p,i) => i ? ctx.lineTo(p[0],p[1]) : ctx.moveTo(p[0],p[1])); ctx.closePath(); ctx.fill(); ctx.stroke();
  }
  if (state?.target !== null && state?.target !== undefined) {
    const target = state.target*Math.PI/180;
    ctx.lineWidth = 2;
    line([0,0,0], [Math.cos(target)*1.4,0,Math.sin(target)*1.4], "#f5bb69", [5,4]);
  }
}

function renderChart() {
  const [ctx,w,h] = prepare($("chart"));
  const history = state?.history || [];
  ctx.font = "10px Segoe UI, system-ui";
  ctx.fillStyle = "#91a6bc";
  if (history.length < 2) { ctx.fillText("Trial angle history appears here", 14, h/2); return; }
  const values = history.map(p => p[1]);
  const low = Math.min(...values)-5, high = Math.max(...values)+5;
  for (let i = 0; i < 4; ++i) {
    const y = 16+i*(h-40)/3;
    ctx.strokeStyle = "#24364b"; ctx.beginPath(); ctx.moveTo(36,y); ctx.lineTo(w-8,y); ctx.stroke();
    ctx.fillStyle = "#91a6bc"; ctx.fillText(`${Math.round(high-(high-low)*i/3)}°`,0,y+3);
  }
  const duration = Math.max(1, history.at(-1)[0]-history[0][0]);
  ctx.beginPath();
  history.forEach((p,i) => {
    const x = 36+(p[0]-history[0][0])/duration*(w-48);
    const y = h-24-(p[1]-low)/(high-low)*(h-40);
    if (i) ctx.lineTo(x,y); else ctx.moveTo(x,y);
  });
  ctx.strokeStyle = "#49c8b7"; ctx.lineWidth = 2; ctx.stroke();
  ctx.fillStyle = "#91a6bc"; ctx.fillText(`${history.at(-1)[0].toFixed(1)} s`, w-50, h-4);
}

new ResizeObserver(() => { renderArm(); renderChart(); }).observe($("arm"));
renderArm(); renderChart(); updateControls(); poll();
