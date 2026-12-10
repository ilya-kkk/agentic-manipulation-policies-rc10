import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import URDFLoader from "urdf-loader";

const HOME = new THREE.Vector3(1.25, -0.95, 0.78);
const TARGET = new THREE.Vector3(0.42, 0.0, 0.28);
const LABELS = {
  idle: "Idle", starting: "Starting", observing: "Observing", thinking: "Thinking",
  planning: "Planning", executing: "Executing", completed: "Runtime completed", failed: "Failed",
  cancelling: "Cancelling", cancelled: "Cancelled", stop_unconfirmed: "Stop unconfirmed",
  finishing: "Finishing", finished: "Finished", evaluating: "Evaluating",
};
const RUNNING = new Set(["starting", "observing", "thinking", "planning", "executing", "cancelling", "evaluating"]);
const EPISODE_LABELS = {
  ready: "Episode ready", running: "Episode running", cancelling: "Episode cancelling",
  cancelled: "Episode cancelled", stop_unconfirmed: "Episode stop unconfirmed",
  finished: "Episode finished", failed: "Episode failed", finishing: "Episode finishing",
  idle: "Episode idle",
};
const MODEL_NAMES = {
  "gemini-4-argon": "Gemini 4 Argon",
  "google/gemini-4-argon": "Gemini 4 Argon",
  "opus-5.5": "Claude Opus 5.5",
  "anthropic/claude-opus-5.5": "Claude Opus 5.5",
  "qwen3.8-flash": "Qwen 3.8 Flash",
  "qwen/qwen3.8-flash": "Qwen 3.8 Flash",
};

let episodeExpect = null;
let episodeExpectUntil = 0;

const view = document.querySelector("#view");
const phaseEl = document.querySelector("#phase");
const svcEl = document.querySelector("#svc");
const eventsEl = document.querySelector("#events");
const chatScroll = document.querySelector("#chat-scroll");
const chatEmpty = document.querySelector("#chat-empty");
const chatDot = document.querySelector("#chat-dot");
const chatTitle = document.querySelector("#chat-title");
const jumpBottomBtn = document.querySelector("#jump-bottom");
const runBtn = document.querySelector("#run");
const promptEl = document.querySelector("#prompt");

/* ==================== THREE.JS 3D STAGE ==================== */
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
renderer.setClearColor(0x0f131b);
view.prepend(renderer.domElement);

const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(42, 1, 0.02, 30);
camera.up.set(0, 0, 1);
camera.position.copy(HOME);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.copy(TARGET);
controls.enableDamping = true;
controls.update();

scene.add(new THREE.AmbientLight(0xffffff, 0.7));
const sun = new THREE.DirectionalLight(0xffffff, 1.15);
sun.position.set(2.2, -1.4, 3.2);
scene.add(sun);
const grid = new THREE.GridHelper(1.8, 18, 0x334155, 0x1e2634);
grid.rotation.x = Math.PI / 2;
scene.add(grid);

const worldGroup = new THREE.Group();
worldGroup.name = "world-file";
const planningGroup = new THREE.Group();
planningGroup.name = "planning-scene";
const pathGroup = new THREE.Group();
const cloudGroup = new THREE.Group();
const camGroup = new THREE.Group();
scene.add(worldGroup, planningGroup, pathGroup, cloudGroup, camGroup);

let robot = null;
let ghost = null;
let fps = 0;
let telemetry = null;
let task = null;
let source = null;
let mode = "live";
let cloudOn = false;
let frustaOn = false;
let sceneToken = "";
const attachedMeshes = [];

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  if (!w || !h) return;
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h, false);
}
new ResizeObserver(resize).observe(view);

let lastDraw = 0;
function draw(now) {
  const ratio = renderer.getPixelRatio();
  const canvas = renderer.domElement;
  if (Math.abs(canvas.width - view.clientWidth * ratio) > 2 || Math.abs(canvas.height - view.clientHeight * ratio) > 2) resize();
  controls.update();
  renderer.render(scene, camera);
  lastDraw = now;
}
function loop(now) {
  requestAnimationFrame(loop);
  loop.n = (loop.n || 0) + 1;
  if (!loop.t || now - loop.t > 500) {
    fps = loop.t ? (loop.n * 1000) / (now - loop.t) : 0;
    loop.n = 0;
    loop.t = now;
    document.querySelector("#fps").textContent = `3D ${fps ? fps.toFixed(0) : "N/A"} fps`;
  }
  draw(now);
}
requestAnimationFrame(loop);
setInterval(() => {
  const now = performance.now();
  if (now - lastDraw > 80) draw(now);
}, 50);

function paintGhost(root) {
  root.traverse((node) => {
    if (!node.isMesh || !node.material) return;
    const list = Array.isArray(node.material) ? node.material : [node.material];
    const painted = list.map((material) => {
      const copy = material.clone();
      copy.color.setHex(0x34d399);
      if (copy.emissive) {
        copy.emissive.setHex(0x10b981);
        copy.emissiveIntensity = 0.45;
      }
      copy.map = null;
      copy.vertexColors = false;
      copy.transparent = true;
      copy.opacity = 0.42;
      copy.depthWrite = false;
      copy.needsUpdate = true;
      return copy;
    });
    node.material = painted.length === 1 ? painted[0] : painted;
    node.renderOrder = 2;
  });
}

function loadRobot(url, ghostMode) {
  const loader = new URDFLoader();
  loader.packages = { rc10_description: "/packages/rc10_description" };
  if (ghostMode) {
    const baseLoad = loader.loadMeshCb.bind(loader);
    loader.loadMeshCb = (path, manager, done) => {
      baseLoad(path, manager, (obj, err) => {
        done(obj, err);
        if (obj) paintGhost(obj);
      });
    };
  }
  loader.load(url, (result) => {
    if (ghostMode) {
      paintGhost(result);
      ghost = result;
      ghost.visible = false;
      ghost.renderOrder = 2;
      scene.add(ghost);
    } else {
      robot = result;
      scene.add(robot);
      loadRobot(url, true);
    }
  }, undefined, (err) => {
    console.error(err);
  });
}
loadRobot("/api/robot/description", false);

function applyJoints(target, joints) {
  if (!target || !joints) return;
  for (const [name, value] of Object.entries(joints)) {
    if (target.joints && target.joints[name]) target.setJointValue(name, value);
  }
}

function solid(shape, color, opacity) {
  const d = shape.dimensions || [];
  let geo = null;
  let align = null;
  if (shape.type === 1 && d.length >= 3) geo = new THREE.BoxGeometry(d[0], d[1], d[2]);
  else if (shape.type === 2 && d.length >= 1) geo = new THREE.SphereGeometry(d[0], 18, 12);
  else if ((shape.type === 3 || shape.type === 4) && d.length >= 2) {
    geo = new THREE.CylinderGeometry(d[1], shape.type === 4 ? 0 : d[1], d[0], 18);
    align = new THREE.Quaternion().setFromEuler(new THREE.Euler(Math.PI / 2, 0, 0));
  }
  if (!geo) return null;
  const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({
    color, transparent: opacity < 1, opacity, roughness: 0.7,
  }));
  const p = shape.pose || [0, 0, 0, 0, 0, 0, 1];
  mesh.position.set(p[0], p[1], p[2]);
  mesh.quaternion.set(p[3], p[4], p[5], p[6] || 1);
  if (align) mesh.quaternion.multiply(align);
  return mesh;
}

function rebuildWorld(boxes) {
  worldGroup.clear();
  for (const box of boxes || []) {
    const mesh = new THREE.Mesh(
      new THREE.BoxGeometry(box.size[0], box.size[1], box.size[2]),
      new THREE.MeshStandardMaterial({ color: new THREE.Color(box.color[0], box.color[1], box.color[2]), roughness: 0.85 }),
    );
    mesh.name = box.name;
    const p = box.pose;
    mesh.position.set(p[0], p[1], p[2]);
    mesh.rotation.set(p[3], p[4], p[5], "XYZ");
    worldGroup.add(mesh);
  }
}

function rebuildPlanning(payload) {
  planningGroup.clear();
  for (const mesh of attachedMeshes) mesh.removeFromParent();
  attachedMeshes.length = 0;
  for (const obj of payload.objects || []) {
    for (const shape of obj.shapes || []) {
      const mesh = solid(shape, 0x38bdf8, 0.38);
      if (mesh) {
        mesh.name = obj.id;
        planningGroup.add(mesh);
      }
    }
  }
  if (!robot) return;
  for (const obj of payload.attached || []) {
    const link = robot.getObjectByName(obj.link);
    if (!link) continue;
    for (const shape of obj.shapes || []) {
      const mesh = solid(shape, 0x34d399, 0.8);
      if (!mesh) continue;
      link.add(mesh);
      attachedMeshes.push(mesh);
    }
  }
}

function showPath(traj) {
  pathGroup.clear();
  if (ghost) ghost.visible = false;
  if (!traj) return;
  if ((traj.tcp || []).length) {
    const pts = traj.tcp.map((p) => new THREE.Vector3(p[0], p[1], p[2]));
    const geo = new THREE.BufferGeometry().setFromPoints(pts);
    pathGroup.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0x34d399 })));
  }
  if (ghost && traj.goal_q && traj.names) {
    const joints = {};
    traj.names.forEach((name, i) => { joints[name] = traj.goal_q[i]; });
    applyJoints(ghost, joints);
    ghost.visible = true;
  }
}

function showCameras(poses) {
  camGroup.clear();
  if (!frustaOn || !poses) return;
  for (const pose of Object.values(poses)) {
    if (!pose) continue;
    const origin = new THREE.Vector3(pose[0], pose[1], pose[2]);
    const dir = new THREE.Vector3(0, 0, 1).applyQuaternion(new THREE.Quaternion(pose[3], pose[4], pose[5], pose[6])).normalize();
    camGroup.add(new THREE.ArrowHelper(dir, origin, 0.18, 0x38bdf8));
  }
}

async function refreshScene() {
  const res = await fetch("/api/scene");
  if (!res.ok) return;
  const payload = await res.json();
  const token = JSON.stringify({
    w: (payload.world_file || []).length,
    o: payload.objects, a: payload.attached, t: payload.trajectory && payload.trajectory.id,
  });
  if (!worldGroup.children.length) rebuildWorld(payload.world_file);
  if (token !== sceneToken) {
    sceneToken = token;
    rebuildPlanning(payload);
    showPath(payload.trajectory);
  } else if (payload.trajectory) showPath(payload.trajectory);
  showCameras(payload.cameras);
}

/* ==================== TELEMETRY & HEALTH ==================== */
function connectTelemetry() {
  const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws/telemetry`);
  ws.onmessage = (ev) => {
    telemetry = JSON.parse(ev.data);
    if (!telemetry.ok) {
      svcEl.textContent = "bridge offline";
      svcEl.className = "pill bad";
      return;
    }
    if (mode === "replay") return;
    applyJoints(robot, telemetry.joints);
    for (const [name, pose] of Object.entries(telemetry.world || {})) {
      const mesh = worldGroup.getObjectByName(name);
      if (!mesh || !pose || pose.length < 7) continue;
      mesh.position.set(pose[0], pose[1], pose[2]);
      mesh.quaternion.set(pose[3], pose[4], pose[5], pose[6] || 1);
    }
    const tcp = telemetry.tcp;
    document.querySelector("#tcp").textContent = tcp
      ? `TCP ${tcp.slice(0, 3).map((v) => v.toFixed(3)).join(" ")}`
      : "TCP N/A";
    for (const fig of document.querySelectorAll("#cams figure")) {
      const name = fig.dataset.cam;
      const info = (telemetry.cameras || {})[name] || {};
      fig.classList.toggle("hot", telemetry.highlight === name);
      const label = fig.querySelector("i");
      label.textContent = info.fresh ? `${info.fps.toFixed(1)} fps` : "no signal";
    }
    const bridgePhase = telemetry.activity === "executing" || telemetry.activity === "planning" ? telemetry.activity : null;
    if (bridgePhase && (!task || RUNNING.has(task.status))) setPhase(bridgePhase);
    if (telemetry.episode) noteEpisode(telemetry.episode);
  };
  ws.onclose = () => setTimeout(connectTelemetry, 1000);
}
connectTelemetry();

async function pollHealth() {
  try {
    const res = await fetch("/api/health");
    const body = await res.json();
    const bridgeOk = body.bridge && body.bridge.ok;
    const agentOk = body.agent && body.agent.ok;
    if (bridgeOk && agentOk) {
      svcEl.textContent = "online";
      svcEl.className = "pill ok";
    } else {
      const who = [bridgeOk ? "" : "bridge", agentOk ? "" : "agent"].filter(Boolean).join("+");
      svcEl.textContent = `${who} offline`;
      svcEl.className = "pill bad";
    }
  } catch {
    svcEl.textContent = "offline";
    svcEl.className = "pill bad";
  }
}

function setPhase(status) {
  phaseEl.textContent = LABELS[status] || status || "Idle";
  const active = RUNNING.has(status);
  phaseEl.className = "pill" + (active ? " run" : status === "failed" ? " bad" : "");
  runBtn.disabled = active;
  chatDot.classList.toggle("active", active && mode === "live");
}

function setEpisode(status) {
  const el = document.querySelector("#episode");
  const key = String(status || "").toLowerCase();
  el.dataset.state = key || "unknown";
  el.textContent = EPISODE_LABELS[key] || (key ? `Episode ${key}` : "Episode N/A");
  const bad = key === "failed" || key === "stop_unconfirmed";
  const run = key === "running" || key === "cancelling";
  el.className = "pill" + (bad ? " bad" : run ? " run" : "");
}

function noteEpisode(snapshot) {
  if (!snapshot || snapshot.status == null) return;
  const status = String(snapshot.status).toLowerCase();
  if (episodeExpect && performance.now() < episodeExpectUntil && status !== episodeExpect) return;
  episodeExpect = null;
  setEpisode(status);
}

function showEvaluation(result) {
  const value = result || "not_evaluated";
  const el = document.querySelector("#evaluation");
  el.dataset.result = value;
  el.textContent = value;
  const success = value === "pass" || value === "success";
  el.className = "pill eval" + (value === "not_evaluated" ? " pending" : success ? " ok" : "");
}

function fieldText(value) {
  if (value == null || value === "") return "absent";
  if (typeof value === "object") return JSON.stringify(value);
  return String(value);
}

function showTrial(info) {
  const trial = (info && info.trial) || {};
  const evaluation = trial.evaluation_result || (info && info.evaluation_result) || "not_evaluated";
  showEvaluation(evaluation);
  const box = document.querySelector("#trial");
  if (!box) return;
  box.replaceChildren();
  const fields = [
    ["trial", trial.trial_id || (info && info.id)],
    ["scene", trial.scene_id],
    ["seed", trial.seed],
    ["model", trial.model_configuration],
    ["runtime", trial.runtime_status || (info && info.status)],
    ["termination", trial.termination_reason],
    ["evaluation", evaluation],
    ["report", trial.agent_report],
    ["measurements", trial.measurements],
    ["failures", trial.failure_categories],
    ["artifacts", trial.artifact_refs],
  ];
  for (const [name, value] of fields) {
    const span = document.createElement("span");
    span.dataset.field = name;
    if (name === "evaluation") span.dataset.result = evaluation;
    const text = `${name} ${fieldText(name === "evaluation" ? evaluation : value)}`;
    span.textContent = text;
    span.title = text;
    box.appendChild(span);
  }
}

function showPerception(body) {
  const box = document.querySelector("#perception");
  const absent = !body || body.available !== true;
  box.dataset.state = absent ? "absent" : "present";
  document.querySelector("#perception-status").textContent = absent
    ? "Perception data is absent."
    : "Perception snapshot";
  document.querySelector("#perception-revision").textContent = body && body.revision != null ? String(body.revision) : "absent";
  document.querySelector("#perception-freshness").textContent = body && body.freshness != null ? String(body.freshness) : "absent";
  const list = document.querySelector("#perception-objects");
  const objects = absent ? [] : (body.objects || []);
  list.replaceChildren();
  if (!objects.length) {
    list.textContent = "none";
    return;
  }
  for (const obj of objects) {
    const row = document.createElement("div");
    const name = obj.label || obj.semantic_id || obj.id || "object";
    row.textContent = obj.id && obj.id !== name ? `${obj.id}: ${name}` : String(name);
    list.appendChild(row);
  }
}

async function refreshPerception() {
  if (mode !== "live") {
    showPerception(null);
    return;
  }
  try {
    const res = await fetch("/api/perception");
    showPerception(res.ok ? await res.json() : null);
  } catch {
    showPerception(null);
  }
}

function metric(id, text) {
  const el = document.querySelector(id);
  if (el) el.textContent = text;
}

function prettyModel(raw) {
  if (!raw) return "N/A";
  return MODEL_NAMES[raw] || String(raw).replace(/^[^/]+\//, "");
}

function fmtTokens(n) {
  if (!n) return "0";
  if (n >= 1_000_000) return `${(n / 1_000_000).toFixed(2)}M`;
  if (n >= 1_000) return `${(n / 1_000).toFixed(1)}k`;
  return String(n);
}

function showTask(next) {
  task = next;
  if (!next) {
    setPhase("idle");
    showEvaluation("not_evaluated");
    metric("#model", "model N/A");
    metric("#elapsed", "time N/A");
    metric("#llm", "llm N/A");
    metric("#tools", "tools N/A");
    metric("#tokens", "tokens N/A");
    metric("#cost", "cost N/A");
    metric("#motions", "moves N/A");
    return;
  }
  if (!(telemetry && (telemetry.activity === "executing" || telemetry.activity === "planning") && RUNNING.has(next.status))) {
    setPhase(next.status);
  }
  const effort = next.configuration?.reasoning_level;
  metric("#model", `${prettyModel(next.model)}${effort ? ` · ${effort}` : ""}`);
  metric("#elapsed", `time ${next.elapsed_s != null ? next.elapsed_s.toFixed(1) + "s" : "N/A"}`);
  metric("#llm", `turns ${next.llm_requests != null ? next.llm_requests : "N/A"}`);
  metric("#tools", `tools ${next.tool_calls != null ? next.tool_calls : "N/A"}`);
  const tokens = (next.input_tokens || next.output_tokens)
    ? `${fmtTokens(next.input_tokens)}/${fmtTokens(next.output_tokens)}`
    : "N/A";
  metric("#tokens", `tok ${tokens}`);
  metric("#cost", next.cost_usd == null ? "cost N/A" : `$${Number(next.cost_usd).toFixed(4)}`);
  metric("#motions", `moves ${next.motions != null ? next.motions : "N/A"}`);
  showEvaluation(next.evaluation_result);
}

/* ==================== TIME FORMATTERS ==================== */
function clock(seconds) {
  const safe = Math.max(0, Number(seconds) || 0);
  const mins = Math.floor(safe / 60);
  const secs = Math.floor(safe % 60);
  return `${mins}:${String(secs).padStart(2, "0")}`;
}

function padClock(seconds) {
  const safe = Math.max(0, Number(seconds) || 0);
  const mins = Math.floor(safe / 60);
  const secs = Math.floor(safe % 60);
  return `${String(mins).padStart(2, "0")}:${String(secs).padStart(2, "0")}`;
}

/* ==================== LIGHTBOX ==================== */
const lightbox = document.querySelector("#lightbox");
const lightboxImg = document.querySelector("#lightbox-img");
const lightboxCap = document.querySelector("#lightbox-caption");

function openLightbox(src, caption) {
  lightboxImg.src = src;
  lightboxCap.textContent = caption || "Frame sent to LLM";
  lightbox.hidden = false;
}
function closeLightbox() {
  lightbox.hidden = true;
  lightboxImg.removeAttribute("src");
}
document.querySelector("#lightbox-close").onclick = closeLightbox;
lightbox.addEventListener("click", (ev) => {
  if (ev.target === lightbox) closeLightbox();
});
window.addEventListener("keydown", (ev) => {
  if (ev.key === "Escape" && !lightbox.hidden) closeLightbox();
});

/* ==================== HARNESS CHAT STREAM ENGINE ==================== */
const MOTION_CODE_RE = /\bep\.(move_to|execute|home|gripper|preview|plan|stop)\b/;
const MOTION_EXEC_RE = /\bep\.(move_to|execute|home|gripper)\b/;
const PERCEIVE_CODE_RE = /\b(ep\.(observe|rgb|depth|objects|cloud|annotate|views)|show\s*\()\b/;

const streamState = {
  isLive: true,
  baseTime: null,
  sessionId: null,
  seenIds: new Set(),
  userShown: false,
  thinkingByTurn: new Map(),
  pendingTool: null,
  activeTurnCards: [],
};

function resetStream({ isLive, baseTime = null, sessionId = null, prompt = "" }) {
  streamState.isLive = isLive;
  streamState.baseTime = baseTime;
  streamState.sessionId = sessionId;
  streamState.seenIds.clear();
  streamState.userShown = false;
  streamState.thinkingByTurn.clear();
  streamState.pendingTool = null;
  streamState.activeTurnCards = [];
  eventsEl.replaceChildren();
  jumpBottomBtn.hidden = true;
  chatEmpty.hidden = Boolean(prompt);
  if (prompt) renderUserPrompt(prompt, 0);
}

function eventRelSeconds(ev) {
  if (ev.rel != null && Number.isFinite(Number(ev.rel))) return Math.max(0, Number(ev.rel));
  if (ev.t != null && Number.isFinite(Number(ev.t))) {
    if (streamState.baseTime == null) streamState.baseTime = Number(ev.t);
    return Math.max(0, Number(ev.t) - streamState.baseTime);
  }
  return 0;
}

function imageUrlFor(relPath) {
  if (!relPath) return "";
  if (streamState.isLive && task) {
    return `/api/tasks/${encodeURIComponent(task.id)}/file?path=${encodeURIComponent(relPath)}`;
  }
  if (!streamState.isLive && streamState.sessionId) {
    return `/api/history/${encodeURIComponent(streamState.sessionId)}/image?path=${encodeURIComponent(relPath)}`;
  }
  return "";
}

function isNearBottom() {
  return chatScroll.scrollHeight - chatScroll.scrollTop - chatScroll.clientHeight < 90;
}

function scrollChatToBottom(force = false) {
  if (force || (streamState.isLive && isNearBottom())) {
    chatScroll.scrollTop = chatScroll.scrollHeight;
    jumpBottomBtn.hidden = true;
  } else if (streamState.isLive && eventsEl.children.length > 0) {
    jumpBottomBtn.hidden = false;
  }
}

/* Auto-collapse previous live auto-opened blocks once a newer turn pushes them upward */
function retirePreviousAutoCards(keepSet = new Set()) {
  if (!streamState.isLive) return;
  const remaining = [];
  for (const card of streamState.activeTurnCards) {
    if (keepSet.has(card)) {
      remaining.push(card);
      continue;
    }
    if (card.dataset.autoOpen === "1" && !card.dataset.manual) {
      card.classList.remove("open");
      delete card.dataset.autoOpen;
    }
  }
  streamState.activeTurnCards = remaining;
}

/* Also collapse auto-opened live cards that scroll completely above the viewport top, compensating scrollTop */
chatScroll.addEventListener("scroll", () => {
  jumpBottomBtn.hidden = !streamState.isLive || isNearBottom() || !eventsEl.children.length;
  if (!streamState.isLive) return;
  const topEdge = chatScroll.getBoundingClientRect().top;
  for (const card of chatScroll.querySelectorAll(".chat-card.open[data-auto-open='1']")) {
    if (card.dataset.manual) continue;
    const rect = card.getBoundingClientRect();
    if (rect.bottom < topEdge - 12) {
      const prevH = card.offsetHeight;
      card.classList.remove("open");
      delete card.dataset.autoOpen;
      const delta = prevH - card.offsetHeight;
      if (delta > 0) chatScroll.scrollTop = Math.max(0, chatScroll.scrollTop - delta);
    }
  }
});

jumpBottomBtn.onclick = () => {
  chatScroll.scrollTop = chatScroll.scrollHeight;
  jumpBottomBtn.hidden = true;
};

document.querySelector("#toggle-blocks").onclick = (ev) => {
  const cards = [...eventsEl.querySelectorAll(".chat-card.collapsible")];
  if (!cards.length) return;
  const anyOpen = cards.some((c) => c.classList.contains("open"));
  for (const card of cards) {
    card.classList.toggle("open", !anyOpen);
    card.dataset.manual = "1";
    delete card.dataset.autoOpen;
  }
  ev.currentTarget.textContent = anyOpen ? "Развернуть всё" : "Свернуть всё";
};

function createChatRow(relSec) {
  chatEmpty.hidden = true;
  const row = document.createElement("div");
  row.className = "chat-row";
  row.dataset.rel = relSec == null ? "" : String(relSec);
  const ts = document.createElement("time");
  ts.className = "chat-ts";
  ts.textContent = padClock(relSec || 0);
  ts.title = `Время от старта: ${padClock(relSec || 0)}`;
  ts.addEventListener("click", () => {
    if (mode === "replay" && relSec != null) seek(relSec);
  });
  row.appendChild(ts);
  eventsEl.appendChild(row);
  return row;
}

function makeCollapsibleCard({ kind, badgeText, title, meta = "", open = false, autoOpen = false, relSec = 0 }) {
  const row = createChatRow(relSec);
  const card = document.createElement("div");
  card.className = `chat-card collapsible kind-${kind}${open ? " open" : ""}`;
  if (autoOpen && open) {
    card.dataset.autoOpen = "1";
    streamState.activeTurnCards.push(card);
  }
  const head = document.createElement("button");
  head.type = "button";
  head.className = "card-head";

  const pill = document.createElement("span");
  pill.className = "kind-pill";
  pill.textContent = badgeText;

  const titleEl = document.createElement("span");
  titleEl.className = "card-title";
  titleEl.textContent = title;

  const metaEl = document.createElement("span");
  metaEl.className = "card-meta";
  metaEl.textContent = meta;

  const chev = document.createElement("span");
  chev.className = "card-chev";
  chev.textContent = "▾";

  head.append(pill, titleEl, metaEl, chev);
  const body = document.createElement("div");
  body.className = "card-body";

  head.addEventListener("click", () => {
    card.classList.toggle("open");
    card.dataset.manual = "1";
    delete card.dataset.autoOpen;
    if (mode === "replay" && relSec != null) seek(relSec);
  });

  card.append(head, body);
  row.appendChild(card);
  return { row, card, head, pill, titleEl, metaEl, body };
}

function renderUserPrompt(text, relSec = 0) {
  if (!text || streamState.userShown) return;
  streamState.userShown = true;
  const row = createChatRow(relSec);
  const card = document.createElement("div");
  card.className = "chat-card kind-user";
  const label = document.createElement("div");
  label.className = "user-label";
  label.textContent = "Промпт";
  const content = document.createElement("div");
  content.className = "user-text";
  content.textContent = text;
  card.append(label, content);
  row.appendChild(card);
}

function renderReplyText(text, relSec) {
  const row = createChatRow(relSec);
  const card = document.createElement("div");
  card.className = "chat-card kind-reply";
  card.textContent = text;
  card.addEventListener("click", () => {
    if (mode === "replay" && relSec != null) seek(relSec);
  });
  row.appendChild(card);
}

function renderReportCard(report, relSec) {
  const row = createChatRow(relSec);
  const card = document.createElement("div");
  card.className = "chat-card kind-report";
  const title = document.createElement("div");
  title.className = "report-title";
  let outcome = "";
  let bodyText = "";
  if (report && typeof report === "object") {
    outcome = report.outcome_belief ? ` · ${report.outcome_belief}` : "";
    const parts = [];
    for (const [k, v] of Object.entries(report)) {
      if (v == null || v === "" || k === "outcome_belief") continue;
      parts.push(`${k}: ${typeof v === "string" ? v : JSON.stringify(v)}`);
    }
    bodyText = parts.join("\n\n") || JSON.stringify(report, null, 2);
  } else {
    bodyText = String(report || "Agent submitted final report.");
  }
  title.textContent = `Итоговый отчёт модели${outcome}`;
  const body = document.createElement("div");
  body.className = "report-body";
  body.textContent = bodyText;
  card.append(title, body);
  row.appendChild(card);
}

function renderErrorCard(summary, detailText, relSec) {
  const row = createChatRow(relSec);
  const card = document.createElement("div");
  card.className = "chat-card kind-error";
  const strong = document.createElement("strong");
  strong.textContent = summary;
  card.appendChild(strong);
  if (detailText) {
    const pre = document.createElement("div");
    pre.style.marginTop = "4px";
    pre.style.fontSize = "11.5px";
    pre.style.opacity = "0.9";
    pre.style.whiteSpace = "pre-wrap";
    pre.textContent = detailText;
    card.appendChild(pre);
  }
  row.appendChild(card);
}

function summarizeCode(code, fallback) {
  if (!code) return fallback;
  const lines = code.split("\n").map((l) => l.trim()).filter((l) => l && !l.startsWith("#"));
  const keyLine = lines.find((l) => MOTION_CODE_RE.test(l) || PERCEIVE_CODE_RE.test(l)) || lines[0] || fallback;
  return keyLine.length > 72 ? keyLine.slice(0, 69) + "…" : keyLine;
}

function classifyTool(name, code, shownList, subEvents) {
  const hasShown = shownList && shownList.length > 0;
  const hasMotionExec = MOTION_EXEC_RE.test(code || "") || subEvents.some((s) => s.kind === "execute");
  const hasMotionPlan = MOTION_CODE_RE.test(code || "") || subEvents.some((s) => s.kind === "plan" || s.kind === "execute");
  const hasPerceive = name === "look" || PERCEIVE_CODE_RE.test(code || "") || hasShown || subEvents.some((s) => s.kind === "perceive");

  if (hasMotionPlan) {
    return {
      kind: "motion",
      badge: hasMotionExec ? "Motion" : "Motion · Plan",
      alsoPerceptionImages: hasShown,
    };
  }
  if (hasPerceive) {
    return {
      kind: "perception",
      badge: "Perception",
      alsoPerceptionImages: false,
    };
  }
  return {
    kind: "code",
    badge: "Sandbox",
    alsoPerceptionImages: false,
  };
}

function populateShotsGallery(container, shownList) {
  if (!shownList || !shownList.length) return;
  let gallery = container.querySelector(".llm-shots");
  if (!gallery) {
    gallery = document.createElement("div");
    gallery.className = "llm-shots";
    container.prepend(gallery);
  }
  gallery.replaceChildren();
  for (const item of shownList) {
    const path = typeof item === "string" ? item : item.path;
    const url = imageUrlFor(path);
    if (!url) continue;
    const caption = (typeof item === "object" && item.caption) || path.split("/").pop();
    const dims = (typeof item === "object" && item.w && item.h) ? `${item.w}×${item.h}` : "LLM input";
    const wrap = document.createElement("div");
    wrap.className = "shot-card";
    const img = document.createElement("img");
    img.loading = "lazy";
    img.src = url;
    img.alt = caption;
    const cap = document.createElement("div");
    cap.className = "shot-caption";
    const capText = document.createElement("span");
    capText.textContent = caption;
    const capDim = document.createElement("i");
    capDim.textContent = dims;
    cap.append(capText, capDim);
    wrap.append(img, cap);
    wrap.addEventListener("click", (ev) => {
      ev.stopPropagation();
      openLightbox(url, `${caption} (${dims})`);
    });
    gallery.appendChild(wrap);
  }
}

function updateToolCardUI(toolEntry) {
  const { ui, name, code, shown, stdout, stderr, error, isError, durationS, subEvents } = toolEntry;
  const cls = classifyTool(name, code, shown, subEvents);

  ui.card.classList.remove("kind-motion", "kind-perception", "kind-code");
  ui.card.classList.add(`kind-${cls.kind}`);
  ui.card.classList.toggle("has-error", Boolean(isError));
  ui.pill.textContent = cls.badge;

  let title = summarizeCode(code, toolEntry.summaryFallback || name || "python");
  const execStep = subEvents.find((s) => s.kind === "execute");
  if (execStep && execStep.text) {
    title = execStep.text;
  } else if (cls.kind === "perception" && shown.length) {
    const firstCap = shown[0].caption || shown[0].path.split("/").pop();
    title = shown.length > 1 ? `${firstCap} (+${shown.length - 1} кадра в LLM)` : `Кадр в LLM: ${firstCap}`;
  }
  ui.titleEl.textContent = title;

  const metaParts = [];
  if (shown.length && cls.kind === "perception") metaParts.push(`${shown.length} img`);
  if (durationS != null) metaParts.push(`${Number(durationS).toFixed(2)}s`);
  if (isError) metaParts.push("ошибка");
  ui.metaEl.textContent = metaParts.join(" · ");

  ui.body.replaceChildren();

  /* 1. If pure Perception card, put LLM images right at the top! */
  if (cls.kind === "perception" && shown.length) {
    populateShotsGallery(ui.body, shown);
  }

  /* 2. Sub-step pills (e.g. executed trajectory / MoveIt preview feedback) */
  if (subEvents.length) {
    const stepsBox = document.createElement("div");
    stepsBox.className = "sub-steps";
    const seenTexts = new Set();
    for (const step of subEvents) {
      if (seenTexts.has(step.text)) continue;
      seenTexts.add(step.text);
      if (seenTexts.size > 8) break;
      const chip = document.createElement("span");
      chip.className = `sub-step${step.kind === "plan" ? " plan" : ""}${step.kind === "perceive" ? " perceive" : ""}${step.bad ? " bad" : ""}`;
      chip.textContent = step.text;
      stepsBox.appendChild(chip);
    }
    ui.body.appendChild(stepsBox);
  }

  /* 3. Executed Sandbox Python Code */
  if (code) {
    const codeBox = document.createElement("div");
    codeBox.className = "code-block";
    const lbl = document.createElement("div");
    lbl.className = "block-label";
    lbl.innerHTML = `<span>Sandbox Python</span><span>${name || "python"}</span>`;
    const pre = document.createElement("pre");
    pre.textContent = code;
    codeBox.append(lbl, pre);
    ui.body.appendChild(codeBox);
  }

  /* 4. Execution Result (stdout / stderr / error) */
  const outParts = [];
  if (stdout) outParts.push(stdout.trimEnd());
  if (stderr) outParts.push(`[stderr]\n${stderr.trimEnd()}`);
  if (error) outParts.push(`[error]\n${typeof error === "string" ? error : JSON.stringify(error)}`);
  if (outParts.length) {
    const outBox = document.createElement("div");
    outBox.className = `out-block${isError ? " is-err" : ""}`;
    const lbl = document.createElement("div");
    lbl.className = "block-label";
    lbl.innerHTML = `<span>Результат выполнения</span><span>${isError ? "failed" : "ok"}</span>`;
    const pre = document.createElement("pre");
    pre.textContent = outParts.join("\n\n");
    outBox.append(lbl, pre);
    ui.body.appendChild(outBox);
  } else if (!code && !shown.length && !subEvents.length) {
    const emptyNote = document.createElement("div");
    emptyNote.style.fontSize = "11.5px";
    emptyNote.style.color = "var(--dim)";
    emptyNote.textContent = toolEntry.summaryFallback || "Выполнено без текстового вывода.";
    ui.body.appendChild(emptyNote);
  }

  /* 5. If a Motion script ALSO sent camera frames to the LLM, render a separate Perception Frame card right below! */
  if (cls.alsoPerceptionImages && shown.length && !toolEntry.separatePerceptionRendered) {
    toolEntry.separatePerceptionRendered = true;
    const firstCap = shown[0].caption || shown[0].path.split("/").pop();
    const pTitle = shown.length > 1 ? `${firstCap} (+${shown.length - 1} кадра в LLM)` : `Кадр в LLM: ${firstCap}`;
    const pUi = makeCollapsibleCard({
      kind: "perception",
      badgeText: "Perception",
      title: pTitle,
      meta: `${shown.length} img`,
      open: streamState.isLive,
      autoOpen: streamState.isLive,
      relSec: toolEntry.relSec,
    });
    populateShotsGallery(pUi.body, shown);
  }
}

function ingestEvent(ev) {
  const key = ev.id != null ? String(ev.id) : `${ev.t}-${ev.type}-${ev.summary}`;
  if (streamState.seenIds.has(key)) return;
  streamState.seenIds.add(key);

  const type = ev.type || "";
  const detail = ev.detail || {};
  const rel = eventRelSeconds(ev);
  const keepScroll = isNearBottom();

  /* User prompt fallback from agent.run.begin */
  if (type === "agent.run.begin") {
    if (!streamState.userShown && detail.instruction) {
      renderUserPrompt(detail.instruction, 0);
    }
    return;
  }

  /* Live Thinking Start */
  if (type === "agent.llm.request") {
    retirePreviousAutoCards();
    const turn = detail.turn;
    if (turn != null && !streamState.thinkingByTurn.has(turn)) {
      const entry = {
        turn,
        startRel: rel,
        startStamp: ev.t,
        thinkingText: "",
        ui: null,
      };
      if (streamState.isLive) {
        entry.ui = makeCollapsibleCard({
          kind: "thinking",
          badgeText: "Thinking",
          title: `Turn ${turn} · модель думает…`,
          meta: "",
          open: false,
          autoOpen: false,
          relSec: rel,
        });
      }
      streamState.thinkingByTurn.set(turn, entry);
    }
    scrollChatToBottom(keepScroll);
    return;
  }

  /* LLM Response: Thinking + Direct Text to User */
  if (type === "agent.llm.response") {
    const turn = detail.turn;
    const thinking = (detail.thinking || "").trim();
    const text = (detail.text || "").trim();
    let entry = turn != null ? streamState.thinkingByTurn.get(turn) : null;
    const dur = (entry && entry.startStamp && ev.t) ? Math.max(0, ev.t - entry.startStamp) : null;

    if (thinking) {
      if (!entry) {
        entry = { turn, startRel: rel, thinkingText: thinking, ui: null };
        if (turn != null) streamState.thinkingByTurn.set(turn, entry);
      }
      entry.thinkingText = thinking;
      const previewLine = thinking.split("\n").find((l) => l.trim()) || `Рассуждение · Turn ${turn || ""}`;
      const cleanPreview = previewLine.replace(/^\*\*|\*\*$/g, "").trim();
      if (!entry.ui) {
        entry.ui = makeCollapsibleCard({
          kind: "thinking",
          badgeText: "Thinking",
          title: cleanPreview,
          meta: dur != null ? `${dur.toFixed(1)}s` : (turn ? `turn ${turn}` : ""),
          open: false,
          autoOpen: false,
          relSec: entry.startRel ?? rel,
        });
      } else {
        entry.ui.titleEl.textContent = cleanPreview;
        if (dur != null) entry.ui.metaEl.textContent = `${dur.toFixed(1)}s`;
      }
      const prose = document.createElement("div");
      prose.className = "thinking-prose";
      prose.textContent = thinking;
      entry.ui.body.replaceChildren(prose);
    } else if (entry && entry.ui && !entry.thinkingText) {
      /* Remove temporary live spinner if model emitted no thinking text */
      entry.ui.row.remove();
      entry.ui = null;
    }

    if (text) {
      renderReplyText(text, rel);
    }
    scrollChatToBottom(keepScroll);
    return;
  }

  /* Attach token stats to Thinking pill if available */
  if (type === "agent.llm.usage") {
    const turn = detail.turn;
    const entry = turn != null ? streamState.thinkingByTurn.get(turn) : null;
    if (entry && entry.ui) {
      const parts = [];
      if (detail.latency_s != null) parts.push(`${Number(detail.latency_s).toFixed(1)}s`);
      if (detail.thinking_tokens) parts.push(`${detail.thinking_tokens} tok`);
      if (parts.length) entry.ui.metaEl.textContent = parts.join(" · ");
    }
    return;
  }

  /* Tool Call Begins */
  if (type === "agent.tool.call") {
    const name = detail.name || "";
    if (name === "submit_report") return;
    retirePreviousAutoCards();
    if (name === "finish_episode") {
      const ui = makeCollapsibleCard({
        kind: "motion",
        badgeText: "Finish",
        title: "Завершение эпизода (finish_episode)",
        meta: "",
        open: false,
        autoOpen: false,
        relSec: rel,
      });
      const note = document.createElement("div");
      note.style.fontSize = "12px";
      note.style.color = "var(--text-soft)";
      note.textContent = "Модель завершила выполнение действий и переходит к финальному отчёту.";
      ui.body.appendChild(note);
      streamState.pendingTool = null;
      scrollChatToBottom(keepScroll);
      return;
    }

    const code = detail.code || "";
    const initCls = classifyTool(name, code, [], []);
    const ui = makeCollapsibleCard({
      kind: initCls.kind,
      badgeText: initCls.badge,
      title: summarizeCode(code, ev.summary || `tool ${name}`),
      meta: streamState.isLive ? "выполняется…" : "",
      open: streamState.isLive,
      autoOpen: streamState.isLive,
      relSec: rel,
    });
    const toolEntry = {
      callId: detail.call_id || null,
      turn: detail.turn,
      name,
      code,
      shown: [],
      stdout: "",
      stderr: "",
      error: null,
      isError: false,
      durationS: null,
      subEvents: [],
      relSec: rel,
      summaryFallback: ev.summary,
      ui,
      separatePerceptionRendered: false,
    };
    streamState.pendingTool = toolEntry;
    updateToolCardUI(toolEntry);
    scrollChatToBottom(keepScroll);
    return;
  }

  /* Sub-events inside an active tool execution (MoveIt plan, motion execute, perception) */
  if (type === "harness.amp1_basic.execute" || type === "harness.amp1_basic.plan" ||
      type === "harness.amp1_basic.perceive" || type === "harness.amp1_basic.look") {
    if (streamState.pendingTool) {
      if (type === "harness.amp1_basic.execute") {
        streamState.pendingTool.subEvents.push({
          kind: "execute",
          bad: detail.ok === false,
          text: `${detail.call || "move"}: ${detail.message || (detail.ok ? "ok" : "failed")}`,
        });
      } else if (type === "harness.amp1_basic.plan") {
        streamState.pendingTool.subEvents.push({
          kind: "plan",
          bad: detail.ok === false,
          text: `plan ${detail.call || "preview"}: ${detail.ok ? "ok" : (detail.message || "rejected")}`,
        });
      } else if (type === "harness.amp1_basic.perceive" || type === "harness.amp1_basic.look") {
        const cam = detail.args && detail.args.cam ? ` (${detail.args.cam})` : "";
        const objs = Array.isArray(detail.objects) ? ` · ${detail.objects.length} obj` : "";
        streamState.pendingTool.subEvents.push({
          kind: "perceive",
          bad: false,
          text: `${detail.call || type.rsplit?.(".", 1)?.[1] || "observe"}${cam}${objs}`,
        });
      }
      updateToolCardUI(streamState.pendingTool);
      scrollChatToBottom(keepScroll);
    }
    return;
  }

  /* Tool Result Completes */
  if (type === "agent.tool.result") {
    const name = detail.name || "";
    if (name === "submit_report" || name === "finish_episode") return;

    const shownList = Array.isArray(detail.shown) && detail.shown.length
      ? detail.shown
      : (Array.isArray(detail.images) ? detail.images.map((p) => ({ path: p })) : []);

    let target = streamState.pendingTool;
    if (target && detail.call_id && target.callId && detail.call_id !== target.callId) {
      target = null;
    }

    if (!target) {
      /* Standalone tool result (e.g. minimal session trace without separate tool.call) */
      const cls = classifyTool(name, "", shownList, []);
      const ui = makeCollapsibleCard({
        kind: cls.kind,
        badgeText: cls.badge,
        title: ev.summary || `tool result ${name}`,
        meta: "",
        open: streamState.isLive,
        autoOpen: streamState.isLive,
        relSec: rel,
      });
      target = {
        callId: detail.call_id || null,
        turn: detail.turn,
        name,
        code: "",
        shown: [],
        stdout: "",
        stderr: "",
        error: null,
        isError: false,
        durationS: null,
        subEvents: [],
        relSec: rel,
        summaryFallback: ev.summary || `tool result ${name}`,
        ui,
        separatePerceptionRendered: false,
      };
    }

    target.shown = shownList;
    target.stdout = detail.stdout || target.stdout;
    target.stderr = detail.stderr || target.stderr;
    target.error = detail.error || target.error;
    target.isError = Boolean(detail.is_error || ev.status === "error" || detail.error);
    target.durationS = detail.duration_s ?? target.durationS;
    updateToolCardUI(target);
    streamState.pendingTool = null;
    scrollChatToBottom(keepScroll);
    return;
  }

  /* Final Agent Report */
  if (type === "agent.report") {
    retirePreviousAutoCards();
    renderReportCard(detail.report, rel);
    scrollChatToBottom(keepScroll);
    return;
  }

  /* Explicit Errors, Limits & Retries */
  if (type === "agent.limit") {
    renderErrorCard("Достигнут лимит выполнения", detail.limit || JSON.stringify(detail), rel);
    scrollChatToBottom(keepScroll);
    return;
  }
  if (type === "agent.llm.error" || type === "agent.llm.retry" || type === "benchmark.error" ||
      type === "error" || (type === "supervisor.log" && ev.status === "error")) {
    const errDetail = detail.error || detail.traceback || detail.message || "";
    renderErrorCard(ev.summary || "Ошибка выполнения", errDetail, rel);
    scrollChatToBottom(keepScroll);
  }
}

/* ==================== LIVE EVENTS & RESTORE ==================== */
function connectEvents(id) {
  if (source) source.close();
  source = new EventSource(`/api/tasks/${id}/events/stream`);
  source.onmessage = (msg) => ingestEvent(JSON.parse(msg.data));
  source.addEventListener("task", (msg) => showTask(JSON.parse(msg.data)));
  source.onerror = () => {
    if (task && !RUNNING.has(task.status)) source.close();
  };
}

async function restore(restorePrompt = true) {
  const res = await fetch("/api/tasks/active");
  if (!res.ok) return;
  const body = await res.json();
  if (!body.task) {
    showTask(null);
    return;
  }
  showTask(body.task);
  resetStream({
    isLive: true,
    baseTime: body.task.started || null,
    sessionId: body.task.id,
    prompt: body.task.instruction || "",
  });
  if (restorePrompt) {
    await optionsReady;
    const config = body.task.configuration;
    if (config?.run_mode === "benchmark" && !modePick.options[1].disabled) {
      modePick.value = config.experiment === runOptions.comparable?.id && config.experiment ? "comparable" : "benchmark";
      seedPick.value = String(config.benchmark.seed);
      updateRunMode();
    } else {
      modePick.value = "free_prompt";
      freeDraft = body.task.instruction || "";
      updateRunMode();
    }
    if (runOptions?.models?.[config?.model_choice]) {
      modelPick.value = config.model_choice;
      updateEfforts();
      effortPick.value = config.reasoning_level;
    }
    showLimits(config);
  }
  connectEvents(body.task.id);
}

/* ==================== 3D VIEW CONTROLS & CAMERAS ==================== */
document.querySelector("#reset").onclick = () => {
  camera.position.copy(HOME);
  controls.target.copy(TARGET);
  controls.update();
};
document.querySelector("#full").onclick = () => {
  if (document.fullscreenElement) document.exitFullscreen();
  else view.requestFullscreen();
};
document.querySelector("#cloud").onclick = async (ev) => {
  cloudOn = !cloudOn;
  ev.currentTarget.classList.toggle("on", cloudOn);
  cloudGroup.visible = cloudOn;
  if (cloudOn) refreshCloud();
};
document.querySelector("#frusta").onclick = (ev) => {
  frustaOn = !frustaOn;
  ev.currentTarget.classList.toggle("on", frustaOn);
  sceneToken = "";
};

async function refreshCloud() {
  if (!cloudOn) return;
  const res = await fetch("/api/cloud");
  if (!res.ok) return;
  const body = await res.json();
  cloudGroup.clear();
  const xyz = new Float32Array(body.xyz || []);
  const rgb = new Float32Array((body.rgb || []).map((v) => v / 255));
  if (!xyz.length) return;
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(xyz, 3));
  geo.setAttribute("color", new THREE.BufferAttribute(rgb, 3));
  cloudGroup.add(new THREE.Points(geo, new THREE.PointsMaterial({ size: 0.008, vertexColors: true })));
}

const liveCameras = {};
for (const fig of document.querySelectorAll("#cams figure")) {
  const img = fig.querySelector("img");
  const name = fig.dataset.cam;
  let kind = "rgb";
  const arm = () => {
    fig.classList.remove("missing");
    img.src = `/api/cameras/${name}/stream?kind=${kind}&t=${Date.now()}`;
  };
  liveCameras[name] = { arm };
  img.addEventListener("error", () => {
    if (mode === "replay") {
      fig.classList.add("missing");
      return;
    }
    setTimeout(arm, 1000);
  });
  fig.querySelector("[data-depth]").onclick = (ev) => {
    ev.stopPropagation();
    if (mode === "replay") return;
    kind = kind === "rgb" ? "depth" : "rgb";
    ev.currentTarget.textContent = kind === "depth" ? "RGB" : "Depth";
    arm();
  };
  fig.addEventListener("click", () => fig.classList.toggle("big"));
  arm();
}

/* ==================== COMPOSER: MODEL, REASONING & PROMPT ==================== */
const modelPick = document.querySelector("#model-pick");
const effortPick = document.querySelector("#reasoning-pick");
const modePick = document.querySelector("#run-mode");
const seedPick = document.querySelector("#seed-pick");
let runOptions = null;
let freeDraft = "";
let draftLimits = null;

function autoGrowPrompt() {
  promptEl.style.height = "auto";
  promptEl.style.height = `${Math.min(150, Math.max(30, promptEl.scrollHeight))}px`;
}
promptEl.addEventListener("input", autoGrowPrompt);
promptEl.addEventListener("keydown", (ev) => {
  if (ev.key === "Enter" && !ev.shiftKey) {
    ev.preventDefault();
    document.querySelector("#ask").requestSubmit();
  }
});

function showLimits(config) {
  const recipe = modePick.value === "comparable" && runOptions?.comparable;
  const saved = config && ["turn_limit", "wall_s", "budget_usd"].every((k) => Number.isFinite(config[k]))
    ? { turn_limit: config.turn_limit, wall_s: config.wall_s, budget_usd: config.budget_usd }
    : null;
  draftLimits = recipe?.limits || saved || runOptions?.limits || null;
  const summary = document.querySelector("#effective-settings");
  summary.textContent = draftLimits
    ? `amp1_basic · ${recipe ? "Alibaba only" : "provider auto"} · ${draftLimits.turn_limit} turns · ${draftLimits.wall_s} s · $${draftLimits.budget_usd}`
    : "Server limits unavailable";
  if (recipe) summary.textContent += ` · seed ${recipe.seed} · draft until Reset & run`;
  if (recipe && !runOptions?.benchmark?.available) summary.textContent += " · benchmark evaluator unavailable";
}

function updateRunMode() {
  const comparable = modePick.value === "comparable";
  const scored = comparable || modePick.value === "benchmark";
  const recipe = runOptions?.comparable;
  if (scored && !promptEl.readOnly) freeDraft = promptEl.value;
  seedPick.hidden = !scored || comparable;
  modelPick.disabled = effortPick.disabled = comparable;
  if (comparable) {
    modelPick.value = recipe.model;
    updateEfforts();
    effortPick.value = recipe.reasoning;
  }
  promptEl.readOnly = scored;
  promptEl.value = comparable
    ? recipe.instruction
    : scored
      ? runOptions.benchmark.slots.find((s) => s.seed === Number(seedPick.value)).instruction
      : freeDraft;
  autoGrowPrompt();
  runBtn.title = scored ? "Reset & run" : "Отправить (Enter)";
}

modePick.onchange = () => { updateRunMode(); showLimits(); };
seedPick.onchange = updateRunMode;

function updateEfforts() {
  const key = modelPick.value || runOptions?.default_model;
  const spec = runOptions?.models?.[key];
  effortPick.replaceChildren(new Option("Default reasoning", ""));
  for (const level of spec?.levels || []) {
    effortPick.add(new Option(level, level));
  }
  if (spec) effortPick.value = (!modelPick.value && runOptions.default_reasoning) || spec.default;
}
modelPick.onchange = updateEfforts;

const optionsReady = fetch("/api/run-options").then(async (res) => {
  if (res.ok) {
    runOptions = await res.json();
    modePick.options[2].disabled = !runOptions.comparable;
    if (runOptions.benchmark?.available && runOptions.benchmark.slots?.length) {
      for (const slot of runOptions.benchmark.slots) {
        seedPick.add(new Option(`${slot.scene_id} · seed ${slot.seed}`, slot.seed));
      }
      modePick.options[1].disabled = false;
    }
    if (runOptions.models) {
      const currentVal = modelPick.value;
      modelPick.replaceChildren(new Option(
        runOptions.default_model ? `Auto (${prettyModel(runOptions.default_model)})` : "Server default",
        "",
      ));
      for (const key of Object.keys(runOptions.models)) {
        modelPick.add(new Option(prettyModel(key), key));
      }
      if ([...modelPick.options].some((o) => o.value === currentVal)) modelPick.value = currentVal;
    } else if (runOptions.default_model) {
      modelPick.options[0].text = `Auto (${prettyModel(runOptions.default_model)})`;
    }
    updateEfforts();
    showLimits();
  }
}).catch(() => {});

document.querySelector("#ask").addEventListener("submit", async (ev) => {
  ev.preventDefault();
  const instruction = promptEl.value.trim();
  if (!instruction || runBtn.disabled) return;
  runBtn.disabled = true;
  const model = modelPick.value;
  const recipe = modePick.value === "comparable" && runOptions?.comparable;
  const res = await fetch("/api/tasks", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      ...(recipe ? { experiment: recipe.id, seed: recipe.seed }
        : modePick.value === "benchmark" ? { seed: Number(seedPick.value) } : { instruction }),
      ...(draftLimits ? { limits: draftLimits } : {}),
      model: model || null,
      reasoning: effortPick.value || null,
      run_mode: recipe ? "benchmark" : modePick.value,
    }),
  });
  const body = await res.json();
  if (!res.ok) {
    runBtn.disabled = false;
    ingestEvent({
      id: "local-" + Date.now(),
      t: Date.now() / 1000,
      source: "dashboard",
      type: "error",
      status: "error",
      summary: body.detail || body.message || "Запуск отклонён",
      detail: body,
    });
    return;
  }
  if (modePick.value === "free_prompt") {
    freeDraft = "";
    promptEl.value = "";
    autoGrowPrompt();
  }
  resetStream({
    isLive: true,
    baseTime: body.started || Date.now() / 1000,
    sessionId: body.id,
    prompt: body.instruction || instruction,
  });
  showTask(body);
  connectEvents(body.id);
});

document.querySelector("#stop").onclick = async () => {
  const button = document.querySelector("#stop");
  button.disabled = true;
  episodeExpect = "cancelling";
  episodeExpectUntil = performance.now() + 2000;
  setEpisode("cancelling");
  try {
    const res = await fetch("/api/stop", { method: "POST" });
    const body = await res.json();
    const motion = body.motion || {};
    const stopped = String(motion.status || (motion.ok === false ? "stop_unconfirmed" : "cancelling")).toLowerCase();
    if (body.action === "episode_cancel") {
      episodeExpect = stopped;
      episodeExpectUntil = performance.now() + 2000;
      setEpisode(stopped);
    }
    if (body.task) showTask(body.task);
  } finally {
    button.disabled = false;
  }
};

/* ==================== RESIZABLE LEFT & RIGHT PANELS ==================== */
const savedCams = localStorage.getItem("rc10-cam-col");
if (savedCams) document.documentElement.style.setProperty("--cams", savedCams);
const savedChat = localStorage.getItem("rc10-chat-col");
if (savedChat) document.documentElement.style.setProperty("--chat-w", savedChat);

const splitLeft = document.querySelector("#split");
splitLeft.addEventListener("pointerdown", (ev) => {
  splitLeft.classList.add("drag");
  splitLeft.setPointerCapture(ev.pointerId);
  const onMove = (point) => {
    const mainEl = document.querySelector("main");
    const rect = mainEl.getBoundingClientRect();
    const width = Math.min(rect.width * 0.36, Math.max(180, point.clientX - rect.left));
    const value = `${Math.round(width)}px`;
    document.documentElement.style.setProperty("--cams", value);
    localStorage.setItem("rc10-cam-col", value);
  };
  splitLeft.addEventListener("pointermove", onMove);
  splitLeft.addEventListener("pointerup", () => {
    splitLeft.classList.remove("drag");
    splitLeft.removeEventListener("pointermove", onMove);
  }, { once: true });
});

const splitRight = document.querySelector("#split-right");
splitRight.addEventListener("pointerdown", (ev) => {
  splitRight.classList.add("drag");
  splitRight.setPointerCapture(ev.pointerId);
  const onMove = (point) => {
    const mainEl = document.querySelector("main");
    const rect = mainEl.getBoundingClientRect();
    const width = Math.min(rect.width * 0.58, Math.max(320, rect.right - point.clientX));
    const value = `${Math.round(width)}px`;
    document.documentElement.style.setProperty("--chat-w", value);
    localStorage.setItem("rc10-chat-col", value);
  };
  splitRight.addEventListener("pointermove", onMove);
  splitRight.addEventListener("pointerup", () => {
    splitRight.classList.remove("drag");
    splitRight.removeEventListener("pointermove", onMove);
  }, { once: true });
});

/* ==================== POLLING LOOPS ==================== */
pollHealth();
restore();
refreshScene();
setInterval(pollHealth, 2000);
setInterval(() => { if (mode === "live") refreshScene().catch(() => {}); }, 2000);
refreshPerception();
setInterval(() => { refreshPerception().catch(() => {}); }, 2000);
setInterval(() => { if (mode === "live" && cloudOn) refreshCloud().catch(() => {}); }, 2000);
setInterval(async () => {
  if (mode !== "live" || !task || !RUNNING.has(task.status)) return;
  const res = await fetch("/api/tasks/" + task.id);
  if (res.ok) showTask(await res.json());
}, 1000);

/* ==================== HISTORY & WIDE SEGMENTED REPLAY ==================== */
const viewNote = document.querySelector("#view-note");
const viewNoteText = viewNote.textContent;
const historyList = document.querySelector("#history-list");
const historyItems = document.querySelector("#history-items");
const historySearch = document.querySelector("#history-search");
const historyFilters = document.querySelector("#history-filters");
const replayBar = document.querySelector("#replay");
const askForm = document.querySelector("#ask");

let allSessions = [];
let activeHistoryFilter = "all";
let replay = null;
let sampleSeq = 0;
const shownFrames = {};

function freezeCameras() {
  for (const fig of document.querySelectorAll("#cams figure")) {
    fig.querySelector("img").removeAttribute("src");
    fig.querySelector("i").textContent = "…";
  }
}

function setMode(next) {
  mode = next;
  document.body.classList.toggle("is-history", next === "history");
  document.body.classList.toggle("is-replay", next === "replay");
  document.querySelector("#show-live").classList.toggle("on", next === "live");
  document.querySelector("#show-history").classList.toggle("on", next !== "live");
  chatTitle.textContent = next === "replay" ? "Replay · Чат прогона" : "Agent Stream";
  if (next === "replay") {
    phaseEl.textContent = "Replay";
    phaseEl.className = "pill";
    chatDot.classList.remove("active");
    freezeCameras();
  }
  historyList.hidden = next !== "history";
  document.querySelector("#view").hidden = next === "history";
  askForm.hidden = next !== "live";
  replayBar.hidden = next !== "replay";
  if (next !== "replay") stopPlayback();
}

function showLive(restorePrompt = true) {
  setMode("live");
  viewNote.hidden = false;
  viewNote.textContent = viewNoteText;
  for (const cam of Object.values(liveCameras)) cam.arm();
  resetStream({ isLive: true });
  if (source) source.close();
  restore(restorePrompt);
  refreshScene().catch(() => {});
  refreshPerception().catch(() => {});
}

function renderHistoryCards() {
  historyItems.replaceChildren();
  const q = (historySearch.value || "").trim().toLowerCase();
  const filtered = allSessions.filter((item) => {
    const runtime = (item.trial && item.trial.runtime_status) || item.status || "unknown";
    if (activeHistoryFilter === "completed" && runtime !== "completed") return false;
    if (activeHistoryFilter === "full" && item.replay !== "full") return false;
    if (activeHistoryFilter === "failed" && runtime === "completed") return false;
    if (q) {
      const hay = `${item.id} ${item.prompt || ""} ${item.model || ""} ${runtime}`.toLowerCase();
      if (!hay.includes(q)) return false;
    }
    return true;
  });

  if (!filtered.length) {
    const empty = document.createElement("div");
    empty.style.color = "var(--dim)";
    empty.style.padding = "24px 4px";
    empty.textContent = allSessions.length ? "Ничего не найдено по фильтру." : "Записей пока нет.";
    historyItems.appendChild(empty);
    return;
  }

  for (const item of filtered) {
    const card = document.createElement("article");
    card.className = "session";
    const trial = item.trial || {};
    const evaluation = trial.evaluation_result || item.evaluation_result || "not_evaluated";
    const runtime = trial.runtime_status || item.status || "unknown";
    card.dataset.runtime = runtime;
    card.dataset.evaluation = evaluation;

    const when = item.started ? new Date(item.started * 1000).toLocaleString() : "N/A";
    const dur = item.elapsed_s != null ? clock(item.elapsed_s) : "N/A";

    /* Thumbnail header */
    const thumb = document.createElement("div");
    thumb.className = "session-thumb";
    if (item.preview) {
      const img = document.createElement("img");
      img.loading = "lazy";
      img.src = item.preview;
      img.alt = item.id;
      img.addEventListener("error", () => img.remove());
      thumb.appendChild(img);
    } else {
      const ph = document.createElement("div");
      ph.className = "thumb-placeholder";
      ph.textContent = item.replay === "full" ? "3D + Телеметрия" : "Текстовый лог агента";
      thumb.appendChild(ph);
    }

    const topOv = document.createElement("div");
    topOv.className = "thumb-overlay-top";
    const modeTag = document.createElement("span");
    modeTag.className = `thumb-badge${item.replay === "full" ? " full-badge" : ""}`;
    modeTag.textContent = item.replay === "full" ? "3D + Камеры" : "Только чат";
    const durTag = document.createElement("span");
    durTag.className = "thumb-badge";
    durTag.textContent = dur;
    topOv.append(modeTag, durTag);
    thumb.appendChild(topOv);

    if (item.motions || item.cost_usd != null) {
      const botOv = document.createElement("div");
      botOv.className = "thumb-overlay-bot";
      if (item.motions) {
        const mBadge = document.createElement("span");
        mBadge.className = "thumb-badge";
        mBadge.style.color = "#6ee7b7";
        mBadge.textContent = `${item.motions} moves`;
        botOv.appendChild(mBadge);
      }
      if (item.cost_usd != null) {
        const cBadge = document.createElement("span");
        cBadge.className = "thumb-badge";
        cBadge.textContent = `$${Number(item.cost_usd).toFixed(3)}`;
        botOv.appendChild(cBadge);
      }
      thumb.appendChild(botOv);
    }

    /* Card body */
    const body = document.createElement("div");
    body.className = "session-body";

    const topLine = document.createElement("div");
    topLine.className = "session-top-line";
    const idBold = document.createElement("b");
    idBold.textContent = item.id;
    const dateSpan = document.createElement("span");
    dateSpan.textContent = when;
    topLine.append(idBold, dateSpan);

    const promptDiv = document.createElement("div");
    promptDiv.className = "prompt";
    promptDiv.textContent = item.prompt || "(без текста промпта)";

    const chips = document.createElement("div");
    chips.className = "session-chips";

    if (item.model) {
      const mChip = document.createElement("span");
      mChip.className = "s-chip";
      mChip.textContent = `${prettyModel(item.model)}${item.reasoning_level ? ` · ${item.reasoning_level}` : ""}`;
      chips.appendChild(mChip);
    }

    const rtChip = document.createElement("span");
    rtChip.className = `s-chip rt-${runtime}`;
    rtChip.textContent = `runtime ${runtime}`;
    chips.appendChild(rtChip);

    const badge = document.createElement("span");
    const evalOk = evaluation === "pass" || evaluation === "success";
    badge.className = "eval" + (evaluation === "not_evaluated" ? " pending" : evalOk ? " pill ok" : "");
    badge.dataset.result = evaluation;
    badge.textContent = evaluation;
    chips.appendChild(badge);

    const footer = document.createElement("div");
    footer.className = "session-footer";
    const meta = document.createElement("div");
    meta.className = "meta";
    const reason = trial.termination_reason || item.termination_reason || "unknown";
    const turnsPart = item.llm_requests ? ` · ${item.llm_requests} turns` : "";
    meta.textContent = `${reason}${turnsPart}`;

    const download = document.createElement("button");
    download.type = "button";
    download.className = "session-dl";
    download.textContent = "Logs .zip";
    download.title = "Download Agent Logs";
    download.onclick = (ev) => {
      ev.stopPropagation();
      window.location = `/api/history/${item.id}/logs`;
    };
    footer.append(meta, download);

    body.append(topLine, promptDiv, chips, footer);
    card.append(thumb, body);
    card.addEventListener("click", () => openReplay(item.id));
    historyItems.appendChild(card);
  }
}

historySearch.addEventListener("input", renderHistoryCards);
historyFilters.addEventListener("click", (ev) => {
  const btn = ev.target.closest("button[data-filter]");
  if (!btn) return;
  activeHistoryFilter = btn.dataset.filter;
  for (const b of historyFilters.querySelectorAll("button")) b.classList.toggle("on", b === btn);
  renderHistoryCards();
});

async function showHistory() {
  setMode("history");
  historyItems.textContent = "Загрузка прогонов…";
  const res = await fetch("/api/history");
  const body = await res.json();
  allSessions = body.sessions || [];
  renderHistoryCards();
}

document.querySelector("#benchmark").ontoggle = async (ev) => {
  if (!ev.target.open) return;
  const list = document.querySelector("#benchmark-attempts");
  list.textContent = "Loading recorded attempts…";
  try {
    const res = await fetch("/api/benchmark");
    if (!res.ok) throw new Error();
    const { attempts, unreadable } = await res.json();
    list.replaceChildren();
    for (const a of attempts) {
      const li = document.createElement("li");
      li.textContent = `${a.trial_id} · seed ${a.seed}${a.experiment ? ` · ${a.experiment}` : ""} · ${a.attempt} · ${a.model_configuration} · runtime ${a.runtime_status} · ${a.evaluation_result} · ${a.termination_reason || "unknown"}`;
      if (/^\d{8}-\d{6}$/.test(a.session_id || "")) {
        const open = document.createElement("button");
        open.textContent = "Review / repeat";
        open.onclick = () => openReplay(a.session_id);
        li.append(" ", open);
      }
      list.appendChild(li);
    }
    if (!attempts.length) list.textContent = "No recorded attempts in artifacts/evaluation/trials.";
    if (unreadable) list.append(` ${unreadable} unreadable record(s).`);
  } catch {
    list.textContent = "Recorded attempts unavailable.";
  }
};

function stopPlayback() {
  if (!replay) return;
  replay.playing = false;
  const button = document.querySelector("#replay-play");
  if (button) button.textContent = "Play";
}

/* Build Wide Color-Coded Segmented Timeline & Run Statistics */
function buildReplayTimeline() {
  const segBox = document.querySelector("#timeline-segments");
  const motionBox = document.querySelector("#motion-spans");
  const rulerBox = document.querySelector("#timeline-ruler");
  const statsBox = document.querySelector("#timeline-stats");
  segBox.replaceChildren();
  motionBox.replaceChildren();
  rulerBox.replaceChildren();
  statsBox.replaceChildren();

  const duration = replay.duration || 0;
  for (const frac of [0, 0.25, 0.5, 0.75, 1]) {
    const tick = document.createElement("span");
    tick.textContent = padClock(duration * frac);
    rulerBox.appendChild(tick);
  }

  const segments = [];
  let thinkSec = 0;
  let motionSec = 0;
  let perceiveCount = 0;
  let imageCount = 0;
  let replyCount = 0;
  let errorCount = 0;

  let pendingReqRel = null;
  let pendingReqTurn = null;
  let openTool = null;

  for (const ev of replay.events) {
    const rel = ev.rel != null ? Math.max(0, Number(ev.rel)) : null;
    if (rel == null) continue;
    const type = ev.type || "";
    const detail = ev.detail || {};

    if (type === "agent.llm.request") {
      pendingReqRel = rel;
      pendingReqTurn = detail.turn;
    } else if (type === "agent.llm.response") {
      const start = pendingReqRel != null ? pendingReqRel : Math.max(0, rel - 1.2);
      const end = Math.max(start + 0.25, rel);
      thinkSec += Math.max(0, rel - (pendingReqRel ?? rel));
      segments.push({
        kind: "think",
        start,
        end,
        label: `Thinking · Turn ${detail.turn || pendingReqTurn || ""}`,
      });
      pendingReqRel = null;
      if ((detail.text || "").trim()) {
        replyCount += 1;
        segments.push({
          kind: "reply",
          start: rel,
          end: rel + Math.max(0.4, duration * 0.012),
          label: `Ответ модели: ${detail.text.trim().slice(0, 56)}`,
        });
      }
    } else if (type === "agent.report") {
      replyCount += 1;
      segments.push({
        kind: "reply",
        start: rel,
        end: rel + Math.max(0.5, duration * 0.015),
        label: "Итоговый отчёт модели",
      });
    } else if (type === "agent.tool.call") {
      openTool = {
        start: rel,
        name: detail.name || "python",
        code: detail.code || "",
        subEvents: [],
      };
    } else if (type === "harness.amp1_basic.execute" && openTool) {
      openTool.subEvents.push({ kind: "execute" });
    } else if (type === "harness.amp1_basic.plan" && openTool) {
      openTool.subEvents.push({ kind: "plan" });
    } else if ((type === "harness.amp1_basic.perceive" || type === "harness.amp1_basic.look") && openTool) {
      openTool.subEvents.push({ kind: "perceive" });
    } else if (type === "agent.tool.result") {
      const shown = Array.isArray(detail.shown) && detail.shown.length
        ? detail.shown
        : (Array.isArray(detail.images) ? detail.images : []);
      const dur = Number(detail.duration_s) || 0;
      const start = openTool ? openTool.start : Math.max(0, rel - dur);
      const end = Math.max(start + 0.25, rel);
      const cls = classifyTool(
        detail.name || (openTool && openTool.name) || "",
        (openTool && openTool.code) || "",
        shown,
        (openTool && openTool.subEvents) || [],
      );
      const segKind = cls.kind === "perception" ? "perceive" : cls.kind;
      if (segKind === "perceive" || shown.length) {
        perceiveCount += 1;
        imageCount += shown.length;
      }
      if (segKind === "motion") {
        motionSec += Math.max(dur, end - start);
      }
      segments.push({
        kind: segKind,
        start,
        end,
        label: `${cls.badge}: ${summarizeCode(openTool && openTool.code, ev.summary || detail.name || "tool")}`,
      });
      if (detail.is_error || ev.status === "error") {
        errorCount += 1;
        segments.push({
          kind: "error",
          start: Math.max(start, rel - Math.max(0.3, duration * 0.008)),
          end: rel + Math.max(0.3, duration * 0.008),
          label: `Ошибка: ${ev.summary || detail.name || "tool error"}`,
        });
      }
      openTool = null;
    } else if (ev.status === "error" || type.includes("error") || type === "agent.llm.retry") {
      errorCount += 1;
      segments.push({
        kind: "error",
        start: rel,
        end: rel + Math.max(0.4, duration * 0.01),
        label: ev.summary || type,
      });
    }
  }

  /* Physical measured arm/gripper joint movement spans from state.jsonl */
  let measuredMotionSec = 0;
  for (const span of replay.motion || []) {
    const s = Number(span[0]) || 0;
    const e = Number(span[1]) || s;
    measuredMotionSec += Math.max(0, e - s);
    if (duration > 0) {
      const from = Math.min(100, (s / duration) * 100);
      const to = Math.min(100, Math.max(from + 0.6, (e / duration) * 100));
      const bar = document.createElement("i");
      bar.style.left = `${from}%`;
      bar.style.width = `${to - from}%`;
      motionBox.appendChild(bar);
      segments.push({
        kind: "motion",
        start: s,
        end: e,
        label: `Движение манипулятора (${padClock(s)}–${padClock(e)})`,
      });
    }
  }

  replay.segments = segments;

  if (duration > 0) {
    for (const seg of segments) {
      const from = Math.min(99.4, Math.max(0, (seg.start / duration) * 100));
      const rawWidth = ((seg.end - seg.start) / duration) * 100;
      const width = Math.min(100 - from, Math.max(0.65, rawWidth));
      const el = document.createElement("div");
      el.className = `t-seg ${seg.kind}`;
      el.style.left = `${from}%`;
      el.style.width = `${width}%`;
      segBox.appendChild(el);
    }
  }

  /* Render Legend & Rich Run Statistics chips */
  const addStat = (swatchKind, text) => {
    const chip = document.createElement("span");
    chip.className = "t-stat";
    if (swatchKind) {
      const sw = document.createElement("span");
      sw.className = `t-swatch ${swatchKind}`;
      chip.appendChild(sw);
    }
    chip.append(text);
    statsBox.appendChild(chip);
  };

  addStat("think", `Thinking ${thinkSec.toFixed(1)}s`);
  addStat("perceive", `Perception ${perceiveCount}×${imageCount ? ` (${imageCount} img)` : ""}`);
  const dispMotion = measuredMotionSec > 0 ? measuredMotionSec : motionSec;
  addStat("motion", `Motion ${dispMotion.toFixed(1)}s`);
  if (replyCount) addStat("reply", `Ответы ${replyCount}`);
  if (errorCount) addStat("error", `Ошибки ${errorCount}`);

  const usage = replay.info.usage || {};
  const totals = replay.info.runtime_totals || {};
  const inTok = usage.input_tokens || totals.input_tokens || 0;
  const outTok = usage.output_tokens || totals.output_tokens || 0;
  const cost = usage.cost_usd ?? totals.cost_usd;
  if (inTok || outTok) addStat(null, `Tokens ${fmtTokens(inTok)} in / ${fmtTokens(outTok)} out`);
  if (cost != null) addStat(null, `Cost $${Number(cost).toFixed(4)}`);

  const obs = replay.info.first_observations || {};
  if (obs.first_motion_s != null) addStat(null, `1st move ${obs.first_motion_s}s`);
  if (obs.first_holding_s != null) addStat(null, `Grasp ${obs.first_holding_s}s`);
}

/* Interactive hover tooltip over the wide segmented bar */
const timelineEl = document.querySelector("#timeline");
const tooltipEl = document.querySelector("#timeline-tooltip");
timelineEl.addEventListener("pointermove", (ev) => {
  if (!replay || !replay.duration) return;
  const rect = timelineEl.getBoundingClientRect();
  const ratio = Math.min(1, Math.max(0, (ev.clientX - rect.left) / rect.width));
  const tHover = ratio * replay.duration;
  const hit = [...(replay.segments || [])].reverse().find(
    (s) => tHover >= s.start - 0.15 && tHover <= Math.max(s.end, s.start + replay.duration * 0.012),
  );
  tooltipEl.hidden = false;
  tooltipEl.style.left = `${Math.min(92, Math.max(8, ratio * 100))}%`;
  tooltipEl.textContent = hit ? `${padClock(tHover)} · ${hit.label}` : padClock(tHover);
});
timelineEl.addEventListener("pointerleave", () => {
  tooltipEl.hidden = true;
});

function renderReplayEvents() {
  resetStream({
    isLive: false,
    baseTime: replay.info.started || null,
    sessionId: replay.id,
    prompt: replay.info.prompt || "",
  });
  for (const ev of replay.events) {
    ingestEvent(ev);
  }
}

function applySample(sample) {
  if (sample.joints) applyJoints(robot, sample.joints);
  if (sample.tcp) {
    document.querySelector("#tcp").textContent = `TCP ${sample.tcp.slice(0, 3).map((v) => Number(v).toFixed(3)).join(" ")}`;
  }
  for (const [name, pose] of Object.entries(sample.objects || {})) {
    const mesh = worldGroup.getObjectByName(name);
    if (!mesh || !pose) continue;
    mesh.position.set(pose[0], pose[1], pose[2]);
    mesh.quaternion.set(pose[3], pose[4], pose[5], pose[6] || 1);
  }
  if (sample.trajectory) showPath(sample.trajectory);
  for (const fig of document.querySelectorAll("#cams figure")) {
    const name = fig.dataset.cam;
    const file = (sample.frames || {})[name];
    const label = fig.querySelector("i");
    if (!file) {
      label.textContent = "no frame";
      if (shownFrames[name] !== "") {
        shownFrames[name] = "";
        fig.querySelector("img").removeAttribute("src");
      }
      continue;
    }
    if (shownFrames[name] !== file) {
      shownFrames[name] = file;
      fig.classList.remove("missing");
      fig.querySelector("img").src = `/api/history/${replay.id}/frame?file=${encodeURIComponent(file)}`;
    }
    label.textContent = replay.playing ? "play" : "pause";
  }

  const rel = replay.t;
  let current = null;
  for (const row of eventsEl.children) {
    const at = row.dataset.rel === "" ? null : Number(row.dataset.rel);
    const on = at != null && at <= rel + 0.05;
    row.classList.toggle("now", on);
    row.classList.remove("active-cursor");
    if (on) current = row;
  }
  if (current) {
    current.classList.add("active-cursor");
    if (replay.playing) current.scrollIntoView({ block: "nearest" });
  }
  paintReplaySelection();
}

function paintReplaySelection() {
  if (!replay) return;
  const eventEl = document.querySelector("#replay-event");
  const frameEl = document.querySelector("#replay-frame");
  let current = null;
  for (const ev of replay.events) {
    if (ev.rel == null || ev.rel > replay.t + 0.05) continue;
    current = ev;
  }
  if (!current) eventEl.textContent = "No recorded event at this time.";
  else eventEl.textContent = `${padClock(current.rel)} · ${current.type || "event"} · ${current.summary || current.type || ""}`;
  const frames = [];
  for (const fig of document.querySelectorAll("#cams figure")) {
    const file = shownFrames[fig.dataset.cam];
    if (file) frames.push(`${fig.dataset.cam} ${file}`);
  }
  frameEl.textContent = frames.length ? frames.join(" · ") : "No frame at this time.";
}

let sampleBusy = false;
let sampleStamp = null;

async function pullSample() {
  if (!replay || sampleBusy) return;
  sampleBusy = true;
  const seq = ++sampleSeq;
  const stamp = replay.t;
  sampleStamp = stamp;
  try {
    const res = await fetch(`/api/history/${replay.id}/sample?t=${stamp.toFixed(3)}`);
    if (res.ok && seq === sampleSeq && replay) applySample(await res.json());
  } finally {
    sampleBusy = false;
    if (replay && sampleStamp !== replay.t) pullSample().catch(() => {});
  }
}

function paintClock() {
  const duration = replay ? replay.duration : 0;
  const cur = replay ? replay.t : 0;
  document.querySelector("#replay-clock").textContent = `${padClock(cur)} / ${padClock(duration)}`;
  const pct = duration > 0 ? Math.min(100, Math.max(0, (cur / duration) * 100)) : 0;
  document.querySelector("#timeline-playhead").style.left = `${pct}%`;
  const range = document.querySelector("#replay-range");
  if (document.activeElement !== range) {
    range.value = duration ? String(Math.round((cur / duration) * 1000)) : "0";
  }
}

function seek(t) {
  if (!replay) return;
  replay.t = Math.min(replay.duration, Math.max(0, t));
  replay.anchor = performance.now();
  replay.t0 = replay.t;
  paintClock();
  pullSample().catch(() => {});
}

async function openReplay(id) {
  const [infoRes, eventRes] = await Promise.all([
    fetch(`/api/history/${id}`),
    fetch(`/api/history/${id}/events`),
  ]);
  if (!infoRes.ok) return;
  const info = await infoRes.json();
  const eventBody = eventRes.ok ? await eventRes.json() : { events: [] };
  for (const key of Object.keys(shownFrames)) delete shownFrames[key];
  replay = {
    id,
    info,
    events: eventBody.events || [],
    motion: info.motion || [],
    segments: [],
    duration: Number(info.duration_s) || Number(info.elapsed_s) || 0,
    t: 0,
    playing: false,
    rate: 1,
    anchor: performance.now(),
    t0: 0,
  };
  setMode("replay");
  showTrial(info);

  /* Populate top telemetry chips with this recorded session's stats */
  const effort = info.configuration?.reasoning_level;
  metric("#model", `${prettyModel(info.model)}${effort ? ` · ${effort}` : ""}`);
  metric("#elapsed", `time ${info.elapsed_s != null ? Number(info.elapsed_s).toFixed(1) + "s" : "N/A"}`);
  const totals = info.runtime_totals || {};
  const usage = info.usage || {};
  metric("#llm", `turns ${totals.turns ?? "N/A"}`);
  metric("#tools", `tools ${totals.tool_calls ?? "N/A"}`);
  const inTok = usage.input_tokens || totals.input_tokens || 0;
  const outTok = usage.output_tokens || totals.output_tokens || 0;
  metric("#tokens", (inTok || outTok) ? `tok ${fmtTokens(inTok)}/${fmtTokens(outTok)}` : "tokens N/A");
  const cost = usage.cost_usd ?? totals.cost_usd;
  metric("#cost", cost == null ? "cost N/A" : `$${Number(cost).toFixed(4)}`);

  const config = info.configuration;
  const draft = document.querySelector("#repeat-draft");
  document.querySelector("#run-config").textContent = JSON.stringify({
    configuration: config || "Not recorded",
    usage: info.usage,
    totals: info.runtime_totals,
  }, null, 2);
  await optionsReady;
  const bench = config?.run_mode === "benchmark";
  const sameSlot = bench && runOptions?.benchmark?.available &&
    runOptions.benchmark.slots?.some((s) => s.seed === config.benchmark?.seed && s.policy === config.benchmark?.policy);
  const canRepeat = info.source === "session" && (!config?.experiment || config.experiment === runOptions?.comparable?.id) &&
    (config?.run_mode === "free_prompt" || sameSlot) &&
    runOptions?.models?.[config?.model_choice]?.levels.includes(config?.reasoning_level);
  draft.textContent = bench ? "Prepare same benchmark, seed and model"
    : canRepeat ? "Reuse prompt, model and reasoning" : "Copy displayed prompt only";
  draft.disabled = !info.prompt || (bench && !canRepeat);
  document.querySelector("#repeat-note").textContent = bench
    ? "Draft only. Reset & run restores the measured seeded start and launches a new scored attempt."
    : "Draft only. The live scene and runtime are not restored.";
  draft.onclick = () => {
    showLive(false);
    modePick.value = bench ? (config.experiment && config.experiment === runOptions?.comparable?.id ? "comparable" : "benchmark") : "free_prompt";
    if (bench) seedPick.value = String(config.benchmark.seed);
    else freeDraft = info.prompt;
    updateRunMode();
    modelPick.value = canRepeat ? config.model_choice : "";
    updateEfforts();
    if (canRepeat) effortPick.value = config.reasoning_level;
    showLimits(canRepeat ? config : null);
    promptEl.focus();
  };

  document.querySelector("#replay-event").textContent = "No recorded event at this time.";
  document.querySelector("#replay-frame").textContent = "No frame at this time.";
  viewNote.hidden = info.replay === "full";
  if (info.replay !== "full") {
    viewNote.hidden = false;
    viewNote.textContent = "В этой записи есть только чат/лог агента. Камеры и суставы не сохранялись.";
  }
  const logOnly = info.replay !== "full";
  document.querySelector("#replay-range").disabled = logOnly;
  document.querySelector("#replay-prompt").textContent = info.prompt || info.id;
  document.querySelector("#replay-play").textContent = "Play";
  document.querySelector("#replay-rate").value = "1";

  renderReplayEvents();
  buildReplayTimeline();
  paintClock();

  const sceneRes = await fetch("/api/scene");
  if (sceneRes.ok) {
    const sceneBody = await sceneRes.json();
    rebuildWorld(sceneBody.world_file);
  }
  showPath(null);
  await pullSample();
}

function tickReplay() {
  if (replay && replay.playing) {
    const next = replay.t0 + ((performance.now() - replay.anchor) / 1000) * replay.rate;
    if (next >= replay.duration) {
      replay.t = replay.duration;
      stopPlayback();
      paintClock();
      pullSample().catch(() => {});
    } else if (Math.abs(next - replay.t) > 0.05) {
      replay.t = next;
      paintClock();
      pullSample().catch(() => {});
    }
  }
  requestAnimationFrame(tickReplay);
}
requestAnimationFrame(tickReplay);

document.querySelector("#show-live").onclick = () => showLive();
document.querySelector("#show-history").onclick = () => showHistory().catch(() => {});
document.querySelector("#replay-back").onclick = () => showHistory().catch(() => {});
document.querySelector("#replay-play").onclick = () => {
  if (!replay) return;
  replay.playing = !replay.playing;
  replay.anchor = performance.now();
  replay.t0 = replay.t;
  document.querySelector("#replay-play").textContent = replay.playing ? "Pause" : "Play";
};
document.querySelector("#replay-start").onclick = () => seek(0);
document.querySelector("#replay-end").onclick = () => { if (replay) seek(replay.duration); };
document.querySelector("#replay-rate").onchange = (ev) => {
  if (!replay) return;
  replay.rate = Number(ev.target.value) || 1;
  replay.anchor = performance.now();
  replay.t0 = replay.t;
};
document.querySelector("#replay-range").addEventListener("input", (ev) => {
  if (!replay || !replay.duration) return;
  seek((Number(ev.target.value) / 1000) * replay.duration);
});
document.querySelector("#replay-download").onclick = () => {
  if (replay) window.location = `/api/history/${replay.id}/logs`;
};
