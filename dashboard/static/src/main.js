import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import URDFLoader from "urdf-loader";

const HOME = new THREE.Vector3(1.25, -0.95, 0.78);
const TARGET = new THREE.Vector3(0.42, 0.0, 0.28);
const LABELS = {
  idle: "Idle", starting: "Starting", observing: "Observing", thinking: "Thinking",
  planning: "Planning", executing: "Executing", completed: "Runtime completed", failed: "Failed",
  cancelling: "Cancelling", cancelled: "Cancelled", stop_unconfirmed: "Stop unconfirmed",
  finishing: "Finishing", finished: "Finished",
};
const RUNNING = new Set(["starting", "observing", "thinking", "planning", "executing", "cancelling", "evaluating"]);
const EPISODE_LABELS = {
  ready: "Episode ready", running: "Episode running", cancelling: "Episode cancelling",
  cancelled: "Episode cancelled", stop_unconfirmed: "Episode stop unconfirmed",
  finished: "Episode finished", failed: "Episode failed", finishing: "Episode finishing",
  idle: "Episode idle",
};
let episodeExpect = null;
let episodeExpectUntil = 0;

const view = document.querySelector("#view");
const phaseEl = document.querySelector("#phase");
const svcEl = document.querySelector("#svc");
const eventsEl = document.querySelector("#events");
const sentImg = document.querySelector("#sent");
const runBtn = document.querySelector("#run");
const promptEl = document.querySelector("#prompt");

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
renderer.setClearColor(0x14181d);
view.prepend(renderer.domElement);

const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(42, 1, 0.02, 30);
camera.up.set(0, 0, 1);
camera.position.copy(HOME);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.copy(TARGET);
controls.enableDamping = true;
controls.update();

scene.add(new THREE.AmbientLight(0xffffff, 0.65));
const sun = new THREE.DirectionalLight(0xffffff, 1.1);
sun.position.set(2.2, -1.4, 3.2);
scene.add(sun);
const grid = new THREE.GridHelper(1.8, 18, 0x3a4450, 0x242b33);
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
      copy.color.setHex(0xff6a00);
      if (copy.emissive) {
        copy.emissive.setHex(0xff6a00);
        copy.emissiveIntensity = 0.45;
      }
      copy.map = null;
      copy.vertexColors = false;
      copy.transparent = true;
      copy.opacity = 0.45;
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

function poseObject(obj, pose, rpy) {
  obj.position.set(pose[0], pose[1], pose[2]);
  if (rpy) obj.rotation.set(rpy[0], rpy[1], rpy[2], "XYZ");
  else obj.quaternion.set(pose[3], pose[4], pose[5], pose[6]);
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
      const mesh = solid(shape, 0x8fb4d6, 0.45);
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
      const mesh = solid(shape, 0xd2c07a, 0.8);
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
    pathGroup.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0xe0a15a })));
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
    camGroup.add(new THREE.ArrowHelper(dir, origin, 0.18, 0x7eb6ff));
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
  phaseEl.className = "pill" + (RUNNING.has(status) ? " run" : status === "failed" ? " bad" : "");
  runBtn.disabled = RUNNING.has(status);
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
    span.textContent = `${name} ${fieldText(name === "evaluation" ? evaluation : value)}`;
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
  document.querySelector(id).textContent = text;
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
  metric("#model", `model ${next.model || "N/A"}${effort ? ` · ${effort}` : ""}`);
  metric("#elapsed", `time ${next.elapsed_s != null ? next.elapsed_s.toFixed(1) + "s" : "N/A"}`);
  metric("#llm", `llm ${next.llm_requests != null ? next.llm_requests : "N/A"}`);
  metric("#tools", `tools ${next.tool_calls != null ? next.tool_calls : "N/A"}`);
  const tokens = (next.input_tokens || next.output_tokens) ? `${next.input_tokens}/${next.output_tokens}` : "N/A";
  metric("#tokens", `tokens ${tokens}`);
  metric("#cost", next.cost_usd == null ? "cost N/A" : `cost $${Number(next.cost_usd).toFixed(4)}`);
  metric("#motions", `moves ${next.motions != null ? next.motions : "N/A"}`);
  showEvaluation(next.evaluation_result);
}

function addEvent(ev) {
  if (document.getElementById("ev-" + ev.id)) return;
  const li = document.createElement("li");
  li.id = "ev-" + ev.id;
  if (ev.status === "error" || ev.status === "warn") li.classList.add("error");
  const when = new Date(ev.t * 1000);
  const clock = when.toLocaleTimeString();
  const lag = Math.max(0, Date.now() - when.getTime());
  li.innerHTML = `<time>${clock}</time> <span class="src">${ev.source || ""} · ${ev.type || ""} · ${lag} ms</span><span class="sum"></span>`;
  li.querySelector(".sum").textContent = ev.summary || ev.type;
  const pre = document.createElement("pre");
  pre.textContent = JSON.stringify(ev.detail || {}, null, 2);
  li.appendChild(pre);
  const images = (ev.detail && (ev.detail.images || [])) || [];
  for (const rel of images) {
    if (typeof rel !== "string" || !task) continue;
    const img = document.createElement("img");
    img.className = "shot";
    img.src = `/api/tasks/${task.id}/file?path=${encodeURIComponent(rel)}`;
    li.appendChild(img);
    sentImg.src = img.src;
  }
  li.addEventListener("click", () => li.classList.toggle("open"));
  eventsEl.appendChild(li);
  eventsEl.scrollTop = eventsEl.scrollHeight;
}

function connectEvents(id) {
  if (source) source.close();
  source = new EventSource(`/api/tasks/${id}/events/stream`);
  source.onmessage = (msg) => addEvent(JSON.parse(msg.data));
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

const modelPick = document.querySelector("#model-pick");
const effortPick = document.querySelector("#reasoning-pick");
const modePick = document.querySelector("#run-mode");
const seedPick = document.querySelector("#seed-pick");
let runOptions = null;
let freeDraft = "";
let draftLimits = null;
function showLimits(config) {
  const recipe = modePick.value === "comparable" && runOptions?.comparable;
  const saved = config && ["turn_limit", "wall_s", "budget_usd"].every(k => Number.isFinite(config[k])) ?
    {turn_limit: config.turn_limit, wall_s: config.wall_s, budget_usd: config.budget_usd} : null;
  draftLimits = recipe?.limits || saved || runOptions?.limits || null;
  const summary = document.querySelector("#effective-settings");
  summary.textContent = draftLimits ? `amp1_basic · ${recipe ? "Alibaba only" : "provider auto"} · ${draftLimits.turn_limit} turns · ${draftLimits.wall_s} s · $${draftLimits.budget_usd}` : "Server limits unavailable";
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
  promptEl.value = comparable ? recipe.instruction : scored ? runOptions.benchmark.slots.find(s => s.seed === Number(seedPick.value)).instruction : freeDraft;
  runBtn.textContent = scored ? "Reset & run" : "Run";
}
modePick.onchange = () => { updateRunMode(); showLimits(); };
seedPick.onchange = updateRunMode;
function updateEfforts() {
  const key = modelPick.value || runOptions?.default_model;
  const spec = runOptions?.models?.[key];
  effortPick.replaceChildren(new Option("Default reasoning", ""));
  for (const level of spec?.levels || []) {
    effortPick.add(new Option(`Reasoning: ${level}`, level));
  }
  if (spec) effortPick.value = (!modelPick.value && runOptions.default_reasoning) || spec.default;
}
modelPick.onchange = updateEfforts;
const optionsReady = fetch("/api/run-options").then(async res => {
  if (res.ok) {
    runOptions = await res.json();
    modePick.options[2].disabled = !runOptions.comparable;
    if (runOptions.benchmark?.available && runOptions.benchmark.slots?.length) {
      for (const slot of runOptions.benchmark.slots) seedPick.add(new Option(`${slot.scene_id} · seed ${slot.seed}`, slot.seed));
      modePick.options[1].disabled = false;
    }
    if (runOptions.default_model) modelPick.options[0].text = `Default: ${runOptions.default_model}`;
    updateEfforts();
    showLimits();
  }
}).catch(() => {}); // Older supervisors still support their own defaults.

document.querySelector("#ask").addEventListener("submit", async (ev) => {
  ev.preventDefault();
  const instruction = promptEl.value.trim();
  if (!instruction || runBtn.disabled) return;
  runBtn.disabled = true;
  const model = document.querySelector("#model-pick").value;
  const recipe = modePick.value === "comparable" && runOptions?.comparable;
  const res = await fetch("/api/tasks", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ ...(recipe ? {experiment: recipe.id, seed: recipe.seed} :
      modePick.value === "benchmark" ? {seed: Number(seedPick.value)} : {instruction}),
      ...(draftLimits ? {limits: draftLimits} : {}), model: model || null, reasoning: effortPick.value || null,
      run_mode: recipe ? "benchmark" : modePick.value }),
  });
  const body = await res.json();
  if (!res.ok) {
    runBtn.disabled = false;
    addEvent({ id: "local-" + Date.now(), t: Date.now() / 1000, source: "dashboard", type: "error", status: "error", summary: body.detail || body.message || "run refused", detail: body });
    return;
  }
  eventsEl.replaceChildren();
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

const savedCams = localStorage.getItem("rc10-cam-col");
if (savedCams) document.documentElement.style.setProperty("--cams", savedCams);
const split = document.querySelector("#split");
split.addEventListener("pointerdown", (ev) => {
  split.classList.add("drag");
  split.setPointerCapture(ev.pointerId);
  const move = (point) => {
    const mainEl = document.querySelector("main");
    const rect = mainEl.getBoundingClientRect();
    const pad = parseFloat(getComputedStyle(mainEl).paddingLeft) || 0;
    const width = Math.min(rect.width * 0.4, Math.max(180, point.clientX - rect.left - pad));
    const value = `${Math.round(width)}px`;
    document.documentElement.style.setProperty("--cams", value);
    localStorage.setItem("rc10-cam-col", value);
  };
  const onMove = (point) => move(point);
  split.addEventListener("pointermove", onMove);
  split.addEventListener("pointerup", () => {
    split.classList.remove("drag");
    split.removeEventListener("pointermove", onMove);
  }, { once: true });
});

const viewNote = document.querySelector("#view-note");
const viewNoteText = viewNote.textContent;
const historyList = document.querySelector("#history-list");
const historyItems = document.querySelector("#history-items");
const replayBar = document.querySelector("#replay");
const askForm = document.querySelector("#ask");
const feed = document.querySelector("#feed");
let replay = null;
let sampleSeq = 0;
const shownFrames = {};

function clock(seconds) {
  const safe = Math.max(0, seconds || 0);
  const mins = Math.floor(safe / 60);
  const secs = Math.floor(safe % 60);
  return `${mins}:${String(secs).padStart(2, "0")}`;
}

function markerKind(ev) {
  const type = ev.type || "";
  const summary = (ev.summary || "").toLowerCase();
  const detail = JSON.stringify(ev.detail || {});
  if (ev.status === "error" || type.includes("error")) return "error";
  if (summary.includes("retry") || type.includes("retry")) return "retry";
  if (type === "supervisor.exit" || type === "agent.run.end") return "end";
  if (type === "harness.amp1_basic.execute" || /api\/plan\/execute|api\/home|api\/gripper/.test(detail)) return "motion";
  if (type === "agent.tool.call" || type === "kernel.exec.begin") return "tool";
  if (type === "agent.tool.result" || type === "kernel.exec.result") return "done";
  return null;
}

function freezeCameras() {
  for (const fig of document.querySelectorAll("#cams figure")) {
    fig.querySelector("img").removeAttribute("src");
    fig.querySelector("i").textContent = "…";
  }
}

function setMode(next) {
  mode = next;
  document.querySelector("#show-live").classList.toggle("on", next === "live");
  document.querySelector("#show-history").classList.toggle("on", next !== "live");
  if (next === "replay") {
    phaseEl.textContent = "Replay";
    phaseEl.className = "pill";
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
  eventsEl.replaceChildren();
  if (source) source.close();
  restore(restorePrompt);
  refreshScene().catch(() => {});
  refreshPerception().catch(() => {});
}

async function showHistory() {
  setMode("history");
  historyItems.replaceChildren();
  const res = await fetch("/api/history");
  const body = await res.json();
  const sessions = body.sessions || [];
  if (!sessions.length) {
    historyItems.textContent = "Записей пока нет.";
    return;
  }
  for (const item of sessions) {
    const row = document.createElement("div");
    row.className = "session";
    const when = item.started ? new Date(item.started * 1000).toLocaleString() : "N/A";
    const dur = item.elapsed_s != null ? `${Number(item.elapsed_s).toFixed(1)}s` : "N/A";
    row.innerHTML = `<div><b></b><div class="prompt"></div><div class="meta"></div></div>`;
    const trial = item.trial || {};
    const evaluation = trial.evaluation_result || item.evaluation_result || "not_evaluated";
    const runtime = trial.runtime_status || item.status || "unknown";
    row.dataset.runtime = runtime;
    row.dataset.evaluation = evaluation;
    row.querySelector("b").textContent = item.id;
    row.querySelector(".prompt").textContent = item.prompt || "(без текста)";
    const meta = row.querySelector(".meta");
    meta.append(`runtime ${runtime} · ${trial.termination_reason || item.termination_reason || "unknown"} · ${when} · ${dur}${item.replay === "log" ? " · log only" : ""} · `);
    const badge = document.createElement("span");
    badge.className = "eval" + (evaluation === "not_evaluated" ? " pending" : "");
    badge.dataset.result = evaluation;
    badge.textContent = evaluation;
    meta.appendChild(badge);
    const download = document.createElement("button");
    download.type = "button";
    download.textContent = "Download Agent Logs";
    download.onclick = (ev) => {
      ev.stopPropagation();
      window.location = `/api/history/${item.id}/logs`;
    };
    row.appendChild(download);
    row.addEventListener("click", () => openReplay(item.id));
    historyItems.appendChild(row);
  }
}

document.querySelector("#benchmark").ontoggle = async ev => {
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
  } catch { list.textContent = "Recorded attempts unavailable."; }
};

function stopPlayback() {
  if (!replay) return;
  replay.playing = false;
  const button = document.querySelector("#replay-play");
  if (button) button.textContent = "Play";
}

function renderReplayEvents() {
  eventsEl.replaceChildren();
  for (const ev of replay.events) {
    const li = document.createElement("li");
    li.dataset.rel = ev.rel == null ? "" : String(ev.rel);
    if (ev.status === "error" || ev.status === "warn") li.classList.add("error");
    const when = ev.rel == null ? "" : clock(ev.rel);
    li.innerHTML = `<time>${when}</time> <span class="src"></span><span class="sum"></span>`;
    li.querySelector(".src").textContent = `${ev.source || ""} · ${ev.type || ""}`;
    li.querySelector(".sum").textContent = ev.summary || ev.type;
    const pre = document.createElement("pre");
    pre.textContent = JSON.stringify(ev.detail || {}, null, 2);
    li.appendChild(pre);
    li.addEventListener("click", () => {
      li.classList.toggle("open");
      if (ev.rel != null) seek(ev.rel);
    });
    eventsEl.appendChild(li);
  }
}

function renderMotion() {
  const box = document.querySelector("#motion-spans");
  const range = document.querySelector("#replay-range");
  box.replaceChildren();
  const duration = replay.duration || 0;
  const pieces = ["#2a313a 0%"];
  if (!duration) {
    range.style.setProperty("--track", "#2a313a");
    return;
  }
  for (const span of replay.motion || []) {
    const start = Number(span[0]) || 0;
    const end = Number(span[1]) || start;
    const from = Math.min(100, (start / duration) * 100);
    const to = Math.min(100, Math.max(from + 0.8, (end / duration) * 100));
    pieces.push(`#2a313a ${from}%`, `#e0a15a ${from}%`, `#e0a15a ${to}%`, `#2a313a ${to}%`);
    const bar = document.createElement("i");
    bar.style.left = `${from}%`;
    bar.style.width = `${to - from}%`;
    bar.title = `движение ${clock(start)}–${clock(end)}`;
    box.appendChild(bar);
  }
  pieces.push("#2a313a 100%");
  range.style.setProperty("--track", `linear-gradient(90deg, ${pieces.join(", ")})`);
}

function renderMarkers() {
  const box = document.querySelector("#markers");
  box.replaceChildren();
  const duration = replay.duration || 0;
  if (!duration) return;
  for (const ev of replay.events) {
    const kind = markerKind(ev);
    if (!kind || ev.rel == null) continue;
    const mark = document.createElement("button");
    mark.type = "button";
    mark.className = kind;
    mark.style.left = `${Math.min(100, (ev.rel / duration) * 100)}%`;
    mark.title = ev.summary || kind;
    mark.addEventListener("click", (event) => {
      event.stopPropagation();
      seek(ev.rel);
    });
    box.appendChild(mark);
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
  for (const li of eventsEl.children) {
    const at = li.dataset.rel === "" ? null : Number(li.dataset.rel);
    const on = at != null && at <= rel + 0.05;
    li.classList.toggle("now", on);
    if (on) current = li;
  }
  if (current) current.scrollIntoView({ block: "nearest" });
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
  else eventEl.textContent = `${clock(current.rel)} · ${current.type || "event"} · ${current.summary || current.type || ""}`;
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
  document.querySelector("#replay-clock").textContent = `${clock(replay ? replay.t : 0)} / ${clock(duration)}`;
  const range = document.querySelector("#replay-range");
  if (document.activeElement !== range) {
    range.value = duration ? String(Math.round((replay.t / duration) * 1000)) : "0";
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
    id, info, events: eventBody.events || [],
    motion: info.motion || [],
    duration: Number(info.duration_s) || Number(info.elapsed_s) || 0,
    t: 0, playing: false, rate: 1, anchor: performance.now(), t0: 0,
  };
  setMode("replay");
  showTrial(info);
  const config = info.configuration;
  const draft = document.querySelector("#repeat-draft");
  document.querySelector("#run-config").textContent = JSON.stringify({
    configuration: config || "Not recorded", usage: info.usage, totals: info.runtime_totals
  }, null, 2);
  await optionsReady;
  const bench = config?.run_mode === "benchmark";
  const sameSlot = bench && runOptions?.benchmark?.available &&
    runOptions.benchmark.slots?.some(s => s.seed === config.benchmark?.seed && s.policy === config.benchmark?.policy);
  const canRepeat = info.source === "session" && (!config?.experiment || config.experiment === runOptions?.comparable?.id) &&
    (config?.run_mode === "free_prompt" || sameSlot) &&
    runOptions?.models?.[config.model_choice]?.levels.includes(config.reasoning_level);
  draft.textContent = bench ? "Prepare same benchmark, seed and model" :
    canRepeat ? "Reuse prompt, model and reasoning" : "Copy displayed prompt only";
  draft.disabled = !info.prompt || (bench && !canRepeat);
  document.querySelector("#repeat-note").textContent = bench ?
    "Draft only. Reset & run restores the measured seeded start and launches a new scored attempt." :
    "Draft only. The live scene and runtime are not restored.";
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
    viewNote.textContent = "В этой записи есть только лог. Камеры и суставы не сохранялись, сцена не перематывается.";
  }
  const logOnly = info.replay !== "full";
  document.querySelector("#replay-range").disabled = logOnly;
  document.querySelector("#replay-prompt").textContent = logOnly
    ? `В этой записи нет камер и позы руки, таймлайн её не двигает. ${info.prompt || ""}`
    : (info.prompt || "");
  document.querySelector("#replay-play").textContent = "Play";
  document.querySelector("#replay-rate").value = "1";
  renderReplayEvents();
  renderMotion();
  renderMarkers();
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
