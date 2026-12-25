// RoboForge Studio – web CAD editor
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { TransformControls } from "three/addons/controls/TransformControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";

const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => [...r.querySelectorAll(s)];
const DEG = 180 / Math.PI;
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

// ------------------------------------------------------------------ state
const S = {
  model: null, catalog: null, cat: {}, summary: null, issues: [], partKeys: {}, collisions: {},
  meshCache: new Map(), edgeCache: new Map(), q: {}, sel: null,
  hist: [], fut: [], images: [], aiMode: "new", gizmo: "select", snap: false,
  playback: null, workspace: null, building: false, pending: false,
};

// ------------------------------------------------------------------ api
async function api(path, body, asBlob = false) {
  const r = await fetch(path, { method: body === undefined ? "GET" : "POST", headers: { "Content-Type": "application/json" },
    body: body === undefined ? undefined : JSON.stringify(body) });
  if (!r.ok) {
    let msg = r.statusText;
    try { const j = await r.json(); msg = j.detail || JSON.stringify(j); } catch { try { msg = await r.text(); } catch {} }
    throw new Error(msg);
  }
  return asBlob ? r : r.headers.get("content-type")?.includes("json") ? r.json() : r.text();
}
function toast(msg, err = false, ms = 3500) {
  const t = $("#toast"); t.textContent = msg; t.className = err ? "err" : ""; t.hidden = false;
  clearTimeout(toast._t); toast._t = setTimeout(() => (t.hidden = true), ms);
}
const store = {
  get(k) { try { return localStorage.getItem(k); } catch { return null; } },
  set(k, v) { try { localStorage.setItem(k, v); } catch {} },
};

// ------------------------------------------------------------------ three.js scene
const vp = $("#viewport");
const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
vp.appendChild(renderer.domElement);
const scene = new THREE.Scene();
const isLight = () => matchMedia("(prefers-color-scheme: light)").matches;
scene.background = new THREE.Color(getComputedStyle(document.documentElement).getPropertyValue("--vp").trim() || "#20252c");
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(renderer), 0.04).texture;
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const camera = new THREE.PerspectiveCamera(40, 1, 0.002, 200);
camera.up.set(0, 0, 1);
camera.position.set(1.6, -1.6, 1.2);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.enableDamping = true; orbit.dampingFactor = 0.12;
scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x2a2d33, 0.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(2, -3, 5); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
scene.add(sun, sun.target);
const grid = new THREE.GridHelper(10, 100, 0x5a6270, 0x3a404a);
grid.rotation.x = Math.PI / 2; grid.material.transparent = true; grid.material.opacity = 0.55;
scene.add(grid);
const shadowPlane = new THREE.Mesh(new THREE.PlaneGeometry(20, 20), new THREE.ShadowMaterial({ opacity: 0.22 }));
shadowPlane.receiveShadow = true; shadowPlane.position.z = -0.0005;
scene.add(shadowPlane);
const world = new THREE.AxesHelper(0.15); scene.add(world);

const robotRoot = new THREE.Group(); scene.add(robotRoot);
const overlay = new THREE.Group(); scene.add(overlay);
let linkGroups = {}, jointGroups = {}, partMeshes = {}, sensorObjs = [];

const tctl = new TransformControls(camera, renderer.domElement);
tctl.setSize(0.8);
tctl.addEventListener("dragging-changed", (e) => { orbit.enabled = !e.value; if (!e.value) commitGizmo(); });
scene.add(tctl);

function resize() {
  const w = vp.clientWidth, h = vp.clientHeight;
  renderer.setSize(w, h); camera.aspect = w / Math.max(h, 1); camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(vp);
renderer.setAnimationLoop(() => { orbit.update(); tickAnimate(); tickPlayback(); renderer.render(scene, camera); });

// ------------------------------------------------------------------ materials
const matCache = new Map();
function material(key) {
  const k = key + "|" + $("#viewMode").value;
  if (matCache.has(k)) return matCache.get(k);
  const m = S.catalog?.materials?.[key] || (S.model?.materials || {})[key] || { color: "#b8c0c8", metalness: 0.3, roughness: 0.5 };
  const mode = $("#viewMode").value;
  const mat = new THREE.MeshStandardMaterial({ color: m.color, metalness: m.metalness ?? 0.2, roughness: m.roughness ?? 0.6,
    wireframe: mode === "wire", transparent: mode === "xray", opacity: mode === "xray" ? 0.28 : 1,
    depthWrite: mode !== "xray", side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
  matCache.set(k, mat);
  return mat;
}
const edgeMat = new THREE.LineBasicMaterial({ color: 0x0b0d10, transparent: true, opacity: 0.55 });
const selMat = new THREE.MeshStandardMaterial({ color: 0xffb020, emissive: 0x6a4400, metalness: 0.2, roughness: 0.5, side: THREE.DoubleSide });
const colMat = new THREE.MeshBasicMaterial({ color: 0xff7a33, wireframe: true, transparent: true, opacity: 0.6 });

function geometryFor(key) {
  const g = S.meshCache.get(key);
  return g || null;
}
function decodeMesh(m) {
  const b2a = (s) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0)).buffer;
  const v = new Float32Array(b2a(m.v)), i = new Uint32Array(b2a(m.i));
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(v, 3));
  g.setIndex(new THREE.BufferAttribute(i, 1));
  g.computeVertexNormals();
  g.computeBoundingSphere();
  return g;
}

// ------------------------------------------------------------------ model helpers
const links = () => S.model?.links || [];
const joints = () => S.model?.joints || [];
const linkBy = (n) => links().find((l) => l.name === n);
const jointBy = (n) => joints().find((j) => j.name === n);
function findPart(id) { for (const l of links()) for (const p of l.parts) if (p.id === id) return [l, p]; return [null, null]; }
function rootLink() { const kids = new Set(joints().map((j) => j.child)); return links().find((l) => !kids.has(l.name))?.name || links()[0]?.name; }
function uniq(base, taken) { let n = base, k = 1; while (taken.has(n)) n = `${base}_${k++}`; return n; }
function allNames() { return new Set([...links().map((l) => l.name), ...joints().map((j) => j.name), ...(S.model?.sensors || []).map((s) => s.name)]); }
function allPartIds() { const s = new Set(); links().forEach((l) => l.parts.forEach((p) => s.add(p.id))); return s; }
const clone = (o) => JSON.parse(JSON.stringify(o));
const setRPY = (obj, rpy) => obj.rotation.set(rpy[0], rpy[1], rpy[2], "ZYX");

// ------------------------------------------------------------------ history + rebuild
function snapshot() { return JSON.stringify(S.model); }
function commit(label) {
  if (S.model) { S.hist.push(S._last ?? snapshot()); if (S.hist.length > 120) S.hist.shift(); S.fut = []; }
  S._last = null;
  scheduleBuild();
}
function beforeEdit() { if (S._last == null) S._last = snapshot(); }
function undo() { if (!S.hist.length) return; S.fut.push(snapshot()); S.model = JSON.parse(S.hist.pop()); scheduleBuild(); }
function redo() { if (!S.fut.length) return; S.hist.push(snapshot()); S.model = JSON.parse(S.fut.pop()); scheduleBuild(); }
function setModel(m, record = true) {
  if (record && S.model) S.hist.push(snapshot());
  S.fut = []; S.model = m; S.q = {}; S.workspace = null; S.anim = false;
  S.playback = null; $("#playRow").hidden = true; $("#simReport").innerHTML = "";
  scheduleBuild(true);
}

let buildTimer = null;
function scheduleBuild(fit = false) { clearTimeout(buildTimer); S._fit = S._fit || fit; buildTimer = setTimeout(build, 180); }
async function build() {
  if (!S.model) return;
  if (S.building) { S.pending = true; return; }
  S.building = true; $("#busy").hidden = false;
  try {
    const res = await api("/api/build", { model: S.model, have: [...S.meshCache.keys()] });
    for (const [k, m] of Object.entries(res.meshes)) S.meshCache.set(k, decodeMesh(m));
    S.model = res.model; S.issues = res.issues; S.summary = res.summary; S.partKeys = res.part_keys; S.collisions = res.collisions || {};
    store.set("roboforge.autosave", JSON.stringify(S.model));
    rebuildScene(); renderTree(); renderInspector(); renderSliders(); renderIssues(); renderStatus();
    if ($("#tab-code").classList.contains("on")) renderCode();
    if (S._fit) { fitView(); S._fit = false; }
  } catch (e) { toast("Build failed: " + e.message, true, 6000); }
  finally {
    S.building = false; $("#busy").hidden = true;
    if (S.pending) { S.pending = false; build(); }
  }
}

function rebuildScene() {
  tctl.detach();
  robotRoot.clear(); overlay.clear();
  linkGroups = {}; jointGroups = {}; partMeshes = {}; sensorObjs = [];
  const mode = $("#viewMode").value;
  for (const l of links()) {
    const g = new THREE.Group(); g.name = "link:" + l.name; g.userData = { link: l.name };
    linkGroups[l.name] = g;
    for (const p of l.parts) {
      const geo = geometryFor(S.partKeys[p.id]);
      if (!geo) continue;
      const mk = p.material || l.material;
      const mesh = new THREE.Mesh(geo, material(mk));
      mesh.castShadow = mode !== "xray"; mesh.receiveShadow = true;
      mesh.position.fromArray(p.origin.xyz); setRPY(mesh, p.origin.rpy);
      mesh.userData = { link: l.name, part: p.id, matKey: mk };
      if (mode === "shaded_edges") {
        let eg = S.edgeCache.get(S.partKeys[p.id]);
        if (!eg) { eg = new THREE.EdgesGeometry(geo, 28); S.edgeCache.set(S.partKeys[p.id], eg); }
        mesh.add(new THREE.LineSegments(eg, edgeMat));
      }
      g.add(mesh); partMeshes[p.id] = mesh;
    }
    if ($("#showFrames").checked) { const a = new THREE.AxesHelper(frameSize()); a.userData.helper = true; g.add(a); }
  }
  const kids = new Set();
  for (const j of joints()) {
    const pg = linkGroups[j.parent], cg = linkGroups[j.child];
    if (!pg || !cg) continue;
    const o = new THREE.Group(); o.position.fromArray(j.origin.xyz); setRPY(o, j.origin.rpy); o.userData = { joint: j.name };
    const mot = new THREE.Group();
    o.add(mot); mot.add(cg); pg.add(o);
    jointGroups[j.name] = { origin: o, motion: mot, joint: j };
    kids.add(j.child);
    if ($("#showAxes").checked && j.type !== "fixed") {
      const len = frameSize() * 1.6;
      const col = j.type === "prismatic" ? 0x55dd88 : 0x44aaff;
      const arr = new THREE.ArrowHelper(new THREE.Vector3(...j.axis), new THREE.Vector3(...j.axis).multiplyScalar(-len / 2), len, col, len * 0.22, len * 0.12);
      arr.userData.helper = true; arr.traverse((c) => (c.renderOrder = 10, c.material && (c.material.depthTest = false)));
      o.add(arr);
    }
  }
  for (const l of links()) if (!kids.has(l.name)) robotRoot.add(linkGroups[l.name]);
  // COM markers
  if ($("#showCom").checked && S.summary) {
    for (const li of S.summary.links) {
      const g = linkGroups[li.name]; if (!g) continue;
      const r = Math.max(frameSize() * 0.12, 0.004);
      const s = new THREE.Mesh(new THREE.SphereGeometry(r, 16, 10), new THREE.MeshBasicMaterial({ color: 0xffdd33, depthTest: false }));
      s.renderOrder = 11; s.position.fromArray(li.com); s.userData.helper = true; g.add(s);
    }
  }
  // collision shapes
  if ($("#showCol").checked) {
    for (const [ln, shapes] of Object.entries(S.collisions)) {
      const g = linkGroups[ln]; if (!g) continue;
      for (const c of shapes) {
        let geo = null; const z = c.size || [];
        if (c.type === "box") geo = new THREE.BoxGeometry(z[0], z[1], z[2]);
        else if (c.type === "cylinder") { geo = new THREE.CylinderGeometry(z[0], z[0], z[1], 24); geo.rotateX(Math.PI / 2); }
        else if (c.type === "sphere") geo = new THREE.SphereGeometry(z[0], 20, 12);
        else if (c.type === "capsule") { geo = new THREE.CapsuleGeometry(z[0], Math.max(z[1] - 2 * z[0], 1e-4), 6, 16); geo.rotateX(Math.PI / 2); }
        else if (c.type === "mesh" && partMeshes[c.part]) geo = partMeshes[c.part].geometry;
        if (!geo) continue;
        const m = new THREE.Mesh(geo, colMat); m.position.fromArray(c.origin.xyz); setRPY(m, c.origin.rpy); m.userData.helper = true; g.add(m);
      }
    }
  }
  // sensors
  if ($("#showSensors").checked) {
    for (const s of S.model.sensors || []) {
      const g = linkGroups[s.link]; if (!g) continue;
      const o = new THREE.Group(); o.position.fromArray(s.origin.xyz); setRPY(o, s.origin.rpy);
      const L = frameSize() * 0.9;
      let h;
      if (s.type === "camera" || s.type === "depth_camera") {
        const cone = new THREE.ConeGeometry(L * 0.4, L, 4, 1, true); cone.rotateZ(Math.PI / 2); cone.rotateX(Math.PI / 4); cone.translate(L / 2, 0, 0);
        h = new THREE.Mesh(cone, new THREE.MeshBasicMaterial({ color: 0x66dd88, wireframe: true }));
      } else if (s.type === "lidar") {
        h = new THREE.Mesh(new THREE.RingGeometry(L * 0.9, L, 48), new THREE.MeshBasicMaterial({ color: 0x66dd88, side: THREE.DoubleSide, transparent: true, opacity: 0.5 }));
      } else {
        h = new THREE.AxesHelper(L * 0.5);
      }
      h.userData = { helper: true, sensor: s.name }; o.add(h); g.add(o); sensorObjs.push(o);
    }
  }
  applyPose();
  highlight();
  if (S.workspace) drawWorkspace();
}

function frameSize() {
  const b = S.summary?.bbox; if (!b) return 0.05;
  const d = Math.hypot(b[1][0] - b[0][0], b[1][1] - b[0][1], b[1][2] - b[0][2]);
  return Math.max(Math.min(d * 0.06, 0.15), 0.01);
}

function jointValue(j, q) {
  if (j.mimic) return (q[j.mimic.joint] ?? 0) * j.mimic.multiplier + j.mimic.offset;
  return q[j.name] ?? 0;
}
function applyPose(q = S.q, base = null) {
  for (const { motion, joint: j } of Object.values(jointGroups)) {
    const v = jointValue(j, q);
    motion.position.set(0, 0, 0); motion.quaternion.identity();
    if (j.type === "revolute" || j.type === "continuous") motion.quaternion.setFromAxisAngle(new THREE.Vector3(...j.axis), v);
    else if (j.type === "prismatic") motion.position.set(j.axis[0] * v, j.axis[1] * v, j.axis[2] * v);
  }
  if (base) { robotRoot.position.set(base[0], base[1], base[2]); robotRoot.quaternion.set(base[4], base[5], base[6], base[3]); }
  else { robotRoot.position.set(0, 0, S.model?.base === "floating" ? floatLift() : 0); robotRoot.quaternion.identity(); }
}
function floatLift() {
  // place floating robots on the ground for display
  robotRoot.position.set(0, 0, 0); robotRoot.updateMatrixWorld(true);
  const box = new THREE.Box3();
  Object.values(partMeshes).forEach((m) => box.expandByObject(m));
  return box.isEmpty() ? 0 : Math.max(0, -box.min.z);
}

// ------------------------------------------------------------------ selection
function select(sel) {
  S.sel = sel; highlight(); renderTree(); renderInspector(); renderStatus(); attachGizmo();
}
function highlight() {
  for (const m of Object.values(partMeshes)) m.material = material(m.userData.matKey);
  if (!S.sel) return;
  if (S.sel.kind === "part" && partMeshes[S.sel.id]) partMeshes[S.sel.id].material = selMat;
  if (S.sel.kind === "link") linkBy(S.sel.id)?.parts.forEach((p) => partMeshes[p.id] && (partMeshes[p.id].material = selMat));
  if (S.sel.kind === "joint") { const j = jointBy(S.sel.id); j && linkBy(j.child)?.parts.forEach((p) => partMeshes[p.id] && (partMeshes[p.id].material = selMat)); }
}
function attachGizmo() {
  tctl.detach();
  if (S.gizmo !== "translate" && S.gizmo !== "rotate") return;
  tctl.setMode(S.gizmo);
  tctl.setTranslationSnap(S.snap ? 0.005 : null); tctl.setRotationSnap(S.snap ? THREE.MathUtils.degToRad(15) : null);
  let obj = null;
  if (S.sel?.kind === "part") obj = partMeshes[S.sel.id];
  else if (S.sel?.kind === "joint") obj = jointGroups[S.sel.id]?.origin;
  else if (S.sel?.kind === "sensor") obj = sensorObjs.find((o) => o.children[0]?.userData.sensor === S.sel.id);
  if (obj) { tctl.setSpace("local"); tctl.attach(obj); }
}
function commitGizmo() {
  const obj = tctl.object; if (!obj || !S.sel) return;
  beforeEdit();
  const xyz = obj.position.toArray().map((v) => +v.toFixed(6));
  const e = new THREE.Euler().setFromQuaternion(obj.quaternion, "ZYX");
  const rpy = [e.x, e.y, e.z].map((v) => +v.toFixed(6));
  if (S.sel.kind === "part") { const [, p] = findPart(S.sel.id); if (p) p.origin = { xyz, rpy }; }
  if (S.sel.kind === "joint") { const j = jointBy(S.sel.id); if (j) j.origin = { xyz, rpy }; }
  if (S.sel.kind === "sensor") { const s = S.model.sensors.find((s) => s.name === S.sel.id); if (s) s.origin = { xyz, rpy }; }
  commit("move");
}

const ray = new THREE.Raycaster(), mouse = new THREE.Vector2();
let downAt = null;
renderer.domElement.addEventListener("pointerdown", (e) => (downAt = [e.clientX, e.clientY]));
renderer.domElement.addEventListener("pointerup", (e) => {
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4 || tctl.dragging) return;
  const r = renderer.domElement.getBoundingClientRect();
  mouse.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(mouse, camera);
  const hit = ray.intersectObjects(Object.values(partMeshes), false)[0];
  if (S.gizmo === "measure") { if (hit) measurePoint(hit.point); return; }
  if (!hit) { select(null); return; }
  const { link, part } = hit.object.userData;
  select(e.shiftKey ? { kind: "link", id: link } : e.altKey ? jointOf(link) : { kind: "part", id: part });
});
function jointOf(link) { const j = joints().find((j) => j.child === link); return j ? { kind: "joint", id: j.name } : { kind: "link", id: link }; }

// measure tool
let mPts = [];
const mGroup = new THREE.Group(); scene.add(mGroup);
function measurePoint(p) {
  mPts.push(p.clone());
  const dot = new THREE.Mesh(new THREE.SphereGeometry(frameSize() * 0.08, 12, 8), new THREE.MeshBasicMaterial({ color: 0xffb020, depthTest: false }));
  dot.position.copy(p); dot.renderOrder = 12; mGroup.add(dot);
  if (mPts.length === 2) {
    const [a, b] = mPts;
    const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([a, b]), new THREE.LineBasicMaterial({ color: 0xffb020, depthTest: false }));
    line.renderOrder = 12; mGroup.add(line);
    const d = b.clone().sub(a);
    $("#measureOut").hidden = false;
    $("#measureOut").innerHTML = `<b>${(d.length() * 1000).toFixed(2)} mm</b><br><small>Δx ${(d.x * 1000).toFixed(1)} · Δy ${(d.y * 1000).toFixed(1)} · Δz ${(d.z * 1000).toFixed(1)} mm</small>`;
    mPts = [];
  } else if (mGroup.children.length > 3) { mGroup.clear(); mGroup.add(dot); }
}

// ------------------------------------------------------------------ views
function modelBox() {
  const box = new THREE.Box3(); robotRoot.updateMatrixWorld(true);
  Object.values(partMeshes).forEach((m) => box.expandByObject(m));
  if (box.isEmpty()) box.set(new THREE.Vector3(-0.2, -0.2, 0), new THREE.Vector3(0.2, 0.2, 0.4));
  return box;
}
function fitView(dir) {
  const box = modelBox(), c = box.getCenter(new THREE.Vector3()), r = Math.max(box.getSize(new THREE.Vector3()).length() / 2, 0.05);
  const d = dir || camera.position.clone().sub(orbit.target).normalize();
  const dist = r / Math.sin(THREE.MathUtils.degToRad(camera.fov / 2)) * 1.05;
  orbit.target.copy(c); camera.position.copy(c.clone().add(d.multiplyScalar(dist)));
  camera.near = dist / 200; camera.far = dist * 50; camera.updateProjectionMatrix();
  const s = Math.max(r * 4, 1); sun.position.set(c.x + s, c.y - s * 1.5, c.z + s * 2.5); sun.target.position.copy(c);
  const sc = sun.shadow.camera; sc.left = sc.bottom = -r * 2; sc.right = sc.top = r * 2; sc.near = 0.01; sc.far = s * 8; sc.updateProjectionMatrix();
  // scale the floor grid to the robot (1 cm cells for small robots, 10 cm for large)
  grid.scale.setScalar(r < 0.3 ? 0.1 : r < 3 ? 1 : 10);
}
const VIEWS = { iso: [1, -1, 0.75], front: [1, 0, 0.0001], right: [0, -1, 0.0001], top: [0.0001, -0.0001, 1] };
$$("[data-view]").forEach((b) => b.onclick = () => b.dataset.view === "fit" ? fitView() : fitView(new THREE.Vector3(...VIEWS[b.dataset.view]).normalize()));

// ------------------------------------------------------------------ tree
function renderTree() {
  const el = $("#tree"); if (!S.model) { el.innerHTML = ""; return; }
  const sel = S.sel || {};
  const out = [];
  const isSel = (k, id) => sel.kind === k && sel.id === id ? " sel" : "";
  out.push(`<div class="node${!S.sel ? " sel" : ""}" data-k="model"><span class="k">◆</span><b>${esc(S.model.name)}</b><span class="ty">${S.model.base} base</span></div>`);
  const kids = {}; joints().forEach((j) => (kids[j.parent] ||= []).push(j));
  const walk = (ln, depth, viaJoint) => {
    const pad = `style="padding-left:${8 + depth * 14}px"`;
    if (viaJoint) {
      const j = viaJoint;
      out.push(`<div class="node joint${isSel("joint", j.name)}" ${pad} data-k="joint" data-id="${esc(j.name)}"><span class="k">${j.type === "fixed" ? "▪" : j.type === "prismatic" ? "⇕" : "↻"}</span>${esc(j.name)}<span class="ty">${j.type}</span></div>`);
      depth++;
    }
    const p2 = `style="padding-left:${8 + depth * 14}px"`;
    const l = linkBy(ln); if (!l) return;
    out.push(`<div class="node${isSel("link", ln)}" ${p2} data-k="link" data-id="${esc(ln)}"><span class="k">▣</span>${esc(ln)}<span class="ty">${l.parts.length} parts</span></div>`);
    const p3 = `style="padding-left:${22 + depth * 14}px"`;
    for (const p of l.parts) out.push(`<div class="node${isSel("part", p.id)}" ${p3} data-k="part" data-id="${esc(p.id)}"><span class="k">·</span>${esc(p.label || p.id)}<span class="ty">${p.type}</span></div>`);
    for (const s of (S.model.sensors || []).filter((s) => s.link === ln))
      out.push(`<div class="node sensor${isSel("sensor", s.name)}" ${p3} data-k="sensor" data-id="${esc(s.name)}"><span class="k">◉</span>${esc(s.name)}<span class="ty">${s.type}</span></div>`);
    for (const j of kids[ln] || []) walk(j.child, depth + 1, j);
  };
  const root = rootLink(); if (root) walk(root, 0, null);
  const seen = new Set(); joints().forEach((j) => seen.add(j.child));
  links().filter((l) => l.name !== root && !seen.has(l.name)).forEach((l) => walk(l.name, 0, null));
  el.innerHTML = out.join("");
  $$(".node", el).forEach((n) => n.onclick = () => select(n.dataset.k === "model" ? null : { kind: n.dataset.k, id: n.dataset.id }));
  $(".node.sel", el)?.scrollIntoView({ block: "nearest" });
}

// ------------------------------------------------------------------ inspector
const mm = (v) => +(v * 1000).toFixed(3);
const fromMM = (v) => +(parseFloat(v) / 1000).toFixed(7);
function field(label, html) { return `<div class="f"><label>${label}</label>${html}</div>`; }
function num(name, v, step = "any", extra = "") { return `<input type="number" step="${step}" data-n="${name}" value="${v}" ${extra}>`; }
function trip(prefix, vals, step = "any") { return `<div class="trip">${vals.map((v, i) => num(`${prefix}.${i}`, v, step)).join("")}</div>`; }
function matSelect(name, value, allowNone = false) {
  const keys = Object.keys(S.catalog.materials);
  return `<select data-n="${name}">${allowNone ? `<option value="">(link material)</option>` : ""}${keys.map((k) => `<option ${k === value ? "selected" : ""}>${k}</option>`).join("")}</select>`;
}
function originFields(o) {
  return field("Position x y z (mm)", trip("o.xyz", o.xyz.map(mm))) + field("Rotation roll pitch yaw (deg)", trip("o.rpy", o.rpy.map((v) => +(v * DEG).toFixed(3))));
}
function readOrigin(root, o) {
  for (let i = 0; i < 3; i++) {
    const x = $(`[data-n="o.xyz.${i}"]`, root), r = $(`[data-n="o.rpy.${i}"]`, root);
    if (x) o.xyz[i] = fromMM(x.value || 0);
    if (r) o.rpy[i] = +(parseFloat(r.value || 0) / DEG).toFixed(7);
  }
}

function paramField(def, val) {
  const n = "p." + def.name, lab = def.label + (def.kind === "length" || def.kind.startsWith("vec") ? " (mm)" : def.unit === "deg" ? " (°)" : "");
  switch (def.kind) {
    case "length": return field(lab, num(n, mm(val ?? def.default)));
    case "vec3": { const v = val ?? def.default; return field(lab, `<div class="trip">${[0, 1, 2].map((i) => num(`${n}.${i}`, mm(v[i] ?? 0))).join("")}</div>`); }
    case "vec2": { const v = val ?? def.default; return field(lab, `<div class="duo">${[0, 1].map((i) => num(`${n}.${i}`, mm(v[i] ?? 0))).join("")}</div>`); }
    case "int": return field(lab, num(n, val ?? def.default, 1));
    case "float": return field(def.unit === "m" ? def.label + " (mm)" : lab, num(n, def.unit === "m" ? mm(val ?? def.default) : (val ?? def.default)));
    case "bool": return field(lab, `<input type="checkbox" data-n="${n}" ${(val ?? def.default) ? "checked" : ""}>`);
    case "choice": return field(lab, `<select data-n="${n}">${def.options.map((o) => `<option ${o === (val ?? def.default) ? "selected" : ""}>${o}</option>`).join("")}</select>`);
    default: return field(def.label + " (metres, JSON)", `<textarea rows="3" data-n="${n}">${esc(JSON.stringify(val ?? def.default))}</textarea>`);
  }
}
function readParams(root, type, params) {
  for (const def of S.cat[type].params) {
    const n = "p." + def.name;
    if (def.kind === "length") params[def.name] = fromMM($(`[data-n="${n}"]`, root).value);
    else if (def.kind === "vec3" || def.kind === "vec2") params[def.name] = [0, 1, 2].slice(0, def.kind === "vec3" ? 3 : 2).map((i) => fromMM($(`[data-n="${n}.${i}"]`, root).value));
    else if (def.kind === "int") params[def.name] = parseInt($(`[data-n="${n}"]`, root).value, 10);
    else if (def.kind === "float") { const v = parseFloat($(`[data-n="${n}"]`, root).value); params[def.name] = def.unit === "m" ? v / 1000 : v; }
    else if (def.kind === "bool") params[def.name] = $(`[data-n="${n}"]`, root).checked;
    else if (def.kind === "choice") params[def.name] = $(`[data-n="${n}"]`, root).value;
    else { try { params[def.name] = JSON.parse($(`[data-n="${n}"]`, root).value); } catch { toast(`${def.label}: invalid JSON`, true); } }
  }
}
function bindInputs(root, onChange) {
  $$("input, select, textarea", root).forEach((el) => el.addEventListener("change", () => { beforeEdit(); onChange(el); commit(); }));
}

function renderInspector() {
  const el = $("#inspector");
  if (!S.model) { el.innerHTML = ""; return; }
  const sel = S.sel;
  if (!sel) return inspModel(el);
  if (sel.kind === "part") return inspPart(el);
  if (sel.kind === "link") return inspLink(el);
  if (sel.kind === "joint") return inspJoint(el);
  if (sel.kind === "sensor") return inspSensor(el);
}

function inspModel(el) {
  const s = S.summary;
  el.innerHTML = `<div class="insp-h">Robot</div>
    ${field("Name", `<input data-n="name" value="${esc(S.model.name)}">`)}
    ${field("Description", `<textarea rows="2" data-n="description">${esc(S.model.description || "")}</textarea>`)}
    ${field("Base", `<select data-n="base"><option ${S.model.base === "fixed" ? "selected" : ""} value="fixed">Fixed (bolted to world)</option><option ${S.model.base === "floating" ? "selected" : ""} value="floating">Floating (mobile / legged / aerial)</option></select>`)}
    ${s ? `<div class="sec">Mass properties</div><div class="kv">
      <span>Total mass</span><span>${s.total_mass.toFixed(3)} kg</span>
      <span>Centre of mass</span><span>${s.com.map((v) => (v * 1000).toFixed(1)).join(", ")} mm</span>
      <span>Size</span><span>${[0, 1, 2].map((i) => ((s.bbox[1][i] - s.bbox[0][i]) * 1000).toFixed(0)).join(" × ")} mm</span>
      <span>Degrees of freedom</span><span>${s.dof}</span><span>Links / parts</span><span>${links().length} / ${s.parts}</span></div>` : ""}
    <p class="hint">Click a part in the viewport to edit it. Shift+click selects its link, Alt+click its joint. W move · E rotate · Q select · F fit.</p>`;
  bindInputs(el, (i) => { S.model[i.dataset.n] = i.value; });
}

function inspPart(el) {
  const [l, p] = findPart(S.sel.id); if (!p) return select(null);
  const def = S.cat[p.type];
  const geoWarn = S.issues.filter((i) => i.where.endsWith("/" + p.id)).map((i) => `<div class="issue ${i.level}">${esc(i.message)}</div>`).join("");
  el.innerHTML = `<div class="insp-h">${esc(def?.label || p.type)} <small>in ${esc(l.name)}</small></div>
    <p class="hint" style="margin-top:0">${esc(def?.description || "")}</p>${geoWarn}
    ${field("Id", `<input data-n="id" value="${esc(p.id)}">`)}
    ${field("Label", `<input data-n="label" value="${esc(p.label || "")}">`)}
    ${field("Type", `<select data-n="type">${Object.keys(S.cat).map((t) => `<option ${t === p.type ? "selected" : ""}>${t}</option>`).join("")}</select>`)}
    <div class="sec">Parameters</div>
    ${(def?.params || []).map((d) => paramField(d, p.params[d.name])).join("")}
    <div class="sec">Placement (in link frame)</div>${originFields(p.origin)}
    <div class="sec">Physical</div>
    ${field("Material", matSelect("material", p.material || "", true))}
    <div class="duo">${field("Mass override (kg)", `<input type="number" step="any" data-n="mass" value="${p.mass ?? ""}" placeholder="from CAD">`)}
      ${field("Friction", `<input type="number" step="any" data-n="friction" value="${p.friction ?? ""}" placeholder="1.0">`)}</div>
    ${field("Collision", `<select data-n="collision">${["auto", "primitive", "box", "mesh", "none"].map((c) => `<option ${c === p.collision ? "selected" : ""}>${c}</option>`).join("")}</select>`)}
    ${field("CAD operations (JSON: fillet, chamfer, holes, shell, cut, add, arrays)", `<textarea rows="3" data-n="ops">${esc(JSON.stringify(p.ops || []))}</textarea>`)}
    <div class="btns"><button data-b="dup">Duplicate</button><button data-b="mirror">Mirror copy (Y)</button><button data-b="step">STEP</button><button data-b="del" class="danger">Delete</button></div>`;
  bindInputs(el, (i) => {
    const n = i.dataset.n;
    if (n === "id") { const nid = i.value.trim().replace(/\W+/g, "_"); if (nid && !allPartIds().has(nid)) { S.sel.id = nid; p.id = nid; } }
    else if (n === "label") p.label = i.value;
    else if (n === "type") { p.type = i.value; p.params = clone(S.catalog.defaults[i.value]); }
    else if (n.startsWith("p.")) readParams(el, p.type, p.params);
    else if (n.startsWith("o.")) readOrigin(el, p.origin);
    else if (n === "material") p.material = i.value || null;
    else if (n === "mass") { if (i.value === "") delete p.mass; else p.mass = parseFloat(i.value); }
    else if (n === "friction") { if (i.value === "") delete p.friction; else p.friction = parseFloat(i.value); }
    else if (n === "collision") p.collision = i.value;
    else if (n === "ops") { try { p.ops = JSON.parse(i.value || "[]"); } catch { toast("Operations: invalid JSON", true); } }
  });
  $('[data-b="dup"]', el).onclick = () => { beforeEdit(); const c = clone(p); c.id = uniq(p.id, allPartIds()); c.origin.xyz[0] += 0.02; l.parts.push(c); commit(); select({ kind: "part", id: c.id }); };
  $('[data-b="mirror"]', el).onclick = () => { beforeEdit(); const c = clone(p); c.id = uniq(p.id + "_m", allPartIds()); c.origin.xyz[1] *= -1; c.origin.rpy[0] *= -1; c.origin.rpy[2] *= -1; l.parts.push(c); commit(); select({ kind: "part", id: c.id }); };
  $('[data-b="del"]', el).onclick = () => { beforeEdit(); l.parts = l.parts.filter((x) => x !== p); commit(); select({ kind: "link", id: l.name }); };
  $('[data-b="step"]', el).onclick = () => download("/api/part/step", { part: p }, p.id + ".step");
}

function inspLink(el) {
  const l = linkBy(S.sel.id); if (!l) return select(null);
  const li = S.summary?.links.find((x) => x.name === l.name);
  const parent = joints().find((j) => j.child === l.name);
  el.innerHTML = `<div class="insp-h">Link <small>${parent ? "child of " + esc(parent.parent) : "root"}</small></div>
    ${field("Name", `<input data-n="name" value="${esc(l.name)}">`)}
    ${field("Default material", matSelect("material", l.material))}
    ${li ? `<div class="sec">Inertial (${li.source})</div><div class="kv"><span>Mass</span><span>${li.mass.toFixed(4)} kg</span>
      <span>COM</span><span>${li.com.map((v) => (v * 1000).toFixed(2)).join(", ")} mm</span>
      <span>Ixx Iyy Izz</span><span>${li.inertia.slice(0, 3).map((v) => v.toExponential(3)).join(", ")}</span>
      <span>Ixy Ixz Iyz</span><span>${li.inertia.slice(3).map((v) => v.toExponential(2)).join(", ")}</span></div>` : ""}
    ${field("Manual inertial override (JSON {mass, com, inertia[6]}; empty = from CAD)", `<textarea rows="2" data-n="inertial">${l.inertial ? esc(JSON.stringify(l.inertial)) : ""}</textarea>`)}
    <div class="sec">Add part</div>
    <div class="row"><select id="addType" class="grow">${Object.values(S.cat).map((c) => `<option value="${c.type}">${esc(c.category)} · ${esc(c.label)}</option>`).join("")}</select><button id="addPartBtn">Add</button></div>
    <div class="btns"><button data-b="child">+ Child link</button>${parent ? `<button data-b="joint">Edit joint</button>` : ""}<button data-b="del" class="danger">Delete link + subtree</button></div>`;
  bindInputs(el, (i) => {
    const n = i.dataset.n;
    if (n === "name") renameLink(l, i.value.trim().replace(/\W+/g, "_"));
    else if (n === "material") l.material = i.value;
    else if (n === "inertial") { if (!i.value.trim()) l.inertial = null; else try { l.inertial = JSON.parse(i.value); } catch { toast("Inertial: invalid JSON", true); } }
  });
  $("#addPartBtn").onclick = () => addPart($("#addType").value, l.name);
  $('[data-b="child"]', el).onclick = () => addChildLink(l.name);
  if (parent) $('[data-b="joint"]', el).onclick = () => select({ kind: "joint", id: parent.name });
  $('[data-b="del"]', el).onclick = () => deleteLink(l.name);
}
function renameLink(l, nn) {
  if (!nn || nn === l.name || allNames().has(nn)) return;
  joints().forEach((j) => { if (j.parent === l.name) j.parent = nn; if (j.child === l.name) j.child = nn; });
  (S.model.sensors || []).forEach((s) => { if (s.link === l.name) s.link = nn; });
  l.name = nn; S.sel = { kind: "link", id: nn };
}
function deleteLink(name) {
  if (name === rootLink()) return toast("The root link cannot be deleted.", true);
  beforeEdit();
  const kill = new Set([name]); let grow = true;
  while (grow) { grow = false; joints().forEach((j) => { if (kill.has(j.parent) && !kill.has(j.child)) { kill.add(j.child); grow = true; } }); }
  S.model.links = links().filter((l) => !kill.has(l.name));
  S.model.joints = joints().filter((j) => !kill.has(j.child));
  S.model.sensors = (S.model.sensors || []).filter((s) => !kill.has(s.link));
  commit(); select(null);
}
function addChildLink(parent) {
  beforeEdit();
  const n = uniq("link", allNames()), jn = uniq("joint", new Set([...allNames(), n]));
  S.model.links.push({ name: n, material: linkBy(parent)?.material || "aluminum_6061", parts: [{ id: uniq(n + "_body", allPartIds()), type: "cylinder", params: { radius: 0.02, length: 0.1 }, origin: { xyz: [0, 0, 0.05], rpy: [0, 0, 0] }, collision: "auto" }] });
  S.model.joints.push({ name: jn, type: "revolute", parent, child: n, origin: { xyz: [0, 0, 0.1], rpy: [0, 0, 0] }, axis: [0, 0, 1], limits: { lower: -Math.PI, upper: Math.PI, effort: 10, velocity: 2 }, actuator: { kind: "position" } });
  commit(); select({ kind: "joint", id: jn });
}
function addPart(type, linkName) {
  if (!S.model) return;
  linkName = linkName || (S.sel?.kind === "link" ? S.sel.id : S.sel?.kind === "part" ? findPart(S.sel.id)[0]?.name : S.sel?.kind === "joint" ? jointBy(S.sel.id)?.child : rootLink());
  const l = linkBy(linkName); if (!l) return toast("Select a link first", true);
  beforeEdit();
  const id = uniq(`${l.name}_${type}`, allPartIds());
  l.parts.push({ id, type, params: clone(S.catalog.defaults[type]), origin: { xyz: [0, 0, 0], rpy: [0, 0, 0] }, collision: "auto" });
  commit(); select({ kind: "part", id });
}

function inspJoint(el) {
  const j = jointBy(S.sel.id); if (!j) return select(null);
  const ang = j.type !== "prismatic";
  const conv = (v) => ang ? +(v * DEG).toFixed(3) : mm(v);
  const back = (v) => ang ? parseFloat(v) / DEG : parseFloat(v) / 1000;
  const lnames = links().map((l) => l.name);
  const others = joints().filter((x) => x.name !== j.name && x.type !== "fixed").map((x) => x.name);
  el.innerHTML = `<div class="insp-h">Joint <small>${esc(j.parent)} → ${esc(j.child)}</small></div>
    ${field("Name", `<input data-n="name" value="${esc(j.name)}">`)}
    ${field("Type", `<select data-n="type">${["revolute", "continuous", "prismatic", "fixed"].map((t) => `<option ${t === j.type ? "selected" : ""}>${t}</option>`).join("")}</select>`)}
    <div class="duo">${field("Parent", `<select data-n="parent">${lnames.map((n) => `<option ${n === j.parent ? "selected" : ""}>${n}</option>`).join("")}</select>`)}
    ${field("Child", `<select data-n="child">${lnames.map((n) => `<option ${n === j.child ? "selected" : ""}>${n}</option>`).join("")}</select>`)}</div>
    <div class="sec">Frame (in parent link)</div>${originFields(j.origin)}
    ${j.type !== "fixed" ? `
    ${field("Axis x y z", trip("axis", j.axis, "any"))}
    <div class="sec">Limits</div>
    ${j.type !== "continuous" ? `<div class="duo">${field(`Lower (${ang ? "°" : "mm"})`, num("lower", conv(j.limits.lower)))}${field(`Upper (${ang ? "°" : "mm"})`, num("upper", conv(j.limits.upper)))}</div>` : ""}
    <div class="duo">${field(`Effort (${ang ? "N·m" : "N"})`, num("effort", j.limits.effort))}${field(`Velocity (${ang ? "rad/s" : "m/s"})`, num("velocity", j.limits.velocity))}</div>
    <div class="duo">${field("Damping", num("damping", j.dynamics?.damping ?? 0.05))}${field("Friction", num("jfriction", j.dynamics?.friction ?? 0))}</div>
    <div class="sec">Drive</div>
    ${field("Actuator", `<select data-n="act">${["position", "velocity", "motor", "none"].map((k) => `<option ${k === (j.actuator?.kind || "none") ? "selected" : ""}>${k}</option>`).join("")}</select>`)}
    ${field("Mimic (follows another joint)", `<select data-n="mimic"><option value="">— independent —</option>${others.map((n) => `<option ${n === j.mimic?.joint ? "selected" : ""}>${n}</option>`).join("")}</select>`)}
    ${j.mimic ? `<div class="duo">${field("Multiplier", num("mmul", j.mimic.multiplier))}${field("Offset", num("moff", j.mimic.offset))}</div>` : ""}` : ""}
    <div class="btns"><button data-b="child">Select child link</button><button data-b="del" class="danger">Delete child link</button></div>`;
  bindInputs(el, (i) => {
    const n = i.dataset.n;
    if (n === "name") { const nn = i.value.trim().replace(/\W+/g, "_"); if (nn && !allNames().has(nn)) { joints().forEach((x) => x.mimic?.joint === j.name && (x.mimic.joint = nn)); if (j.name in S.q) { S.q[nn] = S.q[j.name]; delete S.q[j.name]; } j.name = nn; S.sel.id = nn; } }
    else if (n === "type") { j.type = i.value; if (i.value === "fixed") j.actuator = null; else if (!j.actuator) j.actuator = { kind: "position" }; }
    else if (n === "parent" || n === "child") j[n] = i.value;
    else if (n.startsWith("o.")) readOrigin(el, j.origin);
    else if (n.startsWith("axis")) j.axis = [0, 1, 2].map((k) => parseFloat($(`[data-n="axis.${k}"]`, el).value) || 0);
    else if (n === "lower" || n === "upper") j.limits[n] = back(i.value);
    else if (n === "effort" || n === "velocity") j.limits[n] = parseFloat(i.value);
    else if (n === "damping") (j.dynamics ||= {}).damping = parseFloat(i.value);
    else if (n === "jfriction") (j.dynamics ||= {}).friction = parseFloat(i.value);
    else if (n === "act") j.actuator = i.value === "none" ? null : { ...(j.actuator || {}), kind: i.value };
    else if (n === "mimic") { j.mimic = i.value ? { joint: i.value, multiplier: 1, offset: 0 } : null; if (j.mimic) j.actuator = null; }
    else if (n === "mmul") j.mimic.multiplier = parseFloat(i.value);
    else if (n === "moff") j.mimic.offset = parseFloat(i.value);
  });
  $('[data-b="child"]', el).onclick = () => select({ kind: "link", id: j.child });
  $('[data-b="del"]', el).onclick = () => deleteLink(j.child);
}

function inspSensor(el) {
  const s = (S.model.sensors || []).find((x) => x.name === S.sel.id); if (!s) return select(null);
  el.innerHTML = `<div class="insp-h">Sensor</div>
    ${field("Name", `<input data-n="name" value="${esc(s.name)}">`)}
    ${field("Type", `<select data-n="type">${S.catalog.sensor_types.map((t) => `<option ${t === s.type ? "selected" : ""}>${t}</option>`).join("")}</select>`)}
    ${field("Mounted on link", `<select data-n="link">${links().map((l) => `<option ${l.name === s.link ? "selected" : ""}>${l.name}</option>`).join("")}</select>`)}
    <div class="sec">Placement (sensor looks along +X)</div>${originFields(s.origin)}
    ${field("Parameters (JSON: width, height, hfov, samples, range, rate…)", `<textarea rows="3" data-n="params">${esc(JSON.stringify(s.params || {}))}</textarea>`)}
    <div class="btns"><button data-b="del" class="danger">Delete sensor</button></div>`;
  bindInputs(el, (i) => {
    const n = i.dataset.n;
    if (n === "name") { const nn = i.value.trim().replace(/\W+/g, "_"); if (nn && !allNames().has(nn)) { s.name = nn; S.sel.id = nn; } }
    else if (n === "type" || n === "link") s[n] = i.value;
    else if (n.startsWith("o.")) readOrigin(el, s.origin);
    else if (n === "params") { try { s.params = JSON.parse(i.value || "{}"); } catch { toast("Invalid JSON", true); } }
  });
  $('[data-b="del"]', el).onclick = () => { beforeEdit(); S.model.sensors = S.model.sensors.filter((x) => x !== s); commit(); select(null); };
}

$("#addLink").onclick = () => { if (!S.model) return; const l = S.sel?.kind === "link" ? S.sel.id : S.sel?.kind === "part" ? findPart(S.sel.id)[0]?.name : S.sel?.kind === "joint" ? jointBy(S.sel.id)?.child : rootLink(); addChildLink(l); };
$("#addSensor").onclick = () => {
  if (!S.model) return;
  const l = S.sel?.kind === "link" ? S.sel.id : S.sel?.kind === "part" ? findPart(S.sel.id)[0]?.name : rootLink();
  beforeEdit(); S.model.sensors ||= [];
  const n = uniq("camera", allNames());
  S.model.sensors.push({ name: n, type: "camera", link: l, origin: { xyz: [0, 0, 0.05], rpy: [0, 0, 0] }, params: {} });
  commit(); select({ kind: "sensor", id: n });
};

// ------------------------------------------------------------------ joints panel
function movable() { return joints().filter((j) => j.type !== "fixed"); }
function renderSliders() {
  const el = $("#sliders");
  el.innerHTML = movable().map((j) => {
    const pr = j.type === "prismatic", cont = j.type === "continuous";
    const lo = cont ? -Math.PI : j.limits.lower, hi = cont ? Math.PI : j.limits.upper;
    const v = jointValue(j, S.q);
    return `<div class="sl${j.mimic ? " mimic" : ""}" title="${esc(j.name)}"><span>${esc(j.name)}</span>
      <input type="range" min="${lo}" max="${hi}" step="${(hi - lo) / 1000}" value="${v}" data-j="${esc(j.name)}" ${j.mimic ? "disabled" : ""}>
      <span class="v" data-v="${esc(j.name)}">${pr ? (v * 1000).toFixed(1) + " mm" : (v * DEG).toFixed(1) + "°"}</span></div>`;
  }).join("") || `<p class="hint">No movable joints. Add a link with a revolute or prismatic joint.</p>`;
  $$("input[data-j]", el).forEach((r) => r.oninput = () => { S.q[r.dataset.j] = parseFloat(r.value); S.anim = false; applyPose(); updateSliderLabels(); });
}
function updateSliderLabels() {
  for (const j of movable()) {
    const v = jointValue(j, S.q), lab = $(`[data-v="${CSS.escape(j.name)}"]`), r = $(`input[data-j="${CSS.escape(j.name)}"]`);
    if (lab) lab.textContent = j.type === "prismatic" ? (v * 1000).toFixed(1) + " mm" : (v * DEG).toFixed(1) + "°";
    if (r && document.activeElement !== r) r.value = v;
  }
}
$("#qZero").onclick = () => { S.q = {}; S.anim = false; applyPose(); updateSliderLabels(); };
$("#qRandom").onclick = () => { S.anim = false; for (const j of movable()) if (!j.mimic) { const lo = j.type === "continuous" ? -Math.PI : j.limits.lower, hi = j.type === "continuous" ? Math.PI : j.limits.upper; S.q[j.name] = lo + Math.random() * (hi - lo); } applyPose(); updateSliderLabels(); };
$("#qAnimate").onclick = () => { S.anim = !S.anim; S.animT0 = performance.now(); };
function tickAnimate() {
  if (!S.anim || S.playback) return;
  const t = (performance.now() - S.animT0) / 1000;
  movable().forEach((j, k) => {
    if (j.mimic) return;
    if (j.type === "continuous") { S.q[j.name] = (t * 2) % (2 * Math.PI) - Math.PI; return; }
    const mid = (j.limits.lower + j.limits.upper) / 2, amp = (j.limits.upper - j.limits.lower) / 2 * 0.7;
    S.q[j.name] = mid + amp * Math.sin(t * 0.9 + k * 0.8);
  });
  applyPose(); updateSliderLabels();
}

// workspace cloud
$("#wsBtn").onclick = async () => {
  if (S.workspace) { S.workspace = null; overlay.clear(); $("#wsBtn").textContent = "Show workspace"; return; }
  $("#wsBtn").disabled = true; $("#wsBtn").textContent = "Sampling…";
  try { S.workspace = await api("/api/workspace", { model: S.model, samples: 2500 }); drawWorkspace(); $("#wsBtn").textContent = "Hide workspace"; }
  catch (e) { toast(e.message, true); $("#wsBtn").textContent = "Show workspace"; }
  $("#wsBtn").disabled = false;
};
function drawWorkspace() {
  overlay.clear();
  const pts = Object.values(S.workspace.points || {});
  const colors = [0x3d8bfd, 0xff7a33, 0x3fb950, 0xd29922, 0xbc8cff, 0xff5fa2];
  let msg = [];
  pts.forEach((w, i) => {
    const g = new THREE.BufferGeometry(); g.setAttribute("position", new THREE.Float32BufferAttribute(w.points.flat(), 3));
    const p = new THREE.Points(g, new THREE.PointsMaterial({ color: colors[i % colors.length], size: frameSize() * 0.06, transparent: true, opacity: 0.55 }));
    overlay.add(p); msg.push(`${Object.keys(S.workspace.points)[i]}: max reach ${(w.max_reach * 1000).toFixed(0)} mm`);
  });
  overlay.position.copy(robotRoot.position);
  if (msg.length) toast(msg.slice(0, 4).join(" · "), false, 6000);
}

// ------------------------------------------------------------------ simulation
$("#simCheck").onclick = async () => {
  const b = $("#simCheck"); b.disabled = true; b.textContent = "Running MuJoCo…";
  try { renderReport(await api("/api/check", { model: S.model })); }
  catch (e) { toast(e.message, true); }
  b.disabled = false; b.textContent = "Run physics check";
};
function renderReport(r) {
  const ic = { ok: "✔", warning: "▲", error: "✖" };
  let h = r.items.map((i) => `<div class="issue ${i.level}"><b>${ic[i.level] || "•"}</b>${esc(i.title)}${i.detail ? `<br><small>${esc(i.detail)}</small>` : ""}</div>`).join("");
  if (r.torques?.length) {
    h += `<table class="t"><tr><th>Joint</th><th>Worst gravity load</th><th>Rated</th><th>Use</th></tr>` + r.torques.map((t) => {
      const pct = Math.min(t.ratio * 100, 100), c = t.ratio > 1 ? "e" : t.ratio > 0.7 ? "w" : "";
      return `<tr><td>${esc(t.joint)}</td><td>${t.required.toFixed(2)} ${t.unit}</td><td>${t.rated.toFixed(2)}</td><td><div class="bar"><i class="${c}" style="width:${pct}%"></i></div>${(t.ratio * 100).toFixed(0)}%</td></tr>`;
    }).join("") + "</table>";
  }
  $("#simReport").innerHTML = h;
}
async function runSim(mode) {
  const btn = mode === "hold" ? $("#simHold") : $("#simSweep"); btn.disabled = true;
  try {
    const r = await api("/api/simulate", { model: S.model, mode, duration: mode === "hold" ? 4 : 8, fps: 30, q: S.q });
    if (r.error && !r.frames?.length) throw new Error(r.error);
    if (r.error) toast(r.error, true);
    S.playback = { frames: r.frames, fps: r.fps, i: 0, t0: performance.now(), playing: true };
    $("#playRow").hidden = false; $("#playT").max = r.frames.length - 1; $("#playBtn").textContent = "⏸";
    S.anim = false;
  } catch (e) { toast("Simulation failed: " + e.message, true, 7000); }
  btn.disabled = false;
}
$("#simHold").onclick = () => runSim("hold");
$("#simSweep").onclick = () => runSim("sweep");
$("#playBtn").onclick = () => { const p = S.playback; if (!p) return; p.playing = !p.playing; p.t0 = performance.now() - p.i / p.fps * 1000; $("#playBtn").textContent = p.playing ? "⏸" : "▶"; };
$("#playT").oninput = (e) => { const p = S.playback; if (!p) return; p.playing = false; $("#playBtn").textContent = "▶"; p.i = +e.target.value; showFrame(); };
$("#playStop").onclick = () => { S.playback = null; $("#playRow").hidden = true; applyPose(); };
function tickPlayback() {
  const p = S.playback; if (!p || !p.playing) return;
  p.i = Math.floor((performance.now() - p.t0) / 1000 * p.fps);
  if (p.i >= p.frames.length) { p.i = 0; p.t0 = performance.now(); }
  showFrame();
}
function showFrame() {
  const p = S.playback, f = p.frames[p.i]; if (!f) return;
  applyPose(f.q, f.base || null);
  $("#playT").value = p.i; $("#playLbl").textContent = f.t.toFixed(2) + " s";
}
$("#sizeBtn").onclick = async () => {
  try {
    const r = await api("/api/size_actuators", { model: S.model, payload: parseFloat($("#payload").value) || 0, safety: 2 });
    setModel(r.model); toast("Motors sized for worst-case gravity load ×2, and to reach top speed in 0.25 s.");
  } catch (e) { toast(e.message, true, 6000); }
};

// ------------------------------------------------------------------ issues / code / status
function renderIssues() {
  const n = S.issues.filter((i) => i.level === "error").length, w = S.issues.filter((i) => i.level === "warning").length;
  $("#issueCount").textContent = n + w ? `${n ? n + "✖ " : ""}${w ? w + "▲" : ""}` : "";
  $("#issues").innerHTML = S.issues.length ? S.issues.map((i) => `<div class="issue ${i.level}" data-w="${esc(i.where)}"><b>${esc(i.where)}</b>${esc(i.message)}</div>`).join("") : `<div class="issue ok">No problems found.</div>`;
  $$("#issues .issue[data-w]").forEach((d) => d.onclick = () => {
    const w = d.dataset.w; const pid = w.split("/")[1];
    if (pid && findPart(pid)[1]) select({ kind: "part", id: pid }); else if (linkBy(w)) select({ kind: "link", id: w }); else if (jointBy(w)) select({ kind: "joint", id: w });
  });
}
let codeFmt = "urdf";
async function renderCode() { try { $("#code").textContent = await api("/api/export/text/" + codeFmt, { model: S.model }); } catch (e) { $("#code").textContent = e.message; } }
$$("#codeFmt button").forEach((b) => b.onclick = () => { $$("#codeFmt button").forEach((x) => x.classList.toggle("on", x === b)); codeFmt = b.dataset.f; renderCode(); });
$("#codeCopy").onclick = () => navigator.clipboard.writeText($("#code").textContent).then(() => toast("Copied"));
function renderStatus() {
  const s = S.summary;
  $("#stModel").textContent = s ? `${S.model.name} · ${s.total_mass.toFixed(2)} kg · ${s.dof} DOF · ${links().length} links · ${s.parts} parts` : "";
  const sel = S.sel; let t = "Nothing selected";
  if (sel?.kind === "part") { const [l, p] = findPart(sel.id); t = p ? `Part ${p.label || p.id} (${p.type}) in ${l.name}` : t; }
  else if (sel) t = `${sel.kind[0].toUpperCase() + sel.kind.slice(1)} ${sel.id}`;
  $("#stSel").textContent = t;
}

// ------------------------------------------------------------------ tabs + toolbar
$$(".tabs").forEach((nav) => $$("button[data-tab]", nav).forEach((b) => b.onclick = () => {
  $$("button[data-tab]", nav).forEach((x) => x.classList.toggle("on", x === b));
  const sec = nav.parentElement;
  $$(":scope > .tab", sec).forEach((t) => t.classList.toggle("on", t.id === "tab-" + b.dataset.tab));
  if (b.dataset.tab === "code") renderCode();
  if (nav.dataset.tabs === "bottom") $("#bottom").classList.remove("min");
}));
$("#bottomToggle").onclick = () => { $("#bottom").classList.toggle("min"); $("#bottomToggle").textContent = $("#bottom").classList.contains("min") ? "▴" : "▾"; };
$$("#gizmo button").forEach((b) => b.onclick = () => setGizmo(b.dataset.g));
function setGizmo(g) {
  S.gizmo = g; $$("#gizmo button").forEach((x) => x.classList.toggle("on", x.dataset.g === g));
  if (g !== "measure") { mGroup.clear(); mPts = []; $("#measureOut").hidden = true; }
  attachGizmo();
}
$("#snapBtn").onclick = () => { S.snap = !S.snap; $("#snapBtn").classList.toggle("on", S.snap); attachGizmo(); };
["viewMode", "showFrames", "showAxes", "showCom", "showCol", "showSensors"].forEach((id) => $("#" + id).onchange = () => { if (id === "viewMode") matCache.clear(); rebuildScene(); });

$$("[data-act]").forEach((b) => b.onclick = () => ACT[b.dataset.act]());
const ACT = {
  new() { setModel({ name: "new_robot", base: "fixed", links: [{ name: "base_link", material: "aluminum_6061", parts: [{ id: "base_plate", type: "rounded_box", params: { size: [0.2, 0.2, 0.02], radius: 0.01 }, origin: { xyz: [0, 0, 0.01], rpy: [0, 0, 0] } }] }], joints: [], sensors: [] }); select(null); },
  open() { $("#fileOpen").click(); },
  save() { const blob = new Blob([JSON.stringify(S.model, null, 2)], { type: "application/json" }); saveBlob(blob, `${S.model.name}.roboforge.json`); },
  undo, redo,
  export: openExport,
};
$("#fileOpen").onchange = async (e) => {
  const f = e.target.files[0]; if (!f) return;
  try { setModel(JSON.parse(await f.text())); select(null); } catch (err) { toast("Could not open: " + err.message, true); }
  e.target.value = "";
};
function saveBlob(blob, name) { const a = document.createElement("a"); a.href = URL.createObjectURL(blob); a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 4000); }
async function download(path, body, name) {
  try { toast("Preparing " + name + "…", false, 20000); const r = await api(path, body, true); saveBlob(await r.blob(), name); toast("Saved " + name); }
  catch (e) { toast(e.message, true, 7000); }
}

function openExport() {
  const F = [["urdf", "URDF", "ROS 2, Isaac Sim, PyBullet, Drake (with ros2_control + launch files)"], ["sdf", "SDF / Gazebo Sim", "model + world with sensors and joint controllers"],
    ["mjcf", "MJCF / MuJoCo", "actuators, sensors, floor"], ["step", "STEP assembly", "colored solids in mm for SolidWorks, Fusion, FreeCAD, Onshape"],
    ["glb", "glTF (GLB)", "for Blender, web, Unity, Unreal"], ["stl", "STL assembly", "single mesh"]];
  $("#modalCard").innerHTML = `<h3>Export ${esc(S.model.name)}</h3>
    <p class="hint">Downloads a ROS 2 package <code>${esc(S.model.name)}_description</code> (zip) with per-part meshes, CAD-accurate inertias and the selected formats.</p>
    ${F.map(([k, n, d]) => `<label class="chk"><input type="checkbox" value="${k}" checked><span>${n}<small>${d}</small></span></label>`).join("")}
    <div class="btns"><button class="primary" id="exGo">Download package (.zip)</button>
    <button data-one="step">STEP only</button><button data-one="glb">GLB only</button><button data-one="stl">STL only</button><button id="exClose">Close</button></div>`;
  $("#modal").hidden = false;
  $("#exClose").onclick = () => ($("#modal").hidden = true);
  $("#exGo").onclick = () => { const f = $$("#modalCard input:checked").map((i) => i.value); $("#modal").hidden = true; download("/api/export/package", { model: S.model, formats: f }, `${S.model.name}_description.zip`); };
  $$("#modalCard [data-one]").forEach((b) => b.onclick = () => { $("#modal").hidden = true; const f = b.dataset.one; download("/api/export/file/" + f, { model: S.model, q: S.q }, `${S.model.name}.${f}`); });
}
$("#modal").onclick = (e) => { if (e.target.id === "modal") $("#modal").hidden = true; };

addEventListener("keydown", (e) => {
  if (e.target.matches("input, textarea, select")) return;
  const k = e.key.toLowerCase();
  if ((e.ctrlKey || e.metaKey) && k === "z") { e.preventDefault(); e.shiftKey ? redo() : undo(); }
  else if ((e.ctrlKey || e.metaKey) && k === "y") { e.preventDefault(); redo(); }
  else if ((e.ctrlKey || e.metaKey) && k === "s") { e.preventDefault(); ACT.save(); }
  else if (k === "q") setGizmo("select"); else if (k === "w") setGizmo("translate"); else if (k === "e") setGizmo("rotate"); else if (k === "m") setGizmo("measure");
  else if (k === "f") fitView();
  else if (k === "escape") select(null);
  else if (k === "delete" && S.sel?.kind === "part") { const [l, p] = findPart(S.sel.id); if (p) { beforeEdit(); l.parts = l.parts.filter((x) => x !== p); commit(); select(null); } }
});

// ------------------------------------------------------------------ left panel: AI, templates, parts
$$("#aiMode button").forEach((b) => b.onclick = () => { S.aiMode = b.dataset.mode; $$("#aiMode button").forEach((x) => x.classList.toggle("on", x === b)); $("#aiGo").textContent = S.aiMode === "new" ? "Generate 3D model" : "Apply changes"; });
const drop = $("#drop");
drop.onclick = () => $("#imgInput").click();
drop.ondragover = (e) => { e.preventDefault(); drop.classList.add("over"); };
drop.ondragleave = () => drop.classList.remove("over");
drop.ondrop = (e) => { e.preventDefault(); drop.classList.remove("over"); addImages(e.dataTransfer.files); };
$("#imgInput").onchange = (e) => { addImages(e.target.files); e.target.value = ""; };
addEventListener("paste", (e) => { const f = [...(e.clipboardData?.files || [])].filter((f) => f.type.startsWith("image/")); if (f.length) addImages(f); });
async function addImages(files) {
  for (const f of files) {
    if (!f.type.startsWith("image/")) continue;
    S.images.push(await shrink(f));
  }
  renderThumbs();
}
function shrink(file) {
  // keep uploads under ~1.5k px: enough detail for Claude vision, small request
  return new Promise((res) => {
    const img = new Image(); img.onload = () => {
      const k = Math.min(1, 1568 / Math.max(img.width, img.height));
      const c = document.createElement("canvas"); c.width = Math.round(img.width * k); c.height = Math.round(img.height * k);
      c.getContext("2d").drawImage(img, 0, 0, c.width, c.height); res(c.toDataURL("image/jpeg", 0.9)); URL.revokeObjectURL(img.src);
    }; img.src = URL.createObjectURL(file);
  });
}
function renderThumbs() {
  $("#thumbs").innerHTML = S.images.map((src, i) => `<div class="t"><img src="${src}"><button data-i="${i}">×</button></div>`).join("");
  $$("#thumbs button").forEach((b) => b.onclick = () => { S.images.splice(+b.dataset.i, 1); renderThumbs(); });
}
function log(html, cls = "") { const d = document.createElement("div"); d.className = "ev " + cls; d.innerHTML = html; $("#aiLog").prepend(d); return d; }
$("#aiGo").onclick = async () => {
  const prompt = $("#aiPrompt").value.trim();
  if (!prompt && !S.images.length) return toast("Describe the robot or add a photo.", true);
  const edit = S.aiMode === "edit";
  if (edit && !S.model) return toast("Nothing to modify yet.", true);
  const btn = $("#aiGo"); btn.disabled = true; const label = btn.textContent; btn.textContent = "Working…";
  $("#aiLog").innerHTML = "";
  const st = log("Sending request…");
  let think = null, thinkText = "";
  try {
    const r = await fetch("/api/ai/generate", { method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ prompt, images: S.images, current: edit ? S.model : null, effort: $("#aiEffort").value, offline: $("#aiOffline").checked }) });
    const reader = r.body.getReader(), dec = new TextDecoder(); let buf = "";
    for (;;) {
      const { value, done } = await reader.read(); if (done) break;
      buf += dec.decode(value, { stream: true });
      let k; while ((k = buf.indexOf("\n\n")) >= 0) {
        const line = buf.slice(0, k).replace(/^data: /, ""); buf = buf.slice(k + 2);
        if (!line.trim()) continue;
        const ev = JSON.parse(line);
        if (ev.type === "status") st.textContent = ev.message;
        else if (ev.type === "thinking") { thinkText += ev.text; if (!think) think = log("<details open><summary>Design reasoning</summary><div></div></details>"); think.querySelector("div").textContent = thinkText.slice(-1800); }
        else if (ev.type === "progress") st.textContent = `Writing model… ${(ev.chars / 1000).toFixed(1)}k characters`;
        else if (ev.type === "error") log(esc(ev.message), "err");
        else if (ev.type === "done") {
          setModel(ev.model); select(null);
          st.textContent = `Done (${ev.source === "claude" ? "Claude" : "offline template"}): ${ev.model.links.length} links, ${ev.model.joints.length} joints.`;
          st.className = "ev ok";
          if (ev.notes) log(esc(ev.notes));
          const errs = ev.issues.filter((i) => i.level === "error");
          if (errs.length) log(`${errs.length} validation error(s) remain. See the Issues tab.`, "err");
        }
      }
    }
  } catch (e) { log(esc(e.message), "err"); }
  btn.disabled = false; btn.textContent = label;
};

function renderTemplates() {
  $("#tplList").innerHTML = Object.entries(S.catalog.templates).map(([k, t]) => `<div class="tpl" data-k="${k}"><h4>${esc(t.label)}</h4>
    ${Object.entries(t.params).map(([p, v]) => `<div class="f"><span>${p.replace(/_/g, " ")}${typeof v === "number" && !["dof"].includes(p) && !p.includes("payload") ? " (m)" : p.includes("payload") ? " (kg)" : ""}</span>
      ${typeof v === "boolean" ? `<input type="checkbox" data-p="${p}" ${v ? "checked" : ""}>` : `<input data-p="${p}" value="${esc(Array.isArray(v) ? JSON.stringify(v) : v)}">`}</div>`).join("")}
    <button class="primary" style="width:100%">Create</button></div>`).join("");
  $$(".tpl").forEach((d) => $("button", d).onclick = async () => {
    const params = {};
    $$("[data-p]", d).forEach((i) => { params[i.dataset.p] = i.type === "checkbox" ? i.checked : (() => { try { return JSON.parse(i.value); } catch { return i.value; } })(); });
    const b = $("button", d); b.disabled = true; b.textContent = "Building…";
    try { const r = await api("/api/template", { kind: d.dataset.k, params }); setModel(r.model); select(null); }
    catch (e) { toast(e.message, true); }
    b.disabled = false; b.textContent = "Create";
  });
}
function renderParts(filter = "") {
  const f = filter.toLowerCase(); const byCat = {};
  Object.values(S.cat).filter((c) => !f || (c.label + c.type + c.description + c.category).toLowerCase().includes(f)).forEach((c) => (byCat[c.category] ||= []).push(c));
  $("#partList").innerHTML = Object.entries(byCat).map(([cat, list]) => `<div class="pcat">${esc(cat)}</div>` +
    list.map((c) => `<button class="pbtn" data-t="${c.type}">${esc(c.label)}<small>${esc(c.description)}</small></button>`).join("")).join("");
  $$(".pbtn").forEach((b) => b.onclick = () => addPart(b.dataset.t));
}
$("#partSearch").oninput = (e) => renderParts(e.target.value);

async function aiStatus() {
  try {
    const s = await api("/api/status");
    const pill = $("#aiStatus");
    if (!s.ai.checked) { setTimeout(aiStatus, 1500); return; }
    pill.className = "pill " + (s.ai.available ? "ok" : "off");
    pill.textContent = s.ai.available ? "AI: Claude connected" : "AI: offline mode";
    pill.title = s.ai.available ? s.ai.detail : "No Claude credentials found. Run `roboforge set-key` (or `ant auth login`) and restart RoboForge. Templates and the offline parser still work.\n" + s.ai.detail;
    if (!s.ai.available) $("#aiOffline").checked = true;
  } catch {}
}
$("#aiStatus").onclick = async () => { $("#aiStatus").textContent = "AI: checking…"; await api("/api/status/recheck", {}); aiStatus(); };

// ------------------------------------------------------------------ boot
(async function boot() {
  S.catalog = await api("/api/catalog");
  S.catalog.parts.forEach((p) => (S.cat[p.type] = p));
  renderTemplates(); renderParts(); aiStatus();
  let m = null;
  try { m = JSON.parse(store.get("roboforge.autosave") || "null"); } catch {}
  if (!m) m = (await api("/api/template", { kind: "arm", params: {} })).model;
  setModel(m, false);
  setTimeout(() => fitView(new THREE.Vector3(...VIEWS.iso).normalize()), 400);
})();
