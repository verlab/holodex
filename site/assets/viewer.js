// HoloDex 3D viewer: the CAD model, drivable with the firmware's mecanum inverse kinematics.
import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";
import { toCreasedNormals } from "three/addons/utils/BufferGeometryUtils.js";

// --- geometry and limits from description/holodex_description/config/holodex.yaml
const R = 0.0625;                 // wheel radius [m]
const K = 0.192 + 0.215;          // lx + ly [m]
const WHEELS = { FL: [0.192, 0.215], FR: [0.192, -0.215], RL: [-0.192, 0.215], RR: [-0.192, -0.215] };
const V_MAX = 0.6, W_MAX = 1.4;   // demo speeds (firmware limit: 25 rad/s per wheel ~ 1.5 m/s)
const ACC = 1.2;                  // m/s^2 ramp (keeps the motion readable)

// material per GLB node prefix (the GLB carries geometry only)
const MATS = {
  aluminium: { color: 0xc8cbcf, metalness: 0.85, roughness: 0.34 },
  black: { color: 0x1d1f22, metalness: 0.05, roughness: 0.62 },
  dark_grey: { color: 0x3a3d42, metalness: 0.1, roughness: 0.5 },
  steel: { color: 0xa2a6ab, metalness: 0.9, roughness: 0.3 },
  orange: { color: 0xe8701a, metalness: 0.0, roughness: 0.55 },
  pcb_green: { color: 0x166234, metalness: 0.1, roughness: 0.5 },
  pcb_blue: { color: 0x1048b0, metalness: 0.1, roughness: 0.45 },
  red: { color: 0xc4231c, metalness: 0.05, roughness: 0.5 },
  yellow: { color: 0xf0c419, metalness: 0.1, roughness: 0.45 },
  white: { color: 0xecece8, metalness: 0.0, roughness: 0.5 },
  gold: { color: 0xd8ac42, metalness: 0.9, roughness: 0.3 },
  led: { color: 0x7fd4ff, metalness: 0.0, roughness: 0.3, emissive: 0x3aa8ff, emissiveIntensity: 0.6 },
  diffuser: { color: 0xffffff, metalness: 0.0, roughness: 0.2, transparent: true, opacity: 0.55 },
  rubber: { color: 0x17181a, metalness: 0.0, roughness: 0.9 },
};
// parts of the shell that fade out to show what is inside ("x-ray")
const SHELL = ["black", "dark_grey", "diffuser", "led"];

// components list: camera target in base_link (x fwd, y left, z up), view direction, x-ray
export const PARTS = {
  wheels: { target: [0.192, 0.215, 0.0], from: [0.9, 1.0, 0.35], xray: false },
  lidar: { target: [0.005, 0.0, 0.16], from: [-0.55, 0.65, 0.55], xray: false },
  camera: { target: [0.233, 0.0, 0.1], from: [0.85, -0.45, 0.3], xray: false },
  imu: { target: [-0.017, 0.0, 0.05], from: [-0.42, 0.26, 0.12], xray: true },
  battery: { target: [0.005, 0.0, 0.0], from: [0.35, 0.62, 0.42], xray: true },
  electronics: { target: [-0.12, 0.0, 0.0], from: [-0.7, 0.5, 0.55], xray: true },
  body: { target: [0.0, 0.0, 0.0], from: [0.25, 1.3, 0.35], xray: false },
};

const el = document.getElementById("viewer");
const reduced = window.matchMedia("(prefers-reduced-motion: reduce)").matches;

const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.05;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
el.appendChild(renderer.domElement);

const scene = new THREE.Scene();
const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;

const camera = new THREE.PerspectiveCamera(32, 1, 0.02, 60);
camera.position.set(1.2, 0.66, 1.3);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.minDistance = 0.35;
controls.maxDistance = 4.5;
controls.maxPolarAngle = Math.PI * 0.49;
controls.target.set(0, 0.07, 0);

// floor: blueprint grid + soft shadow catcher
const grid = new THREE.GridHelper(40, 160, 0x2f5d8a, 0x2f5d8a);
grid.material.transparent = true;
grid.material.opacity = 0.16;
scene.add(grid);
const shadowFloor = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.ShadowMaterial({ opacity: 0.22 }));
shadowFloor.rotation.x = -Math.PI / 2;
shadowFloor.receiveShadow = true;
scene.add(shadowFloor);

const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.position.set(1.5, 3.0, 1.2);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -1, right: 1, top: 1, bottom: -1, near: 0.5, far: 8 });
scene.add(sun, sun.target);
scene.add(new THREE.HemisphereLight(0xffffff, 0xb8bec4, 0.6));

// robot: robotRoot is in three's Y-up world; model is the Z-up base_link frame of the GLB
const robotRoot = new THREE.Group();
const model = new THREE.Group();
model.rotation.x = -Math.PI / 2;
robotRoot.add(model);
scene.add(robotRoot);
const pivots = {};
const shellMaterials = [];

function material(key) {
  const m = new THREE.MeshStandardMaterial(MATS[key] || MATS.dark_grey);
  m.userData.baseOpacity = (MATS[key] && MATS[key].opacity) || 1;
  if (SHELL.includes(key)) shellMaterials.push(m);
  return m;
}

const loading = document.getElementById("viewer-loading");
function onModel(gltf) {
    const cache = {};
    const meshes = [];
    gltf.scene.traverse((o) => { if (o.isMesh) meshes.push(o); });
    for (const [name, [x, y]] of Object.entries(WHEELS)) {
      const p = new THREE.Group();
      p.position.set(x, y, 0);
      model.add(p);
      pivots[name] = p;
    }
    for (const o of meshes) {
      const n = o.name || o.parent?.name || "";
      let key = "dark_grey";
      let wheel = null;
      let m;
      if ((m = n.match(/^base_(.+)$/))) key = m[1];
      else if ((m = n.match(/^wheel_(FL|FR|RL|RR)_(.+)$/))) { wheel = m[1]; key = m[2] === "black" ? "dark_grey" : m[2]; }
      else if ((m = n.match(/^(FL|FR|RL|RR)_.*roller/))) { wheel = m[1]; key = "rubber"; }
      o.material = cache[key] || (cache[key] = material(key));
      o.castShadow = true;
      o.receiveShadow = true;
      o.updateWorldMatrix(true, false);
      // GLB node transforms are baked in base_link; the GLB has no normals to stay small, so compute them here
      // with a crease angle: sharp edges on the machined/cut parts, smooth on wheels and rollers
      const g = toCreasedNormals(o.geometry.clone().applyMatrix4(o.matrixWorld), (35 * Math.PI) / 180);
      const mesh = new THREE.Mesh(g, o.material);
      mesh.castShadow = mesh.receiveShadow = true;
      if (wheel) {
        const c = WHEELS[wheel];
        mesh.position.set(-c[0], -c[1], 0);
        pivots[wheel].add(mesh);
      } else {
        model.add(mesh);
      }
    }
    robotRoot.position.y = R;
    loading.hidden = true;
    if (!reduced) startIntro();
}
const failed = () => { loading.textContent = "The 3D model could not be loaded."; };
if (el.dataset.model.endsWith(".json")) {
  // hosts that refuse .glb files: the same GLB, base64 inside a JSON file
  fetch(el.dataset.model).then((r) => r.json()).then(({ glb }) => {
    const bin = Uint8Array.from(atob(glb), (c) => c.charCodeAt(0));
    new GLTFLoader().parse(bin.buffer, "", onModel, failed);
  }).catch(failed);
} else {
  new GLTFLoader().load(el.dataset.model, onModel,
    (ev) => { if (ev.total) loading.textContent = `Loading the robot… ${Math.round((100 * ev.loaded) / ev.total)} %`; },
    failed);
}

// --- driving
const pose = { x: 0, y: 0, yaw: 0 };
const cmd = { vx: 0, vy: 0, wz: 0 };     // body frame target
const vel = { vx: 0, vy: 0, wz: 0 };     // ramped
const keys = new Set();
const wheelAngle = { FL: 0, FR: 0, RL: 0, RR: 0 };
let intro = null;

const KEYMAP = { KeyW: ["vx", 1], KeyS: ["vx", -1], KeyA: ["vy", 1], KeyD: ["vy", -1], KeyQ: ["wz", 1], KeyE: ["wz", -1] };
const BUTTONS = document.querySelectorAll(".pad button[data-axis]");

function updateCmd() {
  cmd.vx = cmd.vy = cmd.wz = 0;
  for (const code of keys) {
    const k = KEYMAP[code];
    if (k) cmd[k[0]] += k[1] * (k[0] === "wz" ? W_MAX : V_MAX);
  }
  BUTTONS.forEach((b) => b.setAttribute("aria-pressed", keys.has(b.dataset.key) ? "true" : "false"));
}
function stopIntro() { if (intro) { intro = null; cmd.vx = cmd.vy = cmd.wz = 0; updateCmd(); } }
function inHero() { const r = el.getBoundingClientRect(); return r.bottom > 0 && r.top < window.innerHeight; }

window.addEventListener("keydown", (e) => {
  if (!KEYMAP[e.code] || e.target.closest("input, textarea") || !inHero()) return;
  stopIntro(); keys.add(e.code); updateCmd(); e.preventDefault();
});
window.addEventListener("keyup", (e) => { if (keys.delete(e.code)) updateCmd(); });
window.addEventListener("blur", () => { keys.clear(); updateCmd(); });
BUTTONS.forEach((b) => {
  const on = (e) => { e.preventDefault(); stopIntro(); keys.add(b.dataset.key); updateCmd(); };
  const off = () => { keys.delete(b.dataset.key); updateCmd(); };
  b.addEventListener("pointerdown", on);
  ["pointerup", "pointerleave", "pointercancel"].forEach((t) => b.addEventListener(t, off));
  b.addEventListener("keydown", (e) => { if (e.key === " " || e.key === "Enter") on(e); });
  b.addEventListener("keyup", (e) => { if (e.key === " " || e.key === "Enter") off(); });
});
document.getElementById("reset")?.addEventListener("click", () => {
  stopIntro(); keys.clear(); updateCmd();
  Object.assign(pose, { x: 0, y: 0, yaw: 0 }); Object.assign(vel, { vx: 0, vy: 0, wz: 0 });
  camera.position.set(1.2, 0.66, 1.3); controls.target.set(0, 0.07, 0); focus(null);
});

// one short intro on load: strafe left, spin, strafe back — shows what a mecanum base does
function startIntro() {
  const seq = [[0.8, 0, 0, 0], [1.4, 0, 0.45, 0], [1.6, 0, 0, 1.1], [1.4, 0, -0.45, 0], [0.6, 0, 0, 0]];
  intro = { seq, i: 0, t: 0 };
}

// firmware inverse kinematics (mecanum_kinematics.cpp)
function ik(vx, vy, wz) {
  const k = K * wz;
  return { FL: (vx - vy - k) / R, FR: (vx + vy + k) / R, RL: (vx + vy - k) / R, RR: (vx - vy + k) / R };
}

const bars = {};
document.querySelectorAll(".wheel-bar").forEach((b) => (bars[b.dataset.wheel] = b.querySelector(".fill")));
const ikText = document.getElementById("ik-text");

// --- camera focus on components
let tween = null;
const xray = { value: 0, target: 0 };
let lastFrame = performance.now();
const label = document.getElementById("part-label");
let focused = null;
export function focus(name) {
  stopIntro();
  focused = PARTS[name] ? name : null;
  if (label) label.hidden = !focused;
  el.closest(".hero")?.classList.toggle("focused", !!focused);
  if (label && focused) label.textContent = document.querySelector(`.parts button[data-part="${name}"] .name`)?.textContent || name;
  document.querySelectorAll(".parts button").forEach((b) => b.setAttribute("aria-current", b.dataset.part === name ? "true" : "false"));
  const p = PARTS[name] || { target: [0, 0, 0.01], from: [-1.2, -1.3, 0.59] };
  xray.target = p.xray ? 1 : 0;
  // start and end as (target, offset) in the robot frame, so the move follows the robot if it is still rolling
  const inv = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -pose.yaw);
  const base = new THREE.Vector3(pose.x, R, -pose.y);
  const t0 = controls.target.clone().sub(base).applyQuaternion(inv);
  const o0 = camera.position.clone().sub(controls.target).applyQuaternion(inv);
  const t1 = new THREE.Vector3(p.target[0], p.target[2], -p.target[1]);
  const o1 = new THREE.Vector3(p.from[0], p.from[2], -p.from[1]);
  tween = { start: performance.now(), dur: reduced ? 1 : 1100, t0, t1, s0: new THREE.Spherical().setFromVector3(o0), s1: new THREE.Spherical().setFromVector3(o1) };
  // shortest way round
  const d = tween.s1.theta - tween.s0.theta;
  if (d > Math.PI) tween.s1.theta -= 2 * Math.PI;
  if (d < -Math.PI) tween.s1.theta += 2 * Math.PI;
}

function applyTween() {
  const k = Math.min(1, (performance.now() - tween.start) / tween.dur);
  const e = k < 0.5 ? 4 * k ** 3 : 1 - (-2 * k + 2) ** 3 / 2;
  const sph = new THREE.Spherical(
    THREE.MathUtils.lerp(tween.s0.radius, tween.s1.radius, e),
    THREE.MathUtils.lerp(tween.s0.phi, tween.s1.phi, e),
    THREE.MathUtils.lerp(tween.s0.theta, tween.s1.theta, e));
  const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), pose.yaw);
  const base = new THREE.Vector3(pose.x, R, -pose.y);
  const tgt = tween.t0.clone().lerp(tween.t1, e).applyQuaternion(q).add(base);
  controls.target.copy(tgt);
  camera.position.copy(new THREE.Vector3().setFromSpherical(sph).applyQuaternion(q).add(tgt));
  if (k >= 1) tween = null;
}

function resize() {
  const w = el.clientWidth, h = el.clientHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  // on wide screens the title sits bottom-left: frame the robot right of centre
  if (w > 900) camera.setViewOffset(w, h, -w * 0.06, h * 0.03, w, h);
  else camera.clearViewOffset();
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(el);
resize();

window.holodexViewer = { camera, controls, pose };   // handy for debugging from the console
const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  const dt = Math.min(clock.getDelta(), 0.05);
  if (intro) {
    const s = intro.seq[intro.i];
    [cmd.vx, cmd.vy, cmd.wz] = [s[1], s[2], s[3]];
    intro.t += dt;
    if (intro.t > s[0]) { intro.i += 1; intro.t = 0; if (intro.i >= intro.seq.length) { intro = null; cmd.vx = cmd.vy = cmd.wz = 0; } }
  }
  for (const a of ["vx", "vy", "wz"]) {
    const lim = (a === "wz" ? ACC * 2.4 : ACC) * dt;
    vel[a] += Math.max(-lim, Math.min(lim, cmd[a] - vel[a]));
  }
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  const before = new THREE.Vector3(pose.x, 0, -pose.y);
  pose.x += (vel.vx * c - vel.vy * s) * dt;
  pose.y += (vel.vx * s + vel.vy * c) * dt;
  pose.yaw += vel.wz * dt;
  robotRoot.position.set(pose.x, R, -pose.y);
  robotRoot.rotation.y = pose.yaw;

  const w = ik(vel.vx, vel.vy, vel.wz);
  for (const n of Object.keys(w)) {
    wheelAngle[n] += w[n] * dt;
    if (pivots[n]) pivots[n].rotation.y = wheelAngle[n];
    if (bars[n]) {
      const f = Math.max(-1, Math.min(1, w[n] / 12));
      bars[n].style.left = f >= 0 ? "50%" : `${50 + f * 50}%`;
      bars[n].style.width = `${Math.abs(f) * 50}%`;
    }
  }
  if (ikText) ikText.textContent =
    `vx ${vel.vx.toFixed(2)}  vy ${vel.vy.toFixed(2)}  wz ${vel.wz.toFixed(2)}\nFL ${w.FL.toFixed(1)}  FR ${w.FR.toFixed(1)}  RL ${w.RL.toFixed(1)}  RR ${w.RR.toFixed(1)} rad/s`;

  // camera follows the robot (or flies to a component)
  if (tween) applyTween();
  else {
    const moved = new THREE.Vector3(pose.x, 0, -pose.y).sub(before);
    camera.position.add(moved);
    controls.target.add(moved);
  }
  sun.position.set(pose.x + 1.5, 3.0, -pose.y + 1.2);
  sun.target.position.set(pose.x, 0, -pose.y);

  xray.value += (xray.target - xray.value) * Math.min(1, dt * 6);
  if (reduced) xray.value = xray.target;
  for (const m of shellMaterials) {
    const tr = xray.value > 0.01 || m.userData.baseOpacity < 1;
    if (tr !== m.transparent) { m.transparent = tr; m.needsUpdate = true; }
    m.opacity = m.userData.baseOpacity * (1 - 0.85 * xray.value);
    m.depthWrite = xray.value < 0.5;
  }
  controls.update();
  if (focused && label) {
    const p = PARTS[focused].target;
    const v = new THREE.Vector3(p[0], p[2], -p[1]).applyAxisAngle(new THREE.Vector3(0, 1, 0), pose.yaw).add(new THREE.Vector3(pose.x, R, -pose.y)).project(camera);
    label.style.transform = `translate(${((v.x + 1) / 2) * el.clientWidth}px, ${((1 - v.y) / 2) * el.clientHeight}px)`;
  }
  renderer.render(scene, camera);
});

document.querySelectorAll(".parts button").forEach((b) => b.addEventListener("click", () => {
  document.getElementById("top").scrollIntoView({ behavior: reduced ? "auto" : "smooth" });
  focus(b.dataset.part);
}));
