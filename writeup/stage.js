// The left panel: the SO-101 from the π0.7 write-up (MuJoCo Menagerie meshes) on a sheet of paper, with ink on top.
// It takes the drawing's joint angles q, poses the real arm, and hands the beats a camera and a sketch layer.
import * as THREE from './vendor/three.module.min.js';
import { createInk, C } from './ink.mjs';
import { fk, add } from './kin.mjs';

const RAD = Math.PI / 180, FOV = 30;
const JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll'];
// The drawing's q = 0 is the arm straight out along +x. The servos' own zero has the upper arm standing up, and the
// pan and roll axes point the other way. These come from the MJCF joint frames.
const SIGN = [-1, 1, 1, 1, -1], ZERO = [0, 76.032 * RAD, -73.8245 * RAD, -2.2075 * RAD, 0];
// The shoulder pitch axis sits 116.6 mm above the table and the pan axis 38.8 mm in front of the base origin. The
// drawing puts J0 at the same height as J1, which slides J0 along its own axis and changes no Jacobian column.
const PAN_X = 0.0388353, LIFT = 0.1166 - 0.062;
export const world = p => [p[0] + PAN_X, p[1], p[2] + LIFT];
export const GROUND = [PAN_X, 0, 0];

async function loadSO101(base) {
  const ok = r => { if (!r.ok) throw new Error(`${r.url}: ${r.status}`); return r; };
  const [meta, bin] = await Promise.all([fetch(`${base}so101.json`).then(ok).then(r => r.json()), fetch(`${base}so101.bin`).then(ok).then(r => r.arrayBuffer())]);
  const geometries = {};
  for (const [name, m] of Object.entries(meta.meshes)) {
    const qz = new Int16Array(bin, m.position[0], m.vertices * 3), position = new Float32Array(m.vertices * 3);
    for (let i = 0; i < position.length; i++) position[i] = (qz[i] + 32768) * m.scale[i % 3] + m.min[i % 3];
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(position, 3));
    g.setAttribute('normal', new THREE.BufferAttribute(new Int8Array(bin, m.normal[0], m.vertices * 3), 3, true));
    g.setIndex(new THREE.BufferAttribute(m.wideIndex ? new Uint32Array(bin, m.index[0], m.triangles * 3) : new Uint16Array(bin, m.index[0], m.triangles * 3), 1));
    geometries[name] = g;
  }
  return { meta, geometries };
}

function buildArm({ meta, geometries }, { plastic, servo, order, shadows, base = true }) {
  const root = new THREE.Group(), joints = {}, solids = [], veils = [];
  // Faded arms first write depth only, so you see one clean surface instead of every part inside it.
  const depthOnly = new THREE.MeshBasicMaterial({ colorWrite: false, transparent: true });
  const build = (b, parent) => {
    const group = new THREE.Group();
    group.position.fromArray(b.pos); group.quaternion.set(b.quat[1], b.quat[2], b.quat[3], b.quat[0]); parent.add(group);
    let holder = group;
    if (b.joint) { holder = new THREE.Group(); group.add(holder); joints[b.joint.name] = { node: holder, axis: new THREE.Vector3(...b.joint.axis) }; }
    // The ghost shares the real arm's base, so it starts at the shoulder.
    if (base || b.joint) for (const geom of b.geoms) {
      const mesh = new THREE.Mesh(geometries[geom.mesh], geom.rgba[0] < .3 ? servo : plastic);
      mesh.position.fromArray(geom.pos); mesh.quaternion.set(geom.quat[1], geom.quat[2], geom.quat[3], geom.quat[0]);
      mesh.castShadow = mesh.receiveShadow = shadows; mesh.renderOrder = order + 1;
      const veil = new THREE.Mesh(mesh.geometry, depthOnly); veil.position.copy(mesh.position); veil.quaternion.copy(mesh.quaternion); veil.renderOrder = order;
      holder.add(mesh, veil); solids.push(mesh); veils.push(veil);
    }
    for (const c of b.children) build(c, holder);
  };
  build(meta.root, root);
  let alpha = -1;
  return {
    root,
    pose(q, grip = .32) {
      JOINTS.forEach((name, i) => joints[name].node.quaternion.setFromAxisAngle(joints[name].axis, SIGN[i] * q[i] + ZERO[i]));
      joints.gripper.node.quaternion.setFromAxisAngle(joints.gripper.axis, grip);
    },
    setAlpha(a) {
      a = Math.round(a * 250) / 250; if (a === alpha) return; alpha = a;
      root.visible = a > .004; const solid = a > .995;
      for (const m of [plastic, servo]) { if (m.transparent === solid) { m.transparent = !solid; m.needsUpdate = true; } m.opacity = a; }
      for (const v of veils) v.visible = !solid;
    },
  };
}

function studio(renderer) {
  const scene = new THREE.Scene(); scene.background = new THREE.Color('#e9e5de');
  const panel = (w, h, pos, k) => { const mesh = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ color: new THREE.Color(k, k, k), side: THREE.DoubleSide })); mesh.position.set(...pos); mesh.lookAt(0, 0, 0); scene.add(mesh); };
  panel(6, 6, [0, 0, 5], 2.2); panel(4, 3, [5, -2, 2], 1.4); panel(4, 3, [-5, 2, 2], 1.1); panel(8, 2, [0, 6, 1], .8);
  const pmrem = new THREE.PMREMGenerator(renderer), texture = pmrem.fromScene(scene, .04).texture; pmrem.dispose();
  return texture;
}

// A faint engineering-paper floor that fades out from the arm.
function paperFloor() {
  const size = 1024, canvas = Object.assign(document.createElement('canvas'), { width: size, height: size }), c = canvas.getContext('2d');
  const n = 28, step = size / n; // 28 squares of 5 cm
  for (let i = 0; i <= n; i++) { c.strokeStyle = i % 4 === 2 ? '#cfccc3' : '#e2dfd7'; c.lineWidth = i % 4 === 2 ? 1.8 : 1.3; c.beginPath(); c.moveTo(i * step, 0); c.lineTo(i * step, size); c.moveTo(0, i * step); c.lineTo(size, i * step); c.stroke(); }
  c.globalCompositeOperation = 'destination-in';
  const g = c.createRadialGradient(size / 2, size / 2, size * .1, size / 2, size / 2, size * .5); g.addColorStop(0, '#000'); g.addColorStop(.55, '#000a'); g.addColorStop(1, '#0000');
  c.fillStyle = g; c.fillRect(0, 0, size, size);
  const map = new THREE.CanvasTexture(canvas); map.colorSpace = THREE.SRGBColorSpace; map.anisotropy = 8;
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1.4, 1.4), new THREE.MeshBasicMaterial({ map, transparent: true, depthWrite: false, toneMapped: false }));
  mesh.position.set(PAN_X, 0, -.0006); mesh.renderOrder = -2;
  return mesh;
}

export async function createStage(container, { onDetach = () => {} } = {}) {
  const asset = await loadSO101('./assets/so101/');
  const glCanvas = document.createElement('canvas'), inkCanvas = document.createElement('canvas');
  glCanvas.className = 'stage-canvas'; inkCanvas.className = 'stage-canvas ink'; container.append(glCanvas, inkCanvas);
  const renderer = new THREE.WebGLRenderer({ canvas: glCanvas, antialias: true, powerPreference: 'high-performance' });
  renderer.outputColorSpace = THREE.SRGBColorSpace; renderer.toneMapping = THREE.NeutralToneMapping; renderer.toneMappingExposure = .98;
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  const scene = new THREE.Scene(); scene.background = new THREE.Color(C.paper);
  scene.environment = studio(renderer); scene.environmentIntensity = .62;
  scene.add(new THREE.HemisphereLight('#ffffff', '#d9d0bf', .55));
  const key = new THREE.DirectionalLight('#fff4e2', 2.5); key.position.set(.35, -.55, 1.25); key.castShadow = true;
  Object.assign(key.shadow.camera, { left: -.55, right: .55, top: .55, bottom: -.55, near: .2, far: 3 });
  key.shadow.mapSize.setScalar(2048); key.shadow.bias = -.0004; key.shadow.normalBias = .01; key.shadow.radius = 6;
  const rim = new THREE.DirectionalLight('#eaf0ff', .7); rim.position.set(-.7, .8, .6);
  const shadow = new THREE.Mesh(new THREE.PlaneGeometry(3, 3), new THREE.ShadowMaterial({ color: '#3a3020', opacity: .2, depthWrite: false })); shadow.receiveShadow = true; shadow.renderOrder = -1;
  scene.add(key, rim, paperFloor(), shadow);

  const std = o => new THREE.MeshStandardMaterial(o);
  const arm = buildArm(asset, { plastic: std({ color: '#f2b81c', roughness: .5 }), servo: std({ color: '#1c1c1e', roughness: .45, metalness: .15 }), order: 2, shadows: true });
  const ghost = buildArm(asset, { plastic: std({ color: '#7db6ea', roughness: .7 }), servo: std({ color: '#2f6ea8', roughness: .7 }), order: 6, shadows: false, base: false });
  scene.add(arm.root, ghost.root); ghost.setAlpha(0);

  // ---- Camera. A shot is { t: look-at, az, el: degrees, r: meters that must fit from the centre }. ----
  const camera = new THREE.PerspectiveCamera(FOV, 1, .005, 20), view = new THREE.Matrix4(), probe = new THREE.Vector3();
  let w = 1, h = 1, ratio = 1;
  const free = { on: false, shot: null, touched: -1e9 };
  function place({ t, az, el, r }) {
    const half = Math.atan(Math.tan(FOV / 2 * RAD) * Math.min(1, w / h)), d = r / Math.tan(half), a = az * RAD, e = el * RAD;
    camera.position.set(t[0] + d * Math.cos(e) * Math.cos(a), t[1] + d * Math.cos(e) * Math.sin(a), t[2] + d * Math.sin(e));
    camera.up.set(-Math.sin(e) * Math.cos(a), -Math.sin(e) * Math.sin(a), Math.cos(e)); camera.lookAt(...t);
    camera.near = Math.max(2e-5, d * .03); camera.far = d * 12 + 3; camera.aspect = w / h;
    camera.updateProjectionMatrix(); camera.updateMatrixWorld(); view.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
  }
  const projector = {
    project(p) {
      probe.set(p[0], p[1], p[2]).applyMatrix4(camera.matrixWorldInverse);
      if (probe.z > -camera.near) return null;
      const k = h / 2 / Math.tan(FOV / 2 * RAD) / -probe.z;
      return [w / 2 + probe.x * k, h / 2 - probe.y * k, k];
    },
  };
  const ink = createInk(inkCanvas);

  // ---- Drag to orbit, right-drag, shift-drag or two fingers to pan, wheel or pinch to zoom. ----
  const pointers = new Map(); let last = null, shown = null;
  function detach() { free.touched = performance.now(); if (free.on) return; free.on = true; free.shot = { ...shown, t: [...shown.t] }; onDetach(true); }
  function pan(dx, dy) {
    const s = free.shot, a = s.az * RAD, e = s.el * RAD, k = 2 * s.r / Math.min(w, h);
    const right = [-Math.sin(a), Math.cos(a), 0], up = [-Math.sin(e) * Math.cos(a), -Math.sin(e) * Math.sin(a), Math.cos(e)];
    s.t = add(add(s.t, right, -dx * k), up, dy * k).map((v, i) => Math.max(i === 2 ? -.1 : -.6, Math.min(.7, v)));
  }
  const zoom = f => { free.shot.r = Math.max(.0004, Math.min(.9, free.shot.r * f)); };
  const gesture = () => { const [a, b] = pointers.values(); return b ? { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, d: Math.hypot(a.x - b.x, a.y - b.y) } : { x: a.x, y: a.y }; };
  inkCanvas.addEventListener('contextmenu', e => e.preventDefault());
  inkCanvas.addEventListener('pointerdown', e => { inkCanvas.setPointerCapture(e.pointerId); pointers.set(e.pointerId, { x: e.clientX, y: e.clientY, pan: e.button > 0 || e.shiftKey }); last = gesture(); inkCanvas.classList.add('dragging'); });
  inkCanvas.addEventListener('pointermove', e => {
    const p = pointers.get(e.pointerId); if (!p || !shown) return;
    p.x = e.clientX; p.y = e.clientY; const g = gesture(), dx = g.x - last.x, dy = g.y - last.y;
    if (!dx && !dy && g.d === last.d) return;
    detach();
    if (g.d) { pan(dx, dy); if (last.d) zoom(last.d / Math.max(1, g.d)); }
    else if (p.pan || e.shiftKey) pan(dx, dy);
    else { free.shot.az -= dx * .4; free.shot.el = Math.max(-4, Math.min(89.9, free.shot.el + dy * .35)); }
    last = g;
  });
  const up = e => { if (!pointers.delete(e.pointerId)) return; if (pointers.size) last = gesture(); else inkCanvas.classList.remove('dragging'); };
  inkCanvas.addEventListener('pointerup', up); inkCanvas.addEventListener('pointercancel', up);
  inkCanvas.addEventListener('wheel', e => { e.preventDefault(); if (!shown) return; detach(); zoom(Math.exp((e.deltaMode ? e.deltaY * 16 : e.deltaY) * (e.ctrlKey ? .01 : .0016))); }, { passive: false });

  function resize() {
    w = Math.max(1, container.clientWidth); h = Math.max(1, container.clientHeight); ratio = Math.min(2, devicePixelRatio || 1);
    renderer.setPixelRatio(ratio); renderer.setSize(w, h, false);
  }
  new ResizeObserver(resize).observe(container); resize();
  // Compile the faded materials now, so the first beat that fades the arm does not hitch.
  place({ t: [.2, 0, .15], az: -110, el: 16, r: .25 });
  for (const alpha of [.5, 1]) { arm.setAlpha(alpha); ghost.setAlpha(alpha / 2); renderer.render(scene, camera); }
  ghost.setAlpha(0);

  return {
    ink,
    get detached() { return free.on; }, get idle() { return performance.now() - free.touched; },
    get shot() { return shown; },
    attach() { if (free.on) { free.on = false; onDetach(false); } },
    // The points a beat draws with: positions and axes of the chain, on the real arm.
    chain(q) { const f = fk(q); return { q, p: [GROUND, ...f.positions.slice(1).map(world)], tip: world(f.positions[6]), axes: f.axes, rotations: f.rotations }; },
    render({ q, shot, armAlpha, ghostQ, ghostAlpha, draw }) {
      shown = free.on ? free.shot : shot;
      place(shown); arm.pose(q); arm.setAlpha(armAlpha);
      if (ghostQ) ghost.pose(ghostQ); ghost.setAlpha(ghostAlpha); shadow.material.opacity = .07 + .13 * armAlpha;
      renderer.render(scene, camera);
      ink.begin(projector, w, h, ratio); draw(ink);
    },
  };
}
