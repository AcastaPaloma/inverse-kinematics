// Left: the arm. Right: the drawing. One clock drives both.
import { beats, DRAWING, skeleton, target as drawTarget } from './beats.js';
import { createStage } from './stage.js';
import { clamp, constrainCamera, fitBounds, zoomAt } from './camera.mjs';
import { addSplitter } from './splitter.mjs';

const $ = id => document.getElementById(id);
const board = $('board'), viewport = $('viewport'), art = $('art'), veil = $('veil'), hint = $('hint');
const reduced = matchMedia('(prefers-reduced-motion: reduce)');
const value = (v, t) => (typeof v === 'function' ? v(t) : v);
const ease = t => (t < .5 ? 4 * t * t * t : 1 - (-2 * t + 2) ** 3 / 2);
const WHOLE = [0, 0, DRAWING.width, DRAWING.height];

let index = 0, t = 0, playing = !reduced.matches, running = !reduced.matches, stage = null, dirtyUntil = 0;
const touch = (ms = 1200) => { dirtyUntil = Math.max(dirtyUntil, performance.now() + ms); };

// ---- The drawing: camera ----
let cam = { x: 0, y: 0, scale: .3 }, camFrom = cam, camTo = cam, camT = 1, camDur = 1, boardFree = false, overview = false, laid = 0;
art.alt = 'Excalidraw of inverse kinematics by Kuan Yi Wang: set hyperparameters, then loop: get joint angles, run forward kinematics, calculate the error and the Jacobian, solve for the step Δq with damped least squares, clamp it, and add it to q.';
function fitView(view) {
  const w = viewport.clientWidth, h = viewport.clientHeight, pad = Math.min(34, w * .05);
  return fitBounds(view, w, h, pad, 2.6);
}
function layout(scale) { if (Math.abs(scale - laid) < 1e-6) return; laid = scale; art.style.width = `${DRAWING.width * scale}px`; art.style.height = `${DRAWING.height * scale}px`; }
// At rest the drawing is laid out at its real size, so it stays vector-sharp; in motion it is only transformed.
function paintArt(moving) {
  if (!moving) layout(cam.scale);
  art.style.willChange = moving ? 'transform' : 'auto';
  art.style.transform = `translate(${cam.x}px, ${cam.y}px) scale(${cam.scale / laid})`;
}
function moveBoard(to, dur = .95) {
  const next = constrainCamera(to, viewport.clientWidth, viewport.clientHeight, DRAWING.width, DRAWING.height);
  if (!dur || reduced.matches) { cam = camTo = next; camT = 1; paintArt(false); touch(50); return; }
  camFrom = { ...cam }; camTo = next; camT = 0; camDur = dur; touch(dur * 1000 + 200);
}
function stepBoard(dt) {
  if (camT >= 1) return;
  camT = Math.min(1, camT + dt / camDur); const e = ease(camT);
  // Interpolate the zoom geometrically and keep the focus point on a straight path.
  const s = camFrom.scale * (camTo.scale / camFrom.scale) ** e, w = viewport.clientWidth / 2, h = viewport.clientHeight / 2;
  const a = [(w - camFrom.x) / camFrom.scale, (h - camFrom.y) / camFrom.scale], b = [(w - camTo.x) / camTo.scale, (h - camTo.y) / camTo.scale];
  const k = Math.abs(camTo.scale - camFrom.scale) < 1e-4 ? e : (1 / s - 1 / camFrom.scale) / (1 / camTo.scale - 1 / camFrom.scale);
  cam = { scale: s, x: w - (a[0] + (b[0] - a[0]) * k) * s, y: h - (a[1] + (b[1] - a[1]) * k) * s };
  paintArt(camT < 1);
}

// ---- The drawing: spotlight. Everything outside the holes is veiled with paper. ----
let holes = [], holesFrom = [], holesTo = [], holeT = 1, holeDur = .7, holeKey = '', veilA = 0;
const middle = h => [h[0] + h[2] / 2, h[1] + h[3] / 2, 0, 0];
function aim(next, dur) {
  const key = next.map(h => h.join()).join('|'); if (key === holeKey) return; holeKey = key; touch(dur * 1000 + 300);
  if (!next.length) { holesFrom = holes; holesTo = holes; holeT = 1; return; }
  if (!holes.length || veilA < .05) { holes = holesFrom = holesTo = next; holeT = 1; return; }
  const n = Math.max(holes.length, next.length), grow = (list, other) => Array.from({ length: n }, (_, i) => list[i] ?? (other[i] ? list[list.length - 1] : middle(list[0])));
  holesFrom = grow(holes, next); holesTo = grow(next, holes); holeT = 0; holeDur = Math.max(.05, dur);
}
const rect = ([x, y, w, h], pad = 3) => {
  const X = cam.x + x * cam.scale - pad, Y = cam.y + y * cam.scale - pad, W = w * cam.scale + pad * 2, H = h * cam.scale + pad * 2, r = Math.min(12, W / 2, H / 2);
  return `M${X + r} ${Y}h${W - 2 * r}a${r} ${r} 0 0 1 ${r} ${r}v${H - 2 * r}a${r} ${r} 0 0 1 ${-r} ${r}h${-(W - 2 * r)}a${r} ${r} 0 0 1 ${-r} ${-r}v${-(H - 2 * r)}a${r} ${r} 0 0 1 ${r} ${-r}z`;
};
function stepVeil(dt) {
  if (holeT < 1) { holeT = Math.min(1, holeT + dt / holeDur); const e = ease(holeT); holes = holesFrom.map((h, i) => h.map((v, j) => v + (holesTo[i][j] - v) * e)); if (holeT === 1) holes = holeKey ? holeKey.split('|').map(h => h.split(',').map(Number)) : holes; }
  const want = overview || !holeKey ? 0 : beats[index].veil ?? .86; veilA += (want - veilA) * (reduced.matches ? 1 : 1 - Math.exp(-dt * 7)); if (Math.abs(want - veilA) < .004) veilA = want; else touch(100);
  // Holes are cut with a mask, so overlapping ones stay open.
  $('cut').setAttribute('d', holes.map(h => rect(h)).join('')); veil.style.opacity = veilA;
}

// ---- The arm: blend each beat into the next ----
const sm = { q: null, from: null, shot: null, shotFrom: null, arm: 1, skel: 0, ghost: 0, ghostQ: null, target: 0, targetP: null, prev: null, since: 9 };
const mixShot = (a, b, e) => { const turn = ((b.az - a.az + 540) % 360) - 180; return { t: a.t.map((v, i) => v + (b.t[i] - v) * e), az: a.az + turn * e, el: a.el + (b.el - a.el) * e, r: a.r * (b.r / a.r) ** e }; };
function stepStage(dt) {
  const beat = beats[index]; sm.since += dt;
  const q = beat.q(t), shot = value(beat.shot, t), eq = reduced.matches ? 1 : ease(Math.min(1, sm.since / .8)), es = reduced.matches ? 1 : ease(Math.min(1, sm.since / 1.35));
  sm.q = sm.from ? q.map((v, i) => sm.from[i] + (v - sm.from[i]) * eq) : q;
  sm.shot = sm.shotFrom ? mixShot(sm.shotFrom, shot, es) : shot;
  const k = reduced.matches ? 1 : 1 - Math.exp(-dt * 7), glide = (name, to) => { sm[name] += (to - sm[name]) * k; if (Math.abs(to - sm[name]) < .003) sm[name] = to; };
  glide('arm', value(beat.arm, t)); glide('skel', value(beat.skel, t)); const g = beat.ghost?.(t); if (g) sm.ghostQ = g.q; glide('ghost', g?.a ?? 0);
  if (beat.target) sm.targetP = beat.target; glide('target', beat.target ? 1 : 0);
  const chain = stage.chain(sm.q);
  stage.render({ q: sm.q, shot: sm.shot, armAlpha: sm.arm, ghostQ: sm.ghostQ, ghostAlpha: sm.ghost, draw(ink) {
    if (sm.prev && sm.since < .45) ink.layer(1 - sm.since / .45, () => sm.prev.draw?.(ink, chain, sm.prevT));
    if (sm.targetP) drawTarget(ink, sm.targetP, sm.target);
    skeleton(ink, chain, sm.skel);
    ink.layer(reduced.matches ? 1 : Math.min(1, sm.since / .3), () => beat.draw?.(ink, chain, t));
  } });
}

// ---- Moving between beats ----
function go(i, { manual = false } = {}) {
  sm.prev = beats[index]; sm.prevT = t; sm.from = sm.q; sm.since = 0; sm.shotFrom = stage?.detached ? { ...stage.shot } : sm.shot;
  index = (i + beats.length) % beats.length; const beat = beats[index]; t = reduced.matches ? beat.dur * .72 : 0; running = !reduced.matches;
  // A view the visitor chose stays put until they move on, or let go of it for a while.
  if (stage && (manual || stage.idle > 6000)) stage.attach();
  if (manual || !boardFree) { boardFree = false; overview = false; moveBoard(fitView(beat.view), manual ? .75 : 1); }
  aim(value(beat.holes, t), .8); syncButtons(); touch(1600);
  if (manual) $('announcement').textContent = beat.name;
  history.replaceState(null, '', index ? `#${beat.id}` : location.pathname + location.search);
}
const next = () => go(index === beats.length - 1 ? 0 : index + 1, { manual: true }), prev = () => go(index - 1, { manual: true });
function toggle() { if (playing) { playing = running = false; } else { playing = running = true; if (boardFree || overview) recenter(); if (reduced.matches || t >= beats[index].dur) go(index + 1 === beats.length ? 0 : index + 1); } syncButtons(); touch(); }
function recenter() { boardFree = overview = false; moveBoard(fitView(beats[index].view), .7); syncButtons(); }
function syncButtons() {
  $('play').classList.toggle('is-playing', playing); $('play').setAttribute('aria-label', playing ? 'Pause' : 'Play');
  const back = overview || boardFree; $('whole').classList.toggle('is-back', back); $('whole').setAttribute('aria-label', back ? 'Back to this step' : 'Show the whole drawing');
}

// ---- Dragging and zooming the drawing. Clicking a part of it plays that part. ----
const pointers = new Map(); let grip = null, moved = false;
const local = e => { const r = viewport.getBoundingClientRect(); return { x: e.clientX - r.left, y: e.clientY - r.top }; };
const minScale = () => fitBounds(WHOLE, viewport.clientWidth, viewport.clientHeight, 0).scale * .6;
function hold() { if (!boardFree) { boardFree = true; overview = false; } playing = false; camT = 1; syncButtons(); }
function regrip() { const [a, b] = pointers.values(); grip = !a ? null : b ? { c: { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 }, d: Math.max(1, Math.hypot(a.x - b.x, a.y - b.y)), cam: { ...cam } } : { c: a, cam: { ...cam } }; }
const area = h => h[2] * h[3];
function beatAt(p) {
  const x = (p.x - cam.x) / cam.scale, y = (p.y - cam.y) / cam.scale; let best = null;
  beats.forEach((b, i) => { if (b.id === 'loop') return; for (const h of [0, 3, 6, 9, 12].flatMap(s => value(b.holes, s))) if (x >= h[0] && x <= h[0] + h[2] && y >= h[1] && y <= h[1] + h[3] && (!best || area(h) < area(best.h) - 1)) best = { i, h }; });
  if (!best) { const loop = beats.length - 1, h = beats[loop].holes(0)[0]; if (x >= h[0] && x <= h[0] + h[2] && y >= h[1] && y <= h[1] + h[3]) best = { i: loop, h }; }
  return best;
}
function hover(e) { const hit = e && !pointers.size ? beatAt(local(e)) : null; viewport.classList.toggle('can-play', !!hit); hint.setAttribute('d', hit ? rect(hit.h) : ''); }
viewport.addEventListener('pointerdown', e => { if (e.button) return; viewport.setPointerCapture(e.pointerId); if (!pointers.size) moved = false; pointers.set(e.pointerId, local(e)); regrip(); });
viewport.addEventListener('pointermove', e => {
  if (!pointers.has(e.pointerId)) { hover(e); return; }
  pointers.set(e.pointerId, local(e)); const [a, b] = pointers.values(); let to;
  if (b) { const c = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 }; to = zoomAt(grip.cam, grip.c, clamp(grip.cam.scale * Math.hypot(a.x - b.x, a.y - b.y) / grip.d, minScale(), 8)); to.x += c.x - grip.c.x; to.y += c.y - grip.c.y; }
  else { const dx = a.x - grip.c.x, dy = a.y - grip.c.y; if (!moved && Math.hypot(dx, dy) < 5) return; to = { ...grip.cam, x: grip.cam.x + dx, y: grip.cam.y + dy }; }
  moved = true; viewport.classList.add('dragging'); hover(null); hold(); moveBoard(to, 0);
});
function release(e) {
  if (!pointers.delete(e.pointerId)) return; regrip(); if (pointers.size) return; viewport.classList.remove('dragging');
  if (!moved && e.type === 'pointerup') { const hit = beatAt(local(e)); if (hit) go(hit.i, { manual: true }); }
}
viewport.addEventListener('pointerup', release); viewport.addEventListener('pointercancel', release); viewport.addEventListener('pointerleave', () => hover(null));
viewport.addEventListener('wheel', e => {
  e.preventDefault(); const unit = e.deltaMode === 1 ? 16 : e.deltaMode === 2 ? viewport.clientHeight : 1; hold();
  if (e.ctrlKey || e.metaKey) moveBoard(zoomAt(cam, local(e), clamp(cam.scale * Math.exp(-e.deltaY * unit * .008), minScale(), 8)), 0);
  else moveBoard({ ...cam, x: cam.x - e.deltaX * unit, y: cam.y - e.deltaY * unit }, 0);
}, { passive: false });

$('prev').addEventListener('click', prev); $('next').addEventListener('click', next); $('play').addEventListener('click', toggle);
$('whole').addEventListener('click', () => { if (overview || boardFree) recenter(); else { overview = true; moveBoard(fitView(WHOLE), .8); syncButtons(); touch(); } });
$('recenter').addEventListener('click', () => { sm.shotFrom = { ...stage.shot }; sm.since = Math.min(sm.since, 0); sm.from = sm.q; stage.attach(); touch(1600); });
document.addEventListener('keydown', e => {
  if (e.defaultPrevented || e.metaKey || e.ctrlKey || e.altKey) return;
  if (e.key === 'ArrowRight') { e.preventDefault(); next(); } else if (e.key === 'ArrowLeft') { e.preventDefault(); prev(); }
  else if (e.key === ' ' && !e.target.closest('button,a')) { e.preventDefault(); toggle(); }
  else if (e.key === 'Escape' && (overview || boardFree)) recenter();
});
addEventListener('hashchange', () => { const i = beats.findIndex(b => `#${b.id}` === location.hash); if (i >= 0 && i !== index) go(i, { manual: true }); });
for (const type of ['pointermove', 'pointerdown', 'wheel', 'keydown']) $('stage').addEventListener(type, () => touch(), { passive: true });
new ResizeObserver(() => { if (boardFree) moveBoard(cam, 0); else moveBoard(fitView(overview ? WHOLE : beats[index].view), 0); touch(); }).observe(viewport);
new ResizeObserver(() => touch()).observe($('stage'));

// ---- One clock ----
let before = performance.now();
function frame(now) {
  requestAnimationFrame(frame);
  const dt = Math.min(.1, (now - before) / 1000); before = now;
  if (!stage && !$('stage').classList.contains('is-off')) return;
  if (!running && now > dirtyUntil) return;
  const beat = beats[index];
  if (running) {
    t += dt; aim(value(beat.holes, Math.min(t, beat.dur)), beat.hop?.(t) ?? .7);
    if (t >= beat.dur) { if (playing) go(index === beats.length - 1 ? 0 : index + 1); else { t = beat.dur; running = false; touch(); } }
  }
  stepBoard(dt); stepVeil(dt); if (stage) stepStage(dt);
  $('progress').style.transform = `scaleX(${(index + clamp(t / beats[index].dur, 0, 1)) / beats.length})`;
}

addSplitter(document.querySelector('.workspace'), { name: 'ik', label: 'Resize the arm and the drawing' });
const start = Math.max(0, beats.findIndex(b => `#${b.id}` === location.hash));
index = start; if (reduced.matches) t = beats[start].dur * .72;
cam = camTo = fitView(beats[index].view); paintArt(false); aim(value(beats[index].holes, t), .1); syncButtons();
art.src = DRAWING.src;
const ready = createStage($('stage'), { onDetach: on => { $('recenter').hidden = !on; } });
Promise.all([ready, art.decode().catch(() => {})]).then(([made]) => {
  stage = made; before = performance.now(); document.body.classList.add('is-ready'); touch(2000);
  if (new URLSearchParams(location.search).has('debug')) window.__ik = { go, beats, seek: (id, at) => { go(beats.findIndex(b => b.id === id), { manual: true }); playing = false; sm.since = 9; sm.from = sm.shotFrom = null; t = at; running = false; cam = camTo = fitView(beats[index].view); camT = 1; paintArt(false); holeKey = ''; holes = []; aim(value(beats[index].holes, t), 0); veilA = beats[index].holes.length === 0 ? 0 : .86; sm.arm = value(beats[index].arm, t); sm.skel = value(beats[index].skel, t); sm.ghost = beats[index].ghost?.(t).a ?? 0; sm.target = beats[index].target ? 1 : 0; touch(400); } };
}).catch(error => { // no WebGL: the drawing takes the whole page
  console.error(error); $('stage').classList.add('is-off'); document.body.classList.add('is-ready', 'no-stage'); touch();
});
requestAnimationFrame(frame);
