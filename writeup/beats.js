// The walkthrough: each beat lights up part of the Excalidraw (holes, in drawing units) and scripts the arm to act it
// out. q(t) and draw(ink, chain, t) are pure functions of the beat's clock, so beats can be entered in any order.
import { C } from './ink.mjs';
import { A1, HYPER, Q0, add, cross, dls, fk, iterate, mix, norm, scale, solve, sub } from './kin.mjs';
import { GROUND, world } from './stage.js';

export const DRAWING = { src: './assets/visuals.svg', width: 2025.4261706952395, height: 2530.7327600337035 };
const WHOLE = [0, 0, DRAWING.width, DRAWING.height];

export const TARGET = [0.25, 0.16, 0.21];          // the lilac dot: up and left of the hand, as drawn
const T = world(TARGET), ZERO = [0, 0, 0, 0, 0];
const its = solve(Q0, TARGET), first = its[0], last = its.at(-1);
const tipAt = q => world(fk(q).positions[6]);
const plus = (q, dq, k = 1) => q.map((v, i) => v + dq[i] * k);

// ---- small clock helpers ----
const clamp01 = v => Math.max(0, Math.min(1, v));
const on = (t, a, d = .6) => { const u = clamp01((t - a) / d); return u * u * (3 - 2 * u); };
const bump = (t, a, b, d = .4) => on(t, a, d) * (1 - on(t, b, d));
const unit = v => scale(v, 1 / (norm(v) || 1));
const X = [1, 0, 0], Y = [0, 1, 0], Z = [0, 0, 1];
function arc(c, u, v, r, a0, a1, n = 26) { return Array.from({ length: n + 1 }, (_, i) => { const a = a0 + (a1 - a0) * i / n; return add(add(c, u, r * Math.cos(a)), v, r * Math.sin(a)); }); }
function lerpIts(list, x) { const i = Math.min(list.length - 1, Math.floor(x)), f = x - i; return i >= list.length - 1 ? list.at(-1).q : mix(list[i].q, list[i + 1].q, f * f * (3 - 2 * f)); }

// ---- shots: look-at, azimuth, elevation, and the radius that must fit ----
const SIDE = { t: [.2, 0, .155], az: -90, el: 3, r: .235 };
const HERO = { t: [.19, .03, .15], az: -114, el: 16, r: .25 };
const TOP = { t: [.19, .02, .1], az: -90, el: 89.9, r: .26 };
const near = (p, r, az = -90, el = 6) => ({ t: p, az, el, r });
const between = (a, b, u) => ({ t: mix(a.t, b.t, u), az: a.az + (b.az - a.az) * u, el: a.el + (b.el - a.el) * u, r: a.r * (b.r / a.r) ** u });

// ---- ink vocabulary, in the drawing's colours ----
const K0 = { p: [GROUND, ...fk(Q0).positions.slice(1).map(world)] };
const J2 = K0.p[3], TIP0 = K0.p[6];
export function skeleton(i, k, a = 1) {
  for (let j = 0; j < 6; j++) i.line(k.p[j], k.p[j + 1], { w: j ? 6 : 5, key: `bone${j}`, a });
  for (let j = 1; j < 6; j++) i.ring(k.p[j], { key: `ring${j}`, a });
  i.ring(k.p[6], { c: C.blue, key: 'tip', a });
}
export function target(i, p, a = 1) { i.dot(p, { a, px: 8.5, w: 2.4 }); }
const errArrow = (i, from, to, p = 1, a = 1) => i.arrow(from, to, { c: C.red, w: 4, p, a, key: 'err' });
const column = (i, k, j, p = 1, len = .42, a = 1) => { const v = colsOf(k)[j]; i.arrow(k.p[6], add(k.p[6], v, len), { c: C.purple, w: 4, p, a, key: `col${j}` }); };
const colsOf = k => k.axes.map((ax, j) => cross(ax, sub(k.p[6], k.p[j + 1])));
// a length, drawn as a double-headed arrow beside link j (0 = the D1 shaft)
function dim(i, k, j, p, off = .027, o = {}) {
  const d = unit(sub(k.p[j + 1], k.p[j])), n = scale(unit(cross(d, k.axes[1])), off), a = add(k.p[j], n), b = add(k.p[j + 1], n), m = mix(a, b, .5);
  if (p > .01) i.path([mix(m, a, p), mix(m, b, p)], { c: C.orange, w: 3, heads: 'both', key: `dim${j}`, ...o });
}
// rotation arrow around joint j
function spin(i, k, j, { r = .034, from = -.9, to = .9, both = true, c = C.black, a = 1, p = 1, w = 3 } = {}) {
  const ax = k.axes[j], u = j === 0 ? scale(X, -1) : j === 4 ? unit(cross(ax, Y)) : unit(sub(k.p[j + 2], k.p[j + 1])), v = cross(ax, u);
  i.path(arc(k.p[j + 1], u, v, r, from, to), { c, w, heads: both ? 'both' : 'end', key: `spin${j}`, a, p });
}
function axisLine(i, k, j, p, { len = .085, c = C.green, w = 3.4, a = 1 } = {}) { const ax = k.axes[j], o = k.p[j + 1]; if (p > .01) i.arrow(add(o, ax, -len * .7 * p), add(o, ax, len * p), { c, w, a, key: `axis${j}` }); }
const square = (i, o, u, v, s, p) => p > .01 && i.path([add(o, u, s), add(add(o, u, s), v, s), add(o, v, s)], { c: C.black, w: 2, a: p, key: 'sq' });

// ---- Jacobian columns: the table's column and its little arm, lit together ----
const COLS = [[1149, 1180, 92, 168], [1251, 1180, 84, 160], [1339, 1178, 94, 170], [1447, 1180, 92, 168], [1542, 1178, 98, 170]];
// links and x axis, then the base with its +y, then the raised hand; together they miss the labels of the arms next door
const MINI = [948.8, 1118.7, 1288.1, 1461.1, 1633.7].map(x => [[x - 27, 1447, 161, 136], [x - 81, 1578, 127, 54], [x + 40, 1394, 122, 58]]);
const columnShots = [{ t: [.17, .02, .14], az: -122, el: 42, r: .27 }, { ...SIDE, t: [.25, 0, .16], r: .245 }, { ...SIDE, t: [.26, 0, .19], r: .19 }, near([.31, 0, .24], .15), near([.34, 0, .27], .12, -128, 14)];
const columnBeats = COLS.map((col, j) => ({
  id: `column-${j}`, name: `Jacobian column ${j}`, dur: j === 4 ? 6 : 4.6, view: [845, 1050, 975, 630],
  holes: j === 4 ? [col, ...MINI[j], [1562, 1064, 146, 116]] : [col, ...MINI[j]], shot: columnShots[j], arm: .5, skel: 1,
  q: t => Q0.map((v, n) => (n === j ? v + (j === 4 ? 1.1 : .15) * Math.sin(Math.max(0, t - .7) * (j === 4 ? 2 : 3.4)) : v)),
  draw(i, k, t) {
    if (j < 4 && j > 0) i.path(arc(K0.p[j + 1], unit(sub(TIP0, K0.p[j + 1])), cross(Y, unit(sub(TIP0, K0.p[j + 1]))), norm(sub(TIP0, K0.p[j + 1])), -.15, .15), { c: C.purple, w: 2, dash: [.1, 6], a: on(t, .9), key: 'sweep' });
    if (j === 0) i.path(arc([GROUND[0], 0, TIP0[2]], X, Y, TIP0[0] - GROUND[0], -.15, .15), { c: C.purple, w: 2, dash: [.1, 6], a: on(t, .9), key: 'sweep' });
    spin(i, k, j, { c: C.purple, both: false, p: on(t, .3), r: j === 4 ? .03 : .032, from: j === 4 ? -2.4 : -.8, to: j === 4 ? 1.6 : 1 });
    if (j < 4) column(i, k, j, on(t, .6)); else { i.ring(k.p[6], { c: C.purple, fill: C.purple, key: 'still', a: on(t, .6) }); i.pulse(k.p[6], (t - 1) % 1.6 / 1.2, { c: C.purple }); }
  },
}));

// ---- the near-singular demo: an almost straight arm asked to pull straight back ----
const FLAT = [0, -.55, -.04, 0, 0], flatDir = unit(sub(fk(FLAT).positions[6], fk(FLAT).positions[2]));
const PULL = add(fk(FLAT).positions[6], flatDir, -.05), calm = solve(FLAT, PULL), wild = solve(FLAT, PULL, { lam: 1e-5, maxStep: 1e9, maxIters: 24, tol: 0 });

// ---- an unreachable point (the one in ik_solver.py): the arm stretches out and stays 44 mm short ----
const FAR = [0.32, 0.28, 0.17], far = solve(Q0, FAR);

// ---- the last half millimetre ----
const closing = plus(last.q, sub3(last.q, its.at(-2).q), -.55 / Math.max(.01, its.at(-2).err * 1000));
function sub3(a, b) { return a.map((v, n) => v - b[n]); }

// ---- the loop, one pass per iteration, each faster than the one before ----
const STAGES = [[213, 327, 712, 508], [1088, 330, 702, 512], [106, 888, 1804, 866], [264, 1775, 686, 684], [1098, 1822, 400, 212], [1158, 2082, 760, 132]];
const loopPlan = [];
{ let t = 1.5; its.slice(1, -1).forEach((it, n) => { const hop = Math.max(.075, .36 * .74 ** n); STAGES.forEach((hole, s) => { const d = s === 5 ? Math.max(.26, hop * 1.5) : hop; loopPlan.push({ t0: t, t1: t + d, s, it, n, hole }); t += d; }); }); }
const loopEnd = loopPlan.at(-1).t1, loopAt = t => loopPlan.find(p => t < p.t1) ?? loopPlan.at(-1);

const derivation = [[288, 2020, 548, 82], [281, 2104, 660, 72], [281, 2177, 350, 66], [281, 2243, 408, 66], [281, 2306, 618, 66]];

export const beats = [
  { id: 'start', name: 'The whole drawing', dur: 7, view: WHOLE, holes: [], arm: 1, skel: 0, target: T,
    shot: t => ({ ...HERO, az: -146 + 34 * on(t, 0, 7), r: .27 }),
    q: t => lerpIts(its, Math.max(0, t - 1.6) * 2.1) },

  // 1. Set "hyperparameters"
  { id: 'tolerance', name: 'Tolerance', dur: 7.5, view: [105, 0, 665, 230], holes: [[128, 64, 412, 23]], arm: t => 1 - .88 * on(t, 1.4, .8), skel: 0, target: T,
    shot: t => between(near(T, .2, -120, 18), near(T, .0006, -100, 8), on(t, .5, 2.8)),
    q: t => mix(closing, last.q, on(t, 3.9, 2)),
    draw(i, k, t) {
      const a = on(t, 2.6, .5);
      i.path(arc(T, unit([.17, -.98, 0]), unit([.98, .17, 0]), 0, 0, 1), { a: 0 });
      const r = 1e-4, u = unit([.98, -.17, 0]), v = Z;
      i.path(arc(T, u, v, r, 0, 6.4, 40), { c: C.orange, w: 3, dash: [9, 8], a, key: 'tol' });
      if (t > 2.6) errArrow(i, k.p[6], T, 1, a * (1 - on(t, 5.4, .3)));
      i.ring(k.p[6], { c: C.blue, key: 'tip', a: on(t, .2) }); i.pulse(k.p[6], (t - 5.8) / .9);
    } },
  { id: 'iterations', name: 'Maximum iterations', dur: 7.5, view: [105, 0, 665, 230], holes: [[128, 90, 608, 23]], arm: .55, skel: 1, target: world(FAR),
    shot: { t: [.2, .14, .14], az: -66, el: 22, r: .3 },
    q: t => { const x = Math.max(0, t - .6) * 4.4; return x < 13 ? lerpIts(far, x) : mix(far[290].q, far[291].q, .5 - .5 * Math.cos(x * Math.PI * .9)); },
    draw(i, k, t) {
      const J1 = k.p[2], to = world(FAR), u = unit([to[0] - k.p[1][0], to[1] - k.p[1][1], 0]), reach = .366;
      i.path(arc(J1, u, Z, reach, -.5, 1.15), { c: C.purple, w: 3, dash: [.1, 9], a: on(t, .3), key: 'reach' });
      errArrow(i, k.p[6], to, 1, on(t, .4));
      i.dial(to, 300 * clamp01((t - .6) / 5.6), { px: 48, a: on(t, .4) });
    } },
  { id: 'lambda', name: 'Damping', dur: 8, view: [105, 0, 665, 230], holes: [[128, 115, 440, 23]], arm: .6, skel: t => on(t, 3.9), target: world(PULL),
    shot: { t: [.2, 0, .16], az: -90, el: 4, r: .29 },
    q: t => lerpIts(calm, Math.max(0, t - 4.1) * 3),
    draw(i, k, t) {
      const x = Math.max(0, t - .5) * 4.6, n = Math.floor(x), a = 1 - on(t, 3.6, .4);
      for (let back = 0; back < 3 && a > .01; back++) { // undamped guesses, thrown around by 1/σ
        const it = wild[(n - back + wild.length) % wild.length]; if (n - back < 0) continue;
        const p = [GROUND, ...fk(it.q).positions.slice(1).map(world)];
        for (let j = 1; j < 6; j++) i.line(p[j], p[j + 1], { c: C.red, w: 5 - back, key: `w${n - back}${j}`, a: a * [1, .32, .12][back] });
        i.ring(p[6], { c: C.red, key: `wt${n - back}`, a: a * [1, .32, .12][back] });
      }
    } },
  { id: 'max-step', name: 'Maximum step', dur: 7, view: [105, 0, 665, 230], holes: [[128, 140, 622, 52]], arm: .75, skel: 1, target: null,
    shot: { t: [.2, .06, .12], az: -98, el: 72, r: .26 },
    q: t => { const x = Math.max(0, t - 1.9) * 1.35, n = Math.min(5, Math.floor(x)); return [Math.min(.5, n * .1 + .1 * on(x - n, 0, .45) * (n < 5)), ...Q0.slice(1)]; },
    ghost: t => ({ q: [.5 * on(t, .5, .35), ...Q0.slice(1)], a: .34 * bump(t, .4, 1.9) }),
    draw(i, k, t) {
      const c = [GROUND[0], 0, TIP0[2]], R = TIP0[0] - GROUND[0];
      i.path(arc(c, X, Y, R + .03, 0, .5), { c: C.red, w: 4, heads: 'end', dash: [10, 9], p: on(t, .5, .35), a: 1 - on(t, 1.7, .4) * .75, key: 'jump' });
      // a protractor in J0's plane, 0.1 rad per tick
      for (let n = 0; n <= 5; n++) { const d = [Math.cos(n * .1), Math.sin(n * .1), 0]; i.line(add(K0.p[1], d, R * .34), add(K0.p[1], d, R * 1.06), { c: C.orange, w: 3, a: on(t, 1.6 + n * .09, .25), key: `tick${n}` }); }
      const yaw = k.q[0]; if (t > 1.9 && yaw > .01) i.poly([...arc(K0.p[1], X, Y, R * .34, 0, yaw, 14), ...arc(K0.p[1], X, Y, R, 0, yaw, 14).reverse()], { a: .3 });
      skeleton(i, k);
    } },

  // 2a. Get All Joint Angles
  { id: 'top', name: 'Top view: the base yaws', dur: 7, view: [213, 322, 712, 520], holes: [[240, 380, 372, 134], [228, 800, 696, 34]], arm: .6, skel: 1, target: T, shot: TOP,
    q: t => [.62 * Math.sin(Math.max(0, t - 1.1) * 1.5), ...Q0.slice(1)],
    draw(i, k, t) {
      const c = [GROUND[0], 0, .12];
      i.path(arc(c, X, Y, .062, .4, 6.75, 46), { w: 3.4, p: on(t, .2, .9), key: 'base' });
      i.arrow(c, add(c, X, .37), { c: C.green, w: 3.4, p: on(t, .5), key: 'x' }); i.arrow(c, add(c, Y, .17), { c: C.green, w: 3.4, p: on(t, .5), key: 'y' });
      i.ring(k.p[1], { key: 'ring1' }); i.dot(k.p[1], { fill: C.green, w: 0, px: 2.8, a: on(t, .5) });
      i.path(arc(c, scale(X, -1), scale(Y, -1), .096, -.75, .75), { w: 4, heads: 'both', p: on(t, .9), key: 'yaw' });
    } },
  { id: 'wrist', name: 'The wrist rolls in place', dur: 5.5, view: [392, 376, 260, 180], holes: [[498, 424, 112, 64]], arm: .7, skel: 1, target: null,
    shot: near([.335, 0, .266], .105, -132, 14),
    q: t => [...Q0.slice(0, 4), 1.25 * Math.sin(Math.max(0, t - .7) * 1.9)],
    draw(i, k, t) { for (const s of [0, Math.PI]) i.path(arc(k.p[5], unit(cross(k.axes[4], Y)), Y, .034, s + .5, s + 2.3), { w: 3.4, heads: 'both', p: on(t, .3), key: `roll${s}` }); i.pulse(k.p[6], (t - 1.2) % 2 / 1.2); } },
  { id: 'side', name: 'Side view: link lengths', dur: 8.5, view: [226, 536, 320, 262], holes: [[228, 546, 288, 244]], arm: .42, skel: 1, target: T, shot: SIDE, q: () => Q0,
    draw(i, k, t) {
      i.arrow(GROUND, add(GROUND, Z, .26), { c: C.green, w: 3, p: on(t, .3), key: 'z' }); i.arrow(GROUND, add(GROUND, X, .345), { c: C.green, w: 3, p: on(t, .6), key: 'x' });
      i.dotted([k.p[6][0], 0, 0], k.p[6], { c: C.purple, p: 1, a: on(t, 1.1), key: 'drop' });
      for (let j = 0; j < 6; j++) { const a = 1.7 + j * .9; dim(i, k, j, on(t, a, .55), j ? .03 : .03); if (t > a) { i.pulse(k.p[j + 1], (t - a) / .8, { c: j < 5 ? C.red : C.blue }); } }
      skeleton(i, k);
    } },
  { id: 'convention', name: 'Sign convention', dur: 7, view: [640, 372, 250, 130], holes: [[654, 383, 220, 104]], arm: .6, skel: 1, target: null, shot: near([J2[0] + .02, 0, J2[2]], .16),
    q: t => [0, 0, -.62 * Math.sin(Math.max(0, t - 1.1) * 1.35), 0, 0],
    draw(i, k, t) {
      const o = k.p[3];
      for (const [d, n] of [[X, 0], [Z, 1], [scale(Z, -1), 2]]) i.dotted(add(o, d, .02), add(o, d, .11), { c: C.purple, a: on(t, .25 + n * .15), key: `d${n}` });
      i.path(arc(o, X, Z, .058, Math.PI - .35, .35), { c: C.blue, w: 5, heads: 'both', p: on(t, .7), key: 'sign' });
      const a = -k.q[2]; if (Math.abs(a) > .02) i.poly([o, ...arc(o, X, Z, .046, 0, a, 12)], { c: C.blue, a: .18 });
      i.ring(o, { key: 'ring3' });
    } },
  { id: 'ticks', name: 'Ticks to radians', dur: 8, view: [520, 505, 395, 260], holes: [[545, 522, 352, 180], [533, 698, 366, 54]], arm: .62, skel: 1, target: null, shot: t => between(SIDE, { ...SIDE, t: [.21, 0, .14], r: .25 }, 0),
    q: t => [0, 0, -.785 * on(t, 2.7, 1.4), 0, 0],
    draw(i, k, t) {
      const order = [.6, 1.2, 2.5, 4.5, 5.1];
      order.forEach((a, j) => { i.pulse(k.p[j + 1], (t - a) / .9, { c: C.orange }); if (j !== 2) axisLine(i, k, j, bump(t, a, a + .9, .3), { c: C.orange, len: .05 }); });
      const o = k.p[3], a = -k.q[2];
      i.line(o, add(o, X, .2), { w: 3, dash: [8, 8], a: on(t, 2.4) * .8, key: 'zero' });
      if (a > .02) { i.poly([o, ...arc(o, X, Z, .1, 0, a, 16)], { a: .2 }); i.path(arc(o, X, Z, .1, 0, a, 16), { c: C.orange, w: 4, heads: 'end', key: 'q2' }); i.ring(o, { key: 'ring3' }); }
    } },

  // 2b. Get All Joint Positions & Rotations
  { id: 'axes', name: 'Which axis each joint turns about', dur: 8, view: [1392, 494, 396, 130], holes: [[1406, 512, 366, 44]], arm: .55, skel: 1, target: null, shot: { t: [.21, 0, .16], az: -128, el: 22, r: .235 },
    q: t => Q0.map((v, j) => { const s = t - .5 - j * 1.45; return s > 0 && s < 1.45 ? v + (j === 4 ? 1 : .2) * Math.sin(s / 1.45 * Math.PI * 2) : v; }),
    draw(i, k, t) { for (let j = 0; j < 5; j++) { const s = .4 + j * 1.45, lit = bump(t, s, s + 1.35, .25); axisLine(i, k, j, on(t, s), { a: .35 + .65 * lit, w: 3 + 2 * lit, len: j === 4 ? .1 : .085 }); if (lit > .02) spin(i, k, j, { a: lit, r: .036 }); } } },
  { id: 'shaft', name: 'The first position', dur: 4.6, view: [1392, 545, 396, 130], holes: [[1441, 565, 284, 36]], arm: .35, skel: 0, target: null, shot: near([.06, 0, .075], .125, -108, 12), q: () => Q0,
    draw(i, k, t) {
      const p = on(t, .7, 1.1); i.dot(GROUND, { px: 6, fill: C.black, w: 0 });
      if (p > .01) i.line(GROUND, mix(GROUND, k.p[1], p), { w: 6, key: 'bone0' });
      dim(i, k, 0, on(t, 1.5)); i.ring(k.p[1], { key: 'ring1', s: on(t, 1.6, .35) }); i.pulse(k.p[1], (t - 1.75) / .9, { c: C.orange });
    } },
  { id: 'chain', name: 'Each joint from the one before', dur: 8.4, view: [1400, 595, 385, 160], holes: [[1424, 612, 342, 128]], arm: .35, skel: 0, target: null, shot: t => between(near([.1, 0, .12], .13, -106, 10), { ...SIDE, az: -100, el: 8 }, on(t, .9, 5.5)), q: () => Q0,
    draw(i, k, t) {
      const at = j => .7 + (j - 1) * 1.35;
      for (let j = 0; j < 6; j++) { const p = j ? on(t, at(j), .75) : 1; if (p > .01) i.line(k.p[j], mix(k.p[j], k.p[j + 1], p), { w: 6, key: `bone${j}` }); }
      for (let j = 1; j < 6; j++) { const s = at(j); const b = bump(t, s + .2, s + 1.25, .25); if (b > .01) dim(i, k, j, on(t, s + .15, .5), .032, { c: C.black, a: b }); }
      for (let j = 1; j <= 6; j++) { const s = j === 1 ? -1 : at(j - 1) + .65; i.ring(k.p[j], { c: j === 6 ? C.blue : C.red, key: j === 6 ? 'tip' : `ring${j}`, s: on(t, s, .3) }); if (j > 1) i.pulse(k.p[j], (t - s - .1) / .8, { c: j === 6 ? C.blue : C.red, px: 34 }); }
    } },
  { id: 'outputs', name: 'Positions and rotations', dur: 7.5, view: [1325, 590, 690, 270], holes: t => (t < 5 ? [[1335, 743, 440, 58]] : [[1335, 743, 440, 58], [1766, 610, 216, 166]]), arm: .4, skel: 1, target: null, shot: t => between({ ...HERO, az: -118, r: .235 }, near(TIP0, .12, -112, 12), on(t, 4.9, 1.3)), q: () => Q0,
    draw(i, k, t) {
      k.p.forEach((p, j) => i.pulse(p, (t - .4 - j * .24) / .8, { c: j && j < 6 ? C.red : C.blue, px: 34 })); i.dot(GROUND, { px: 6, fill: C.blue, w: 0, a: on(t, .3) });
      for (let j = 0; j < 5; j++) { const s = 2.3 + j * .4, R = k.rotations[j]; for (let c = 0; c < 3; c++) i.arrow(k.p[j + 1], add(k.p[j + 1], R.map(r => r[c]), .042), { c: C.green, w: 2.6, p: on(t, s + c * .08, .4), a: 1 - on(t, 5, .5) * .7, key: `R${j}${c}` }); }
      skeletonRings(i, k); i.pulse(k.p[6], (t - 5.4) / 1); i.pulse(k.p[6], (t - 6.2) / 1);
    } },

  // 2c. Calculate Error and Jacobian
  { id: 'error', name: 'The error', dur: 5.2, view: [195, 928, 660, 150], holes: [[209, 946, 612, 58]], arm: .6, skel: 1, target: T, shot: { t: [.28, .07, .25], az: -118, el: 20, r: .16 }, q: () => Q0,
    draw(i, k, t) { errArrow(i, k.p[6], T, on(t, .9, .9)); i.ring(k.p[6], { c: C.blue, key: 'tip' }); target(i, T); i.pulse(T, (t - 1.8) / .9, { c: C.red }); } },
  { id: 'axis', name: 'The axis of J2', dur: 6, view: [200, 1062, 890, 270], holes: [[211, 1112, 520, 58], [211, 1168, 812, 152]], arm: .45, skel: 1, target: null, shot: { t: [J2[0] + .02, .01, J2[2] + .02], az: -138, el: 24, r: .14 },
    q: t => [0, 0, -.785 + .16 * Math.sin(Math.max(0, t - 2) * 3) * bump(t, 2, 5.4, .3), 0, 0],
    draw(i, k, t) { axisLine(i, k, 2, on(t, .6, .8), { c: C.blue, w: 5, len: .1 }); if (t > 1.6) spin(i, k, 2, { c: C.blue, both: false, r: .04, p: on(t, 1.6) }); i.ring(k.p[3], { key: 'ring3' }); } },
  { id: 'lever', name: 'The lever arm', dur: 5, view: [200, 1290, 660, 130], holes: [[213, 1312, 618, 66]], arm: .45, skel: 1, target: null, shot: { t: [.26, 0, .2], az: -116, el: 14, r: .175 }, q: () => Q0,
    draw(i, k, t) { axisLine(i, k, 2, 1, { c: C.blue, w: 4, len: .085, a: .55 }); lever(i, k, on(t, .7, 1)); i.ring(k.p[3], { key: 'ring3' }); } },
  { id: 'cross', name: 'Axis cross lever arm', dur: 6.4, view: [200, 1380, 500, 140], holes: [[213, 1388, 372, 116]], arm: .4, skel: 1, target: null, shot: t => ({ t: [.275, 0, .205], az: -126 + 16 * on(t, 0, 6), el: 22, r: .185 }), q: () => Q0,
    draw(i, k, t) {
      const a = k.axes[2], s = .085; i.poly([k.p[3], add(k.p[3], a, s), add(k.p[6], a, s), k.p[6]], { a: .15 * on(t, .9) });
      axisLine(i, k, 2, 1, { c: C.blue, w: 4.6, len: s }); lever(i, k, 1);
      i.arrow(k.p[6], add(k.p[6], a, s * on(t, .6, .6) + .001), { c: C.blue, w: 3, a: .45 * on(t, .6), key: 'a2t' });
      i.arrow(k.p[6], add(k.p[6], colsOf(k)[2], .5), { c: C.red, w: 5, p: on(t, 1.9, .9), key: 'J2' });
      const back = unit(sub(k.p[3], k.p[6])), out = unit(colsOf(k)[2]); square(i, k.p[6], back, out, .024, on(t, 2.8)); square(i, k.p[6], a, out, .024, on(t, 3));
      i.ring(k.p[3], { key: 'ring3' }); i.ring(k.p[6], { c: C.blue, key: 'tip' });
    } },
  { id: 'nudge', name: 'Nudging only q2', dur: 6.5, view: [198, 1490, 500, 150], holes: [[211, 1502, 392, 120]], arm: .6, skel: 1, target: null, shot: { ...SIDE, t: [.31, 0, .2], r: .195 },
    q: t => [0, 0, -.785 + .17 * Math.sin(Math.max(0, t - .9) * 2.7), 0, 0],
    ghost: t => ({ q: Q0, a: .22 * on(t, .8) }),
    draw(i, k, t) {
      const o = K0.p[3], u = unit(sub(TIP0, o)), v = cross(Y, u), R = norm(sub(TIP0, o)), d = k.q[2] - Q0[2];
      i.path(arc(o, u, v, R, -.32, .32), { c: C.red, w: 2.4, dash: [.1, 7], a: on(t, .6), key: 'sweep' });
      if (Math.abs(d) > .01) i.poly([o, ...arc(o, u, v, R, 0, d, 10)], { c: C.red, a: .14 });
      i.arrow(TIP0, add(TIP0, colsOf(K0k)[2], .5), { c: C.red, w: 5, p: on(t, .3), key: 'J2' }); i.ring(k.p[3], { key: 'ring3' }); i.ring(k.p[6], { c: C.blue, key: 'tip' });
    } },
  ...columnBeats,

  // 2d. Calculate Δq (hairy math)
  { id: 'taylor', name: 'A straight-line guess at a curved path', dur: 8, view: [270, 1800, 690, 190], holes: [[280, 1818, 660, 56]], arm: .5, skel: 1, target: null, shot: { t: [.27, .05, .22], az: -122, el: 24, r: .2 }, q: () => Q0,
    ghost: t => ({ q: plus(Q0, first.raw, taylorU(t)), a: .3 * on(t, .5) }),
    draw(i, k, t) {
      const u = taylorU(t), lin = add(TIP0, colsOf(K0k).reduce((s, c, j) => add(s, c, first.raw[j]), [0, 0, 0]), u), true_ = tipAt(plus(Q0, first.raw, u));
      i.path(Array.from({ length: 24 }, (_, n) => tipAt(plus(Q0, first.raw, u * n / 23))), { c: C.black, w: 4, heads: 'end', key: 'fk' });
      i.arrow(TIP0, lin, { c: C.purple, w: 4, key: 'lin' }); i.line(lin, true_, { c: C.red, w: 4, dash: [6, 7], a: on(u, .25, .2), key: 'gap' }); i.ring(k.p[6], { c: C.blue, key: 'tip' });
    } },
  { id: 'reach', name: 'The columns add up to the error', dur: 7.5, view: [300, 1850, 640, 130], holes: [[343, 1873, 542, 32], [421, 1898, 146, 46]], arm: .5, skel: 1, target: T, shot: { t: [.29, .08, .25], az: -126, el: 26, r: .145 }, q: () => Q0,
    draw(i, k, t) { errArrow(i, k.p[6], T, on(t, .4)); chainColumns(i, first.raw, j => on(t, 1.4 + j * 1.1, .8)); target(i, T); i.ring(k.p[6], { c: C.blue, key: 'tip' }); } },
  { id: 'task', name: 'Get close, but keep the step small', dur: 8.5, view: [275, 1888, 650, 140], holes: [[289, 1940, 548, 72], [732, 1905, 172, 52]], arm: .5, skel: 1, target: T, shot: { t: [.27, .06, .22], az: -122, el: 22, r: .195 }, q: () => Q0,
    ghost: t => ({ q: plus(Q0, stepFor(lamAt(t))), a: .36 * on(t, .4) }),
    draw(i, k, t) { const dq = stepFor(lamAt(t)), end = add(TIP0, colsOf(K0k).reduce((s, c, j) => add(s, c, dq[j]), [0, 0, 0]), 1); errArrow(i, end, T, on(t, .5)); i.arrow(TIP0, end, { c: C.purple, w: 5, key: 'jdq' }); target(i, T); i.ring(k.p[6], { c: C.blue, key: 'tip' }); } },
  { id: 'derive', name: 'Solving for the step', dur: 14, view: [262, 2005, 700, 380], holes: t => [derivation[Math.min(4, Math.floor(t / 2.8))]], arm: .5, skel: 1, target: T, shot: t => ({ t: [.27, .06, .22], az: -122 + 26 * on(t, 0, 14), el: 22, r: .2 }), q: () => Q0,
    ghost: t => ({ q: plus(Q0, first.raw, on(t, .6, 12)), a: .32 }),
    draw(i, k, t) { const dq = scaleQ(first.raw, on(t, .6, 12)), end = add(TIP0, colsOf(K0k).reduce((s, c, j) => add(s, c, dq[j]), [0, 0, 0]), 1); errArrow(i, end, T); i.arrow(TIP0, end, { c: C.purple, w: 5, key: 'jdq' }); target(i, T); i.ring(k.p[6], { c: C.blue, key: 'tip' }); } },
  { id: 'solution', name: 'The step', dur: 4.6, view: [262, 2290, 700, 170], holes: [[440, 2380, 300, 50]], arm: .6, skel: 1, target: T, shot: HERO, q: () => Q0,
    ghost: t => ({ q: plus(Q0, first.raw), a: .34 + .16 * Math.sin(t * 4) }),
    draw(i, k, t) { jointArcs(i, k, first.raw, on(t, .4, .9)); } },

  { id: 'clamp', name: 'Clamp the step', dur: 6.5, view: [1060, 1795, 480, 270], holes: [[1099, 1822, 398, 212]], arm: .7, skel: 1, target: T, shot: { ...HERO, r: .235 }, q: () => Q0,
    ghost: t => ({ q: plus(Q0, first.raw, 1 - (1 - HYPER.maxStep / first.m) * on(t, 1.8, 1.2)), a: .42 }),
    draw(i, k, t) { const s = 1 - (1 - HYPER.maxStep / first.m) * on(t, 1.8, 1.2); jointArcs(i, k, first.raw, s, C.blue); i.path(Array.from({ length: 22 }, (_, n) => tipAt(plus(Q0, first.raw, n / 21))), { c: C.red, w: 3, dash: [7, 8], a: .8, key: 'full' }); i.arrow(TIP0, tipAt(plus(Q0, first.raw, s)), { c: C.blue, w: 5, key: 'step' }); i.ring(k.p[6], { c: C.blue, key: 'tip' }); } },
  { id: 'update', name: 'Take the step', dur: 5.4, view: [1130, 2040, 800, 220], holes: [[1158, 2082, 762, 134]], arm: 1, skel: 1, target: T, shot: { ...HERO, r: .235 },
    q: t => mix(Q0, first.next, on(t, 1.2, 1.1)),
    ghost: t => ({ q: first.next, a: .42 * (1 - on(t, 1.9, .4)) }),
    draw(i, k, t) { trail(i, 1, on(t, 1.2)); errArrow(i, k.p[6], T, 1, .9); i.ring(k.p[6], { c: C.blue, key: 'tip' }); i.pulse(k.p[6], (t - 2.3) / .9); } },

  // for _ in range(max_iters)
  { id: 'loop', name: 'Loop until it gets there', veil: .72, dur: loopEnd + 5.5, view: WHOLE, skel: t => 1 - on(t, loopEnd + 1.2, .8), target: T,
    holes: t => (t < 1.5 ? [[732, 206, 598, 72]] : t < loopEnd ? [loopAt(t).hole] : t < loopEnd + 2.6 ? [[128, 64, 412, 23]] : []),
    hop: t => (t > 1.5 && t < loopEnd ? Math.min(.24, (loopAt(t).t1 - loopAt(t).t0) * .7) : .6),
    arm: t => .72 + .28 * on(t, loopEnd + .6, 1), shot: t => ({ ...HERO, az: -114 + 40 * on(t, 1, loopEnd + 2), el: 18, r: .235 }),
    q(t) { if (t >= loopEnd) return last.q; const p = loopAt(t); return p.s < 5 ? p.it.q : mix(p.it.q, p.it.next, on(t, p.t0, p.t1 - p.t0)); },
    ghost(t) { const p = loopAt(t); return { q: p.it.next, a: t > 1.5 && t < loopEnd && p.s >= 3 ? .34 : 0 }; },
    draw(i, k, t) {
      const p = loopAt(t), live = t < loopEnd && t > 1.5; trail(i, Math.max(1, live ? p.n + 1 : its.length - 1), 1, 1 - on(t, loopEnd + 2.4, .8));
      if (live && p.s >= 2 && p.s < 4) for (let j = 0; j < 4; j++) column(i, k, j, 1, .26, .85);
      if (t < loopEnd) errArrow(i, k.p[6], T, 1, live && p.s < 2 ? .35 : 1);
      if (t < loopEnd + 1.4) i.ring(k.p[6], { c: C.blue, key: 'tip' });
      i.pulse(T, (t - loopEnd - .1) / 1.1); i.pulse(T, (t - loopEnd - .6) / 1.1, { c: C.green, px: 64 });
    } },
];

// ---- pieces the later beats share ----
const K0k = { p: K0.p, axes: fk(Q0).axes };
function lever(i, k, p) { if (p > .01) i.arrow(k.p[3], k.p[6], { c: C.orange, w: 5.5, p, key: 'lever' }); for (const j of [4, 5]) i.ring(k.p[j], { key: `ring${j}` }); }
function skeletonRings(i, k) { for (let j = 1; j < 6; j++) i.ring(k.p[j], { key: `ring${j}` }); i.ring(k.p[6], { c: C.blue, key: 'tip' }); }
function taylorU(t) { return .12 * on(t, .5, .7) + .8 * on(t, 2, 2.2) - .8 * on(t, 5.8, 1.2); }
function lamAt(t) { return .03 * (22 ** (on(t, 1.4, 2.4) - on(t, 5.2, 2))); }
function stepFor(lam) { return dls(first.J, first.e, lam); }
function scaleQ(q, k) { return q.map(v => v * k); }
// JΔq drawn as its columns, head to tail
function chainColumns(i, dq, grow) { let at = TIP0; colsOf(K0k).slice(0, 4).forEach((c, j) => { const p = grow(j), next = add(at, c, dq[j]); if (p > .01) i.arrow(at, next, { c: C.purple, w: 4.4, p, key: `sum${j}` }); at = next; }); }
// each joint's share of the step, as an arc from its current link
function jointArcs(i, k, dq, s, c = C.blue) {
  for (let j = 0; j < 4; j++) {
    const a = dq[j] * s; if (Math.abs(a) < .012) continue;
    const o = k.p[j + 1], u = unit(sub(j ? k.p[j + 2] : [k.p[6][0], k.p[6][1], o[2]], o)), v = cross(k.axes[j], u), r = j ? .062 : .09;
    i.poly([o, ...arc(o, u, v, r, 0, a, 14)], { c, a: .2 }); i.path(arc(o, u, v, r, 0, a, 14), { c, w: 4, heads: 'end', key: `share${j}` });
  }
  skeletonRings(i, k);
}
function trail(i, n, grow = 1, a = 1) {
  const pts = its.slice(0, n + 1).map(it => world(it.f.positions[6]));
  if (pts.length > 1) i.path(pts, { c: C.blue, w: 2.4, dash: [.1, 7], p: n === 1 ? grow : 1, a: a * .8, key: 'trail' });
  pts.slice(0, -1).forEach((p, j) => i.dot(p, { fill: C.blue, w: 0, px: 3.6, a, key: `tr${j}` }));
}
