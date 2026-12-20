// The solver from the drawing, ported line for line from robot.py / kinematics.py / docs/forward_kinematics.md.
// Everything the 3D view shows (poses, lever arms, Jacobian columns, steps) is computed here, live.
export const D1 = 0.062, A1 = 0.030, L1 = 0.116, L2 = 0.135, L3 = 0.060, L_GRIP = 0.055;
export const LINKS = [A1, L1, L2, L3, L_GRIP];
export const HYPER = { tol: 1e-4, maxIters: 300, lam: 0.03, maxStep: 0.1 };
export const Q0 = [0, 0, -0.785, 0, 0];

const rotX = t => { const c = Math.cos(t), s = Math.sin(t); return [[1, 0, 0], [0, c, -s], [0, s, c]]; };
const rotY = t => { const c = Math.cos(t), s = Math.sin(t); return [[c, 0, s], [0, 1, 0], [-s, 0, c]]; };
const rotZ = t => { const c = Math.cos(t), s = Math.sin(t); return [[c, -s, 0], [s, c, 0], [0, 0, 1]]; };
const JOINT_ROT = [rotZ, rotY, rotY, rotY, rotX], LOCAL_AXIS = [2, 1, 1, 1, 0];
const matmul = (A, B) => A.map(r => B[0].map((_, j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
export const add = (a, b, k = 1) => [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
export const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const norm = a => Math.hypot(...a);
export const mix = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);

// 2b. positions [7, 3] and rotations [5, 3, 3]
export function fk(q) {
  const positions = [[0, 0, 0], [0, 0, D1]], rotations = [];
  let R = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let i = 0; i < 5; i++) {
    R = matmul(R, JOINT_ROT[i](q[i]));
    rotations.push(R);
    positions.push(add(positions[i + 1], [R[0][0], R[1][0], R[2][0]], LINKS[i]));
  }
  return { positions, rotations, axes: rotations.map((M, i) => M.map(r => r[LOCAL_AXIS[i]])) };
}

// 2c. column i = axis_i × (positions[6] − joint_i)
export function jacobian(f) { return f.axes.map((a, i) => cross(a, sub(f.positions[6], f.positions[i + 1]))); }

// 2d. Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
export function dls(cols, e, lam) {
  const A = [0, 1, 2].map(i => [0, 1, 2].map(j => cols.reduce((s, c) => s + c[i] * c[j], 0) + (i === j ? lam * lam : 0)));
  const det = (m) => m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const d = det(A), y = [0, 1, 2].map(k => det(A.map((r, i) => r.map((v, j) => (j === k ? e[i] : v)))) / d);
  return cols.map(c => c[0] * y[0] + c[1] * y[1] + c[2] * y[2]);
}

// One pass of the purple loop.
export function iterate(q, target, { lam, maxStep } = HYPER) {
  const f = fk(q), e = sub(target, f.positions[6]), J = jacobian(f), raw = dls(J, e, lam);
  const m = Math.max(...raw.map(Math.abs)), dq = m > maxStep ? raw.map(v => v * maxStep / m) : raw;
  return { q, f, e, err: norm(e), J, raw, m, dq, next: q.map((v, i) => v + dq[i]) };
}
export function solve(q, target, opts = HYPER) {
  const its = [];
  for (let k = 0; k < (opts.maxIters ?? HYPER.maxIters); k++) {
    const it = iterate(q, target, opts);
    its.push(it);
    if (it.err < (opts.tol ?? HYPER.tol)) break;
    q = it.next;
  }
  return its;
}
