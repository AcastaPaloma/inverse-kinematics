// Excalidraw ink over the 3D view: 3D points are projected to the panel and drawn with slightly wobbly
// strokes, in the drawing's own colours. Every stroke has a fixed seed, so lines follow the arm without flickering.
export const C = { red: '#e03131', blue: '#1971c2', orange: '#f08c00', green: '#2f9e44', purple: '#6741d9', violet: '#9c36b5', black: '#1e1e1e', lilac: '#d0bfff', paper: '#ffffff' };
const hash = s => { let h = 2166136261; for (let i = 0; i < s.length; i++) h = Math.imul(h ^ s.charCodeAt(i), 16777619); return h >>> 0; };
const rnd = seed => () => { seed |= 0; seed = seed + 0x6D2B79F5 | 0; let t = Math.imul(seed ^ seed >>> 15, 1 | seed); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296 - .5; };

export function createInk(canvas) {
  const ctx = canvas.getContext('2d');
  let W = 1, H = 1, dpr = 1, camera = null, fade = 1, unit = 1;
  const v = { x: 0, y: 0 };
  // meters → panel pixels; null when behind the camera
  function P(p) {
    const q = camera.project(p);
    return q && { x: q[0], y: q[1], k: q[2] };
  }
  function trace(pts, jitter, r) {
    const j = () => r() * jitter * 2;
    ctx.beginPath(); ctx.moveTo(pts[0].x + j(), pts[0].y + j());
    if (pts.length === 2) {
      const [a, b] = pts, dx = b.x - a.x, dy = b.y - a.y, len = Math.hypot(dx, dy) || 1, bow = r() * Math.min(5, len * .025);
      const nx = -dy / len, ny = dx / len;
      ctx.bezierCurveTo(a.x + dx * .33 + nx * bow + j(), a.y + dy * .33 + ny * bow + j(), a.x + dx * .7 + nx * bow + j(), a.y + dy * .7 + ny * bow + j(), b.x + j(), b.y + j());
    } else {
      for (let i = 1; i < pts.length - 1; i++) ctx.quadraticCurveTo(pts[i].x + j() * .5, pts[i].y + j() * .5, (pts[i].x + pts[i + 1].x) / 2, (pts[i].y + pts[i + 1].y) / 2);
      ctx.lineTo(pts.at(-1).x + j(), pts.at(-1).y + j());
    }
  }
  // Two overlapping passes, like Excalidraw; a paper-coloured casing keeps strokes readable over the arm.
  function stroke(shapes, { c = C.black, w = 3, a = 1, key = '', dash = null, halo = true }) {
    const width = w * unit, jitter = Math.min(1.3, .35 + width * .12) * unit;
    ctx.save(); ctx.lineCap = ctx.lineJoin = 'round';
    for (const pass of halo ? ['halo', 'ink'] : ['ink']) {
      ctx.globalAlpha = a * fade * (pass === 'halo' ? .8 : 1);
      ctx.strokeStyle = pass === 'halo' ? C.paper : c; ctx.lineWidth = pass === 'halo' ? width + 4.5 * unit : width;
      ctx.setLineDash(pass === 'ink' && dash ? dash.map(d => d * unit) : []);
      shapes.forEach((pts, i) => { for (let n = 0; n < (dash ? 1 : 2); n++) { trace(pts, n ? jitter : jitter * .6, rnd(hash(key) + i * 7 + n * 131)); ctx.stroke(); } });
    }
    ctx.restore();
  }
  function cut(pts, p) { // the first p of a polyline, by length
    if (p >= 1) return pts;
    let total = 0; const seg = pts.slice(1).map((b, i) => { const d = Math.hypot(b.x - pts[i].x, b.y - pts[i].y); total += d; return d; });
    let left = total * p; const out = [pts[0]];
    for (let i = 0; i < seg.length; i++) {
      if (left <= seg[i]) { const t = seg[i] ? left / seg[i] : 0; out.push({ x: pts[i].x + (pts[i + 1].x - pts[i].x) * t, y: pts[i].y + (pts[i + 1].y - pts[i].y) * t }); break; }
      out.push(pts[i + 1]); left -= seg[i];
    }
    return out;
  }
  const length = pts => pts.slice(1).reduce((s, b, i) => s + Math.hypot(b.x - pts[i].x, b.y - pts[i].y), 0);
  function head(pts, w) {
    const b = pts.at(-1); let i = pts.length - 2;
    while (i > 0 && Math.hypot(b.x - pts[i].x, b.y - pts[i].y) < 7 * unit) i--;
    const a = pts[i], len = length(pts), an = Math.atan2(b.y - a.y, b.x - a.x), s = Math.min((8 + w * 2.1) * unit, len * .45);
    return [2.68, -2.68].map(d => [b, { x: b.x + Math.cos(an + d) * s, y: b.y + Math.sin(an + d) * s }]);
  }
  // 3D polyline with optional heads; p draws it on
  function path(points, o = {}) {
    const { p = 1, a = 1, heads = 'none', w = 3 } = o;
    if (p <= .002 || a <= .01) return;
    let pts = points.map(P); if (pts.some(q => !q)) return;
    pts = cut(pts, p);
    if (pts.length < 2) return;
    const shapes = [pts];
    if (length(pts) > 7 * unit) {
      if (heads === 'end' || heads === 'both') shapes.push(...head(pts, w));
      if (heads === 'both') shapes.push(...head([...pts].reverse(), w));
    }
    if (o.dash) { stroke([pts], o); if (shapes.length > 1) stroke(shapes.slice(1), { ...o, key: `${o.key}h`, dash: null }); } else stroke(shapes, o);
  }
  const line = (a, b, o) => path([a, b], o);
  const arrow = (a, b, o) => path([a, b], { heads: 'end', ...o });
  const dotted = (a, b, o) => path([a, b], { dash: [.1, 9], w: 4, ...o });
  // The drawing's joint: a thick, not quite round ring with paper inside.
  function ring(p, { c = C.red, r = .0088, a = 1, s = 1, key = '', fill = C.paper } = {}) {
    const q = P(p); if (!q || a <= .01 || s <= .01) return;
    const R = Math.max(6.5 * unit, Math.min(15 * unit, r * q.k)) * s, j = rnd(hash(key)), w = R * .46;
    ctx.save(); ctx.globalAlpha = a * fade;
    ctx.beginPath(); ctx.arc(q.x, q.y, R + w * .5 + 1.6 * unit, 0, 7); ctx.fillStyle = C.paper; ctx.globalAlpha *= .85; ctx.fill(); ctx.globalAlpha = a * fade;
    ctx.beginPath(); ctx.arc(q.x, q.y, R, 0, 7); ctx.fillStyle = fill; ctx.fill();
    ctx.strokeStyle = c; ctx.lineJoin = 'round';
    for (let n = 0; n < 2; n++) {
      ctx.lineWidth = w * (n ? .8 : 1); ctx.beginPath();
      const pts = Array.from({ length: 9 }, (_, i) => { const t = i / 9 * Math.PI * 2 + n, rr = R * (1 + j() * .16); return { x: q.x + Math.cos(t) * rr, y: q.y + Math.sin(t) * rr }; });
      pts.forEach((b, i) => { const nx = pts[(i + 1) % 9], mx = (b.x + nx.x) / 2, my = (b.y + nx.y) / 2; if (!i) { const l = pts[8]; ctx.moveTo((l.x + b.x) / 2, (l.y + b.y) / 2); } ctx.quadraticCurveTo(b.x, b.y, mx, my); });
      ctx.closePath(); ctx.stroke();
    }
    ctx.restore();
  }
  function dot(p, { c = C.black, fill = C.lilac, px = 8, w = 2, a = 1, s = 1, key = 'dot' } = {}) {
    const q = P(p); if (!q || a <= .01) return;
    const R = px * unit * s; ctx.save(); ctx.globalAlpha = a * fade;
    ctx.beginPath(); ctx.arc(q.x, q.y, R, 0, 7); ctx.fillStyle = fill; ctx.fill();
    if (w) { ctx.strokeStyle = c; ctx.lineWidth = w * unit; ctx.stroke(); }
    ctx.restore();
  }
  function pulse(p, t, { c = C.blue, px = 46, a = 1 } = {}) { // a ring that opens once, t in 0..1
    const q = P(p); if (!q || t <= 0 || t >= 1) return;
    ctx.save(); ctx.globalAlpha = a * fade * (1 - t) ** 1.4; ctx.strokeStyle = c; ctx.lineWidth = 4 * unit * (1 - t * .6);
    ctx.beginPath(); ctx.arc(q.x, q.y, (10 + (px - 10) * (1 - (1 - t) ** 3)) * unit, 0, 7); ctx.stroke(); ctx.restore();
  }
  function poly(points, { c = C.orange, a = .16 } = {}) {
    const pts = points.map(P); if (pts.some(q => !q) || a <= .005) return;
    ctx.save(); ctx.globalAlpha = a * fade; ctx.fillStyle = c; ctx.beginPath();
    pts.forEach((q, i) => i ? ctx.lineTo(q.x, q.y) : ctx.moveTo(q.x, q.y)); ctx.closePath(); ctx.fill(); ctx.restore();
  }
  function dial(p, value, { n = 300, px = 40, c = C.orange, a = 1 } = {}) { // n ticks around a point, the first `value` of them inked
    const q = P(p); if (!q || a <= .01) return;
    ctx.save(); ctx.lineWidth = 1.15 * unit;
    for (const [from, to, colour, al] of [[value, n, '#c9c6bd', .7], [0, value, c, 1]]) {
      ctx.globalAlpha = a * fade * al; ctx.strokeStyle = colour; ctx.beginPath();
      for (let i = Math.floor(from); i < to; i++) { const t = -Math.PI / 2 + i / n * Math.PI * 2, r0 = (px - 4) * unit, r1 = (px + 4) * unit; ctx.moveTo(q.x + Math.cos(t) * r0, q.y + Math.sin(t) * r0); ctx.lineTo(q.x + Math.cos(t) * r1, q.y + Math.sin(t) * r1); }
      ctx.stroke();
    }
    ctx.restore();
  }
  return {
    P, path, line, arrow, dotted, ring, dot, pulse, poly, dial,
    begin(cam, w, h, ratio) {
      camera = cam; dpr = ratio;
      if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
      W = w; H = h; unit = Math.max(.62, Math.min(1.15, Math.min(w, h) / 620)); fade = 1;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, W, H);
    },
    layer(alpha, draw) { const was = fade; fade = was * alpha; if (fade > .01) draw(); fade = was; },
  };
}
