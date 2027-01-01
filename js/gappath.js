// Estimated paths for drawing a robot while it is not seen. Field metres, track indices (frame - f0).
const R = 0.43, TOP = 4;     // half the bumper square (rounded, m), top speed (m/s)
const dist = (a, b) => Math.hypot(b[0] - a[0], b[1] - a[1]);
const clip = (v, a, b) => Math.min(b, Math.max(a, v));

function obstacles(field, low) {
  const rects = [];
  for (const e of field.elements) {
    if (e.kind !== "hub" && e.kind !== "tower" && (low || e.kind !== "trench")) continue;
    const x = e.poly.map((p) => p[0]), y = e.poly.map((p) => p[1]);
    rects.push([Math.min(...x) - R, Math.min(...y) - R, Math.max(...x) + R, Math.max(...y) + R]);
  }
  return { rects, xmax: field.length - R, ymax: field.width - R };
}

const inside = ([x, y], r) => x > r[0] && y > r[1] && x < r[2] && y < r[3];
function blocked(p, B) {
  return p[0] < R || p[0] > B.xmax || p[1] < R || p[1] > B.ymax || B.rects.some((r) => inside(p, r));
}

// Is any part of the segment strictly inside a rectangle?
function crosses([x, y], b, B) {
  const dx = b[0] - x || 1e-12, dy = b[1] - y || 1e-12;
  for (const r of B.rects) {
    const x0 = (r[0] - x) / dx, x1 = (r[2] - x) / dx, y0 = (r[1] - y) / dy, y1 = (r[3] - y) / dy;
    if (Math.max(0, Math.min(x0, x1), Math.min(y0, y1)) < Math.min(1, Math.max(x0, x1), Math.max(y0, y1))) return true;
  }
  return false;
}
const clear = (curve, B) => curve.every((p, i) => !blocked(p, B) && (!i || !crosses(curve[i - 1], p, B)));

// A seen position can already overlap a wall. Leave by the nearest free face.
function escape(p, B) {
  let q = [clip(p[0], R, B.xmax), clip(p[1], R, B.ymax)];
  for (const r of B.rects) if (inside(q, r)) {
    const [x, y] = q;
    const faces = [[r[0] - 0.002, y], [r[2] + 0.002, y], [x, r[1] - 0.002], [x, r[3] + 0.002]];
    q = null;
    for (const f of faces) if (!blocked(f, B) && (!q || dist(p, f) < dist(p, q))) q = f;
    if (!q) return null;
  }
  return q;
}

// Shortest chain of corners with a clear line between each pair. Keep the steps out of and back into the ends.
function route(p, q, B) {
  const a = escape(p, B), b = escape(q, B);
  if (!a || !b) return null;
  if (!crosses(a, b, B)) return [p, a, b, q];
  const pts = [a, b];
  for (const r of B.rects) for (const x of [r[0] - 0.025, r[2] + 0.025]) for (const y of [r[1] - 0.025, r[3] + 0.025]) {
    if (!blocked([x, y], B)) pts.push([x, y]);
  }
  const n = pts.length, cost = new Float64Array(n).fill(Infinity), prev = new Int32Array(n), done = new Uint8Array(n);
  cost[0] = 0;
  for (;;) {
    let k = -1, best = Infinity;
    for (let i = 0; i < n; i++) if (!done[i] && cost[i] < best) { k = i; best = cost[i]; }
    if (k < 0) return null;
    if (k === 1) break;
    done[k] = 1;
    for (let i = 0; i < n; i++) if (!done[i]) {
      const d = cost[k] + dist(pts[k], pts[i]);
      if (d < cost[i] && !crosses(pts[k], pts[i], B)) { cost[i] = d; prev[i] = k; }
    }
  }
  const poly = [q, b];
  for (let i = 1; i; i = prev[i]) poly.push(pts[prev[i]]);
  return [p, ...poly.reverse()];
}

const lengths = (curve) => curve.slice(1).map((p, i) => dist(curve[i], p));
const sum = (a) => a.reduce((s, d) => s + d, 0);

// Sample a polyline at increasing distances from its start.
function along(curve, steps, distances) {
  let i = 0, s = 0;
  return distances.map((d) => {
    while (i < steps.length && s + steps[i] <= d) s += steps[i++];
    const a = curve[i], b = curve[i + 1];
    if (!b) return a;
    const t = (d - s) / steps[i];
    return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
  });
}

// Blend the steps towards equal lengths just enough for the fastest one to fit.
function retime(curve, steps, limit) {
  const peak = Math.max(...steps);
  if (peak <= limit) return curve;
  const avg = sum(steps) / steps.length, alpha = peak > avg ? Math.max(0, (limit - avg) / (peak - avg)) : 0;
  let s = 0;
  return along(curve, steps, [0, ...steps.map((d) => (s += avg + alpha * (d - avg)))]);
}

// Try a smooth push away from the nearest robot. Leave both ends fixed.
function avoid(curve, others, t, B) {
  let near = false;
  const push = curve.map((p, i) => {
    let d = 0.8, q;
    for (const track of others) {
      const a = track[i];
      if (!a) continue;
      const r = dist(p, a);
      if (r < d) { d = r; q = a; }
    }
    if (!q) return [0, 0];
    if (d < 0.75) near = true;
    const k = 0.8 / Math.max(0.05, d) - 1;
    return [(p[0] - q[0]) * k, (p[1] - q[1]) * k];
  });
  if (!near) return curve;
  const h = Math.min(7, Math.floor((curve.length - 1) / 2));
  const kernel = Array.from({ length: 2 * h + 1 }, (_, i) => (1 - Math.cos(Math.PI * i / h)) / (2 * h));
  const alt = curve.map(([x, y], i) => {
    let dx = 0, dy = 0;
    for (let j = Math.max(0, i - h); j <= Math.min(i + h, push.length - 1); j++) {
      dx += push[j][0] * kernel[j - i + h]; dy += push[j][1] * kernel[j - i + h];
    }
    const w = Math.min(1, 10 * t[i] * (1 - t[i]));
    return [x + w * dx, y + w * dy];
  });
  return clear(alt, B) ? alt : curve;
}

// Skip the nearest 0.3 s, then measure velocity over 0.2 s (round half frames to even).
function velocityWindow(fps) {
  const v = 0.2 * fps, span = v % 2 === 0.5 ? Math.floor(v) : Math.round(v);
  return { skip: Math.ceil(0.3 * fps), span: Math.max(1, span) };
}

// left and right: [x,y] in time order on either side of the gap, null where unseen. Other tracks include both
// seen ends. Returns just the n missing positions, or null if there is no clear route.
export function path({ fps, left, right, others = [], low, n, field }) {
  const p = left.at(-1), q = right[0];
  if (!p || !q || !p.every(Number.isFinite) || !q.every(Number.isFinite) || !(fps > 0 && n > 0) || !field?.elements) return null;
  const B = obstacles(field, low), duration = (n + 1) / fps, limit = TOP / fps;
  const { skip, span } = velocityWindow(fps);
  const speed = [(q[0] - p[0]) / duration, (q[1] - p[1]) / duration];
  function tangent(z, end, dir) {
    for (let k = 0; k <= skip + span; k++) if (!z[end + dir * k]?.every(Number.isFinite)) return speed;
    const a = z[end + dir * skip], b = z[end + dir * (skip + span)];
    const x = dir * (b[0] - a[0]) * fps / span, y = dir * (b[1] - a[1]) * fps / span;
    const k = Math.min(1, TOP / Math.max(0.001, Math.hypot(x, y)));
    return [x * k, y * k];
  }
  const v0 = tangent(left, left.length - 1, -1), v1 = tangent(right, 0, 1);
  const t = Array.from({ length: n + 2 }, (_, i) => i / (n + 1));
  // Hermite tangents have less reach on long gaps.
  const reach = (u) => duration * u * (1 - u) ** 2 * Math.exp(-Math.max(0, duration - 2) * u);
  let curve = t.map((u) => p.map((x, k) => x + (q[k] - x) * u + reach(u) * (v0[k] - speed[k]) - reach(1 - u) * (v1[k] - speed[k])));
  if (!clear(curve, B)) {
    const poly = route(p, q, B);
    if (!poly) return null;
    const d = lengths(poly), total = sum(d), middle = sum(d.slice(1, -1)), cap = Math.max(total, duration * TOP);
    // Leave an overlapping end as soon as the speed allows.
    curve = along(poly, d, t.map((u) => clip(d[0] + u * middle, total - (1 - u) * cap, u * cap)));
  }
  curve = avoid(curve, others, t, B);
  let steps = lengths(curve);
  if (sum(steps) > limit * (n + 1)) {
    const poly = route(p, q, B);
    if (!poly) return null;
    const d = lengths(poly), total = sum(d);
    curve = along(poly, d, t.map((u) => u * total));
    steps = lengths(curve);
  }
  // If even the shortest way is too long, keep the excess speed.
  return retime(curve, steps, limit).slice(1, -1);
}

// A short coast is drawn on its estimate, but it isn't a sighting either. A missing row in the file has a
// carried-forward position by the time it reaches us (gap runs, absolute frames).
function sightings(D, s) {
  const T = D.tracks[s], raw = D.raw?.tracks?.[s], missing = new Uint8Array(T.n);
  for (const [a, b] of raw?.gap || []) missing.fill(1, Math.max(0, a - D.f0), Math.max(0, b - D.f0));
  return (i) => {
    if (i < 0 || i >= T.n || T.ns[i] || T.est[i] || missing[i]) return null;
    const x = T.rx[i], y = T.ry[i];
    return Number.isFinite(x) && Number.isFinite(y) ? [x, y] : null;
  };
}

// Separate arrays for the picture. Only use these positions in a filled gap and on the steps into and out of it.
export function markPaths(D) {
  const { fps, tracks } = D, out = {}, seen = {};
  const slots = Object.keys(tracks).filter((s) => tracks[s] && !D.absent?.[s]);
  for (const s of slots) seen[s] = sightings(D, s);
  const { skip, span } = velocityWindow(fps), pad = skip + span;
  for (const s of slots) {
    const T = tracks[s], x = Float64Array.from(T.x), y = Float64Array.from(T.y), h = Float64Array.from(T.head);
    const has = new Uint8Array(T.n), vis = T.vis.slice();
    out[s] = { x, y, h, has, vis };
    // The raw name, before brief changes are smoothed for the label.
    const runs = D.raw?.tracks?.[s]?.ids;
    const ids = Array.isArray(runs) ? runs.map(([c, n]) => String(c).repeat(n)).join("") : null;
    for (let i = 0; i < T.n;) {
      if (!T.ns[i]) { i++; continue; }
      const a = i - 1;
      while (i < T.n && T.ns[i]) i++;
      const b = i, n = b - a - 1;
      if (a < 0 || b === T.n || n <= fps || n > 10 * fps || ids?.[a] === "U" || ids?.[b] === "U") continue;
      const left = Array.from({ length: pad + 1 }, (_, k) => seen[s](a - pad + k));
      const right = Array.from({ length: pad + 1 }, (_, k) => seen[s](b + k));
      const others = slots.filter((r) => r !== s).map((r) => Array.from({ length: n + 2 }, (_, k) => seen[r](a + k)));
      const curve = path({ fps, left, right, others, low: D.robots?.[s]?.type === "low", n, field: D.geo?.field });
      if (!curve) continue;
      const dh = h[b] - h[a], turn = Math.atan2(Math.sin(dh), Math.cos(dh));
      for (let k = a + 1; k < b; k++) {
        const u = (k - a) / (b - a);
        [x[k], y[k]] = curve[k - a - 1];
        h[k] = h[a] + turn * u * u * (3 - 2 * u);
        has[k] = 1;
      }
      // Undo just this jump's fade down and back up. Consecutive jumps are over a second apart.
      for (let k = b - 1; k > a && vis[k] < 1; k--) vis[k] = 1;
      for (let k = b; k < T.n && vis[k] < 1; k++) vis[k] = 1;
    }
  }
  return out;
}

// poseAt on the drawn path, at fractional track index t. The usual smoothing leaves the seen ends untouched.
export function drawnAt(p, usual, gaps, t) {
  const i = p.i, last = usual.x.length - 1, j = Math.min(last, i + 1), u = clip(t, 0, last) - i;
  const P = gaps && (gaps.has[i] || gaps.has[j]) ? gaps : usual, dh = P.h[j] - P.h[i];
  return { ...p, x: P.x[i] + (P.x[j] - P.x[i]) * u, y: P.y[i] + (P.y[j] - P.y[i]) * u,
    h: P.h[i] + Math.atan2(Math.sin(dh), Math.cos(dh)) * u,
    vis: gaps ? gaps.vis[i] + (gaps.vis[j] - gaps.vis[i]) * u : p.vis, path: !!gaps?.has[i] };
}
