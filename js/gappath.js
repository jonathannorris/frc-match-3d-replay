// Estimated paths for drawing a robot while it is not seen. Field metres, track indices (frame - f0).
const R = 0.43, TOP = 4;     // half the bumper square (rounded, m), top speed (m/s)
const dist = (a, b) => Math.hypot(b[0] - a[0], b[1] - a[1]);
const clip = (v, a, b) => Math.min(b, Math.max(a, v));

function obstacles(field, low) {
  const rects = [], gates = [], lines = [], W = field.width;
  for (const e of field.elements) {
    if (!["hub", "tower"].includes(e.kind)) continue;
    const xs = e.poly.map(p => p[0]), ys = e.poly.map(p => p[1]);
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    rects.push([x0 - R, y0 - R, x1 + R, y1 + R]);
    if (e.kind === "hub") lines.push((x0 + x1) / 2);
  }
  const solids = rects.slice();
  for (const x of lines) for (const side of [0, 1]) {
    const y = d => side ? W - d : d;
    const box = (dx, a, b) => rects.push([x - dx - R, Math.min(y(a), y(b)) - R,
      x + dx + R, Math.max(y(a), y(b)) + R]);
    // The full base contains the narrower post. The other foot is against the rail.
    box(0.5969, low ? 50.34 * 0.0254 : 0, 62.34 * 0.0254);
    if (low) box(2 * 0.0254, 0, 2.5 * 0.0254);
    for (const d of low ? [0.65, 2.51] : [2.51]) gates.push([x - 1.14, y(d)], [x + 1.14, y(d)]);
  }
  for (const r of solids) if (r[0] < 0 || r[2] > field.length) {
    for (const x of [r[0] - 0.12, r[2] + 0.12]) if (x > R && x < field.length - R)
      gates.push([x, r[1] - 0.12], [x, r[3] + 0.12]);
  }
  return { rects, gates, lines, W, xmax: field.length - R, ymax: W - R };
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

// Connect opposite sides only through matching gates. Ends already inside can join mid-lane.
function route(p, q, B, v0, v1, preferred) {
  const a = escape(p, B), b = escape(q, B);
  if (!a || !b) return null;
  if (!crosses(a, b, B) && B.lines.every(x => (a[0] < x) === (b[0] < x))) return [p, a, b, q];
  const pts = [a, b, ...B.gates];
  function turn(i, j) {
    if (i > 1) return 0;
    const [vx, vy] = i ? v1 : v0, [x, y] = pts[i], to = pts[j];
    const dot = (to[0] - x) * vx + (to[1] - y) * vy;
    return 0.3 * (Math.hypot(vx, vy) - (i ? -dot : dot) / Math.max(0.05, dist(pts[i], to)));
  }
  function weight(i, j) {
    const u = pts[i], v = pts[j];
    let d = dist(u, v) + turn(i, j) + turn(j, i);
    for (const x of B.lines) if ((u[0] < x) !== (v[0] < x)) {
      const du = Math.abs(u[0] - x), dv = Math.abs(v[0] - x);
      const midU = i < 2 && du < 1.14, midV = j < 2 && dv < 1.14;
      if ((!midU && Math.abs(du - 1.14) >= 1e-7) || (!midV && Math.abs(dv - 1.14) >= 1e-7)
          || (!midU && !midV && u[1] !== v[1])) return Infinity;
      const lane = Number(Math.min(v[1], B.W - v[1]) >= 1.43);
      if (preferred != null && preferred !== lane) d += 0.6;
    }
    return d;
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
      const d = cost[k] + weight(k, i);
      if (d < cost[i] - 1e-10 && !crosses(pts[k], pts[i], B)) { cost[i] = d; prev[i] = k; }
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
    const w = Math.min(1, 10 * t[i] * (1 - t[i])) * freedom(x, B);
    return [x + w * dx, y + w * dy];
  });
  return clear(alt, B) ? alt : curve;
}

// No sideways nudges inside the lane.
function freedom(x, B) {
  return B.lines.reduce((f, xc) => f * clip((Math.abs(x - xc) - 0.65) / 0.55, 0, 1), 1);
}

// Skip the nearest 0.3 s, then measure velocity over 0.2 s (round half frames to even).
function velocityWindow(fps) {
  const v = 0.2 * fps, span = v % 2 === 0.5 ? Math.floor(v) : Math.round(v);
  return { skip: Math.ceil(0.3 * fps), span: Math.max(1, span) };
}

// left and right: [x,y] in time order on either side of the gap, null where unseen. Other tracks include both
// seen ends. Returns just the n missing positions, or null if there is no clear route.
export function path({ fps, left, right, others = [], low, n, field, preferred }) {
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
  if (!clear(curve, B) || sum(lengths(curve)) > duration * TOP ||
      B.lines.some(x => curve.some(pt => (pt[0] < x) !== (p[0] < x)))) {
    const poly = route(p, q, B, v0, v1, preferred);
    if (!poly) return null;
    const d = lengths(poly), total = sum(d), middle = sum(d.slice(1, -1)), cap = Math.max(total, duration * 1.15);
    // Leave a noisy end at a moderate speed unless the route needs more.
    curve = along(poly, d, t.map((u) => clip(d[0] + u * middle, total - (1 - u) * cap, u * cap)));
    // Round corners locally, testing both new segments.
    for (let pass = 0; pass < 10; pass++) {
      curve = curve.map((pt, i) => {
        if (!i || i === n + 1) return pt;
        const l = curve[i - 1], r = curve[i + 1];
        const m = pt.map((z, j) => (l[j] + 2 * z + r[j]) / 4);
        return blocked(m, B) || crosses(l, m, B) || crosses(m, r, B) ? pt : m;
      });
    }
    if (!d[0] && !d.at(-1) && clear(curve, B)) {
      const pull = z => z * duration * Math.max(0, 1 - z * duration / 0.4) ** 2;
      const alt = curve.map((pt, i) => pt.map((z, k) => z + freedom(pt[0], B) * (
        pull(t[i]) * (v0[k] - (curve[1][k] - p[k]) * fps) -
        pull(1 - t[i]) * (v1[k] - (q[k] - curve[n][k]) * fps))));
      if (clear(alt, B) && sum(lengths(alt)) <= duration * TOP) curve = alt;
    }
  }
  const alt = avoid(curve, others, t, B);
  if (alt !== curve && sum(lengths(alt)) <= duration * TOP) curve = alt;
  // Slow down through abrupt bends, including reversals near a stop.
  for (let pass = 0; pass < 12; pass++) {
    const sharp = new Uint8Array(n + 2);
    let any = false;
    for (let i = 1; i <= n; i++) {
      const a = curve[i - 1], b = curve[i], c = curve[i + 1];
      const dot = (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]);
      if (dot < 0.97 * dist(a, b) * dist(b, c)) { sharp[i] = 1; any = true; }
    }
    if (!any) break;
    curve = curve.map((pt, i) => {
      if (!i || i > n || !(sharp[i - 1] || sharp[i] || sharp[i + 1])) return pt;
      const l = curve[i - 1], r = curve[i + 1];
      const m = pt.map((z, j) => (l[j] + 2 * z + r[j]) / 4);
      return blocked(m, B) || crosses(l, m, B) || crosses(m, r, B) ? pt : m;
    });
  }
  curve = retime(curve, lengths(curve), limit);
  if (!blocked(p, B) && !blocked(q, B) && !clear(curve, B)) return null;
  // Even noisy endpoints cannot authorize a crossing under the arm.
  if (!low) for (const x of B.lines) for (let i = 1; i < curve.length; i++) {
    const a = curve[i - 1], b = curve[i];
    if ((a[0] < x) === (b[0] < x)) continue;
    const y = a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]);
    if (Math.min(y, B.W - y) < 1.43) return null;
  }
  return curve.slice(1, -1);
}

// Half of the drawn 34-inch square, and the observed 99th percentile of turn speed.
const HALF = 0.4318, RATE = 2 * Math.PI / 3, Q = Math.PI / 2;
const reach = h => HALF * (Math.abs(Math.cos(h)) + Math.abs(Math.sin(h)));

function rotationField(field) {
  const { rects, lines } = obstacles(field, true);
  const boxes = rects.map(([x, y, u, v]) => ({
    x: (x + u) / 2, y: (y + v) / 2, a: (u - x) / 2 - R, b: (v - y) / 2 - R
  }));
  return { boxes, lines, L: field.length, W: field.width };
}

function penetration([x, y], h, F) {
  const c = Math.cos(h), s = Math.sin(h), r = reach(h);
  let depth = Math.max(0, r - Math.min(x, y, F.L - x, F.W - y));
  for (const box of F.boxes) {
    const u = x - box.x, v = y - box.y, { a, b } = box;
    depth = Math.max(depth, Math.min(a + r - Math.abs(u), b + r - Math.abs(v),
      HALF + a * Math.abs(c) + b * Math.abs(s) - Math.abs(u * c + v * s),
      HALF + a * Math.abs(s) + b * Math.abs(c) - Math.abs(v * c - u * s)));
  }
  return depth;
}

// Require separation on one fixed axis throughout each segment. On any axis the
// square's projected radius has second derivative >= -0.612 with upward cusps.
// Its excess over the chord is at most 0.306 * deltaAngle² * t * (1-t).
function certified(p, h, fps, F) {
  const n = h.length - 1, frames = Math.floor(fps / 2);
  if (n < 2 || frames < 1) return false;
  const start = penetration(p[0], h[0], F), end = penetration(p[n], h[n], F);
  let prev = 0, prevPad = 0;
  for (let i = 0; i <= n; i++) {
    const [x, y] = p[i];
    const margin = i && i < n ? 0.306 * Math.max((h[i] - h[i - 1]) ** 2, (h[i + 1] - h[i]) ** 2) : 0;
    const pad = margin - Math.max(0, start * (1 - i / frames), end * (1 - (n - i) / frames)) - 1e-9;
    const r = reach(h[i]) + pad;
    if (Math.min(x, y, F.L - x, F.W - y) < r) return false;
    if (i) for (const box of F.boxes) {
      const { a, b } = box, u = p[i - 1][0] - box.x, v = p[i - 1][1] - box.y;
      const dx = x - box.x, dy = y - box.y;
      if ((u * dx >= 0 && Math.abs(u) >= a + prev && Math.abs(dx) >= a + r) ||
          (v * dy >= 0 && Math.abs(v) >= b + prev && Math.abs(dy) >= b + r)) continue;
      function separates(theta) {
        const c = Math.cos(theta), s = Math.sin(theta);
        const m = u * c + v * s, z = dx * c + dy * s, e = a * Math.abs(c) + b * Math.abs(s);
        return m * z >= 0 && Math.abs(m) >= e + reach(h[i - 1] - theta) + prevPad &&
          Math.abs(z) >= e + reach(h[i] - theta) + pad;
      }
      if (!(separates(h[i - 1]) || separates(h[i - 1] + Q) || separates(h[i]) || separates(h[i] + Q))) return false;
    }
    prev = r; prevPad = pad;
  }
  return true;
}

function headings(p, a, turn, fps, passages) {
  const n = p.length - 1, cap = Math.max(RATE / fps, Math.abs(turn) / n);
  const h = p.map((_, i) => {
    const t = i / n;
    if (Math.abs(turn) * 1.5 <= cap * n) return a + turn * t * t * (3 - 2 * t);
    const u = Math.min(0.5, 1 - Math.abs(turn) / (cap * n)), d = Math.min(t, 1 - t);
    const z = (d < u ? d * d / (2 * u) : d - u / 2) / (1 - u);
    return a + turn * (t < 0.5 ? z : 1 - z);
  });
  if (passages.length) {
    for (const ix of passages) {
      const target = Math.round(h[ix[ix.length >> 1]] / Q) * Q;
      for (let i = 1; i < n; i++) {
        const f = Math.max(0, 1 - Math.max(0, ix[0] - i, i - ix.at(-1)) / (0.55 * fps));
        h[i] += f * f * (3 - 2 * f) * (target - h[i]);
      }
    }
    for (let i = 1; i < n; i++) h[i] = clip(h[i], h[i - 1] - cap, h[i - 1] + cap);
    for (let i = n - 1; i > 0; i--) h[i] = clip(h[i], h[i + 1] - cap, h[i + 1] + cap);
    for (let pass = 0; pass < 32; pass++) {
      let last = a;
      for (let i = 1; i < n; i++) {
        const old = h[i]; h[i] = (last + 2 * old + h[i + 1]) / 4; last = old;
      }
    }
  }
  return h;
}

function makeRoom(c, h, fps, F) {
  const r = h.map(z => reach(z) + 0.022);
  let p = c.map(q => q.slice());
  for (let pass = 0; pass < 4; pass++) {
    for (let i = 1; i < p.length - 1; i++) {
      let x = clip(p[i][0], r[i], F.L - r[i]), y = clip(p[i][1], r[i], F.W - r[i]);
      for (const b of F.boxes) {
        const dx = b.a + r[i] - Math.abs(x - b.x), dy = b.b + r[i] - Math.abs(y - b.y);
        if (dx <= 0 || dy <= 0) continue;
        if (dx <= dy) x += x < b.x ? -dx : dx;
        else y += y < b.y ? -dy : dy;
      }
      p[i] = [x, y];
    }
    if (pass < 3) for (let j = 0; j < 4; j++) for (let k = 0; k < 2; k++) {
      let last = p[0][k];
      for (let i = 1; i < p.length - 1; i++) {
        const old = p[i][k]; p[i][k] += (last + p[i + 1][k] - 2 * old) / 4; last = old;
      }
    }
    // Spread excess distance locally so an escape does not consume the whole gap.
    const d = lengths(p);
    if (Math.max(...d) > TOP / fps) {
      let total = 0;
      const arc = [0, ...d.map(z => (total += z))], step = Math.max(TOP / fps, total / d.length);
      for (let i = 1; i < d.length; i++) arc[i] = Math.min(arc[i], arc[i - 1] + step);
      for (let i = d.length - 1; i > 0; i--) arc[i] = Math.max(arc[i], arc[i + 1] - step);
      p = along(p, d, arc);
    }
  }
  return p;
}

export function planRotation(c, a, b, fps, field, F = rotationField(field)) {
  const passages = [];
  for (const x of F.lines) {
    const ix = [];
    c.forEach(([u, y], i) => { if (Math.abs(u - x) < 0.68 && Math.min(y, F.W - y) < 1.43) ix.push(i); });
    if (ix.length) passages.push(ix);
  }
  const short = b - a - 2 * Math.PI * Math.floor((b - a + Math.PI) / (2 * Math.PI));
  for (const turn of [short, short + (short < 0 ? 2 : -2) * Math.PI]) {
    if (turn !== short && Math.abs(short) < 0.01) break;
    if (turn !== short && Math.abs(turn) > RATE * (c.length - 1) / fps) continue;
    for (const gates of passages.length ? [passages, []] : [[]]) {
      const h = headings(c, a, turn, fps, gates);
      if (certified(c, h, fps, F)) return { p: c, h };
      // Try waiting to turn, or finishing early, before changing the centre line.
      if (!passages.length && Math.abs(turn) > 0.02) {
        const wait = Math.min(Math.ceil(0.3 * fps - 0.5), Math.trunc(c.length - 1 - Math.abs(turn) * fps / RATE));
        if (wait > 0) {
          const moving = headings(c.slice(wait), a, turn, fps, []);
          const late = Array(wait).fill(a).concat(moving), early = moving.concat(Array(wait).fill(a + turn));
          for (const alt of [late, early]) if (certified(c, alt, fps, F)) return { p: c, h: alt };
        }
      }
      const p = makeRoom(c, h, fps, F);
      if (lengths(p).every(d => d * fps <= TOP + 1e-6) && certified(p, h, fps, F)) return { p, h };
    }
  }
  return null;
}

// A short coast is drawn on its estimate, but it isn't a sighting either. A missing row in the file has a
// carried-forward position by the time it reaches us (gap runs, absolute frames).
function sightings(D, s) {
  const T = D.tracks[s], raw = D.raw?.tracks?.[s], missing = new Uint8Array(T.n);
  for (const [a, b] of raw?.gap || []) missing.fill(1, Math.max(0, a - D.f0), Math.max(0, b - D.f0));
  return (i, checkOnly = false) => {
    if (i < 0 || i >= T.n || T.ns[i] || T.est[i] || missing[i]) return null;
    const x = T.rx[i], y = T.ry[i];
    return Number.isFinite(x) && Number.isFinite(y) ? (checkOnly || [x, y]) : null;
  };
}

// Require 26 continuous reliable sightings across a line. A coast breaks the run.
function laneHistory(at, ids, T, field) {
  const used = new Set();
  if (!field?.elements) return used;
  const { lines, W } = obstacles(field, true);
  const { n, rx, ry } = T;
  let run = 0;
  for (let i = 0; i < n; i++) {
    run = ids?.[i] !== "U" && at(i, true) ? run + 1 : 0;
    if (run < 26) continue;
    const a = i - 13, b = i - 12;
    for (const x of lines) if ((rx[a] < x) !== (rx[b] < x)) {
      const y = ry[a] + (ry[b] - ry[a]) * (x - rx[a]) / (rx[b] - rx[a]);
      used.add(Number(Math.min(y, W - y) >= 1.43));
    }
  }
  return used;
}

// Separate arrays for the picture. Only use these positions in a filled gap and on the steps into and out of it.
export function markPaths(D) {
  const { fps, tracks } = D, out = {}, seen = {};
  const geometry = D.geo?.field?.elements ? rotationField(D.geo.field) : null;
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
    const field = D.geo?.field, type = D.raw?.robots?.[s]?.type;
    const lanes = type === "tall" ? new Set() : laneHistory(seen[s], ids, T, field);
    const low = type === "low" || (type !== "tall" && lanes.has(0));
    const preferred = low && lanes.size === 1 ? [...lanes][0] : null;
    for (let i = 0; i < T.n;) {
      if (!T.ns[i]) { i++; continue; }
      const a = i - 1;
      while (i < T.n && T.ns[i]) i++;
      const b = i, n = b - a - 1;
      if (a < 0 || b === T.n || n <= fps || n > 10 * fps || ids?.[a] === "U" || ids?.[b] === "U") continue;
      const left = Array.from({ length: pad + 1 }, (_, k) => seen[s](a - pad + k));
      const right = Array.from({ length: pad + 1 }, (_, k) => seen[s](b + k));
      const others = slots.filter((r) => r !== s).map((r) => Array.from({ length: n + 2 }, (_, k) => seen[r](a + k)));
      const curve = path({ fps, left, right, others, low, n, field, preferred });
      // Preserve the usual ghost if the endpoints demand an impossible speed.
      if (!curve || lengths([left.at(-1), ...curve, right[0]]).some(d => d * fps > TOP + 1e-8)) continue;
      const plan = planRotation([left.at(-1), ...curve, right[0]], h[a], h[b], fps, field, geometry);
      if (!plan) continue;
      for (let k = a + 1; k < b; k++) {
        [x[k], y[k]] = plan.p[k - a];
        h[k] = plan.h[k - a];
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
