// Where the robots stand when the match starts. By the rules (G303) a robot starts with its bumpers over its own starting
// line, the field's edge of its alliance zone, and off the bump. The tracks say otherwise for some: they begin at the
// frame where the score bar's clock changes, at some events up to a second and a half after the robots set off, and a
// robot hidden at the start stands, until it is seen, where it is first seen. withStart() gives the same match with
//   - a lead: up to LEAD_S more in front, in which a robot that is already under way at the first frame comes from the
//     line: through the trench or over the bump, whichever lane its own motion points back to, from rest up to its
//     measured speed at its measured place,
//   - a robot not seen at the start waiting at the line, not at the place where it turns up,
//   - a robot that stands a little off the line moved onto it; the shift fades out over its first metres.
// Everything from the first measured motion on stays as measured. track.start: how many frames from the first hold a place
// that comes from this rule; track.lead: it drives (or waits) in them, so sim.js squares its heading up at the line.
// No three.js, no DOM.
export const LEAD_S = 1.5;
const HALF = 0.43, AHEAD = 0.4, OFF_MAX = 1.7, TOP = 5.5, EDGE = 0.02;   // u: metres past the line towards the middle; HALF: bumpers
const UNDER = 1.279, BUMP = [1.5834 + HALF, 3.4376 - HALF], OUT = 1.194 + HALF + 0.05;   // trench's clear width, where the bump can be crossed, past it all
const APART = 2 * HALF + 0.03;
const clip = (v, a, b) => Math.min(b, Math.max(a, v));

// The nearest place to (u, y) where a robot can start: in front of a bump or the hub its bumpers only just reach over the
// line; in a trench (clear width UNDER) a low one may stand further in. half: how far its bumpers reach towards the line
export function startPlace(u, y, field, low = true, half = HALF) {
  const W = field.width, Y = clip(y, HALF + EDGE, W - HALF - EDGE), off = (p) => Math.hypot(p[0] - u, p[1] - y);
  const a = [clip(u, -half - EDGE, -half), Y];
  if (!low) return a;
  const b = [clip(u, -half - EDGE, AHEAD), y < W / 2 ? clip(y, HALF + EDGE, UNDER - HALF) : clip(y, W - UNDER + HALF, W - HALF - EDGE)];
  return off(a) <= off(b) ? a : b;
}
// the lane (its y) by which a robot got past the line: the nearest to y
function lane(y, field, low) {
  const W = field.width, c = [[BUMP[0], BUMP[1]], [W - BUMP[1], W - BUMP[0]], ...(low ? [[HALF + EDGE, UNDER - HALF], [W - UNDER + HALF, W - HALF - EDGE]] : [])];
  return c.map(([a, b]) => clip(y, a, b)).sort((p, q) => Math.abs(p - y) - Math.abs(q - y))[0];
}

// sum up the cm steps; and back
const places = (d) => { const o = new Array(d.length); let a = 0; for (let i = 0; i < d.length; i++) o[i] = (a += d[i]) / 100; return o; };
const steps = (v) => { let p = 0; return v.map((q) => { const c = Math.round(q * 100), d = c - p; p = c; return d; }); };

// n places from rest at the first point of the way, arriving at its last one (the place after them) at speed v
function drive(way, n, v, fps) {
  const L = [0];
  for (let i = 1; i < way.length; i++) L.push(L[i - 1] + Math.hypot(way[i][0] - way[i - 1][0], way[i][1] - way[i - 1][1]));
  const d = L[L.length - 1], m = Math.min(v * n / fps, 2 * d), at = (s) => {
    let k = 1;
    while (k < L.length - 1 && L[k] < s) k++;
    const w = L[k] > L[k - 1] ? clip((s - L[k - 1]) / (L[k] - L[k - 1]), 0, 1) : 1;
    return [0, 1].map((c) => way[k - 1][c] + w * (way[k][c] - way[k - 1][c]));
  };
  const p = [];
  for (let i = 0; i <= n; i++) { const z = i / n; p.push(at(clip(d * z * z * (3 - 2 * z) + m * (z * z * z - z * z), 0, d))); }
  // the corners rounded, both ends kept
  return p.map((q, i) => { const r = Math.min(4, i, n - i); let a = 0, b = 0; for (let k = i - r; k <= i + r; k++) { a += p[k][0]; b += p[k][1]; } return [a / (2 * r + 1), b / (2 * r + 1)]; });
}
const fastest = (p, fps) => p.reduce((m, q, i) => (i ? Math.max(m, Math.hypot(q[0] - p[i - 1][0], q[1] - p[i - 1][1]) * fps) : 0), 0);

// how far the bumpers reach towards the line, from the heading measured in the first second (HALF when there is none)
function reach(m, s, f0) {
  const H = m.headings, r = H?.robots?.[s];
  if (!r || !Array.isArray(r.deg) || !(H.step > 0)) return HALF;
  for (let k = Math.max(0, Math.ceil((f0 - H.f0) / H.step)); k < r.deg.length && H.f0 + k * H.step < f0 + m.fps; k++)
    if (Number.isFinite(r.deg[k]) && "fa".includes(r.sure?.[k] || "-")) { const a = (r.deg[k] * Math.PI) / 180; return HALF * Math.max(1, 0.93 * (Math.abs(Math.cos(a)) + Math.abs(Math.sin(a)))); }
  return HALF;
}

export function withStart(m, field) {
  if (!m || !m.tracks || !field?.elements || !field.zone_bounds?.blue_alliance_zone || !Number.isFinite(m.fps)) return m;
  const fps = m.fps, f0 = m.f0, line = field.zone_bounds.blue_alliance_zone[1], look = Math.round(fps / 3), plan = {}, stand = { red: [], blue: [] };
  if (Number.isFinite(m.events?.match_start) && Math.abs(m.events.match_start - f0) > fps) return m;      // the tracks do not begin at the start
  for (const [s, t] of Object.entries(m.tracks)) {
    const rb = m.robots?.[s] || {};
    if (!t || !(t.n > 3 * look) || rb.absent) continue;
    const al = rb.alliance || (s[0] === "R" ? "red" : "blue"), red = al === "red", low = rb.type === "low";
    const X = places(t.x), Y = places(t.y), un = (x) => (red ? field.length - x : x) - line;
    // its first sighting: after the estimated and missing frames that the track begins with
    const runs = [...(t.est || []), ...(t.gap || [])].sort((a, b) => a[0] - b[0]);
    let seen = 0;
    for (const [a, b] of runs) if (a <= f0 + seen) seen = Math.max(seen, b - f0);
    if (seen >= t.n - 3 * look) continue;
    const P = [un(X[seen]), Y[seen]], to = (k) => Math.hypot(un(X[seen + k]) - P[0], Y[seen + k] - P[1]), k = look;
    const v = [(un(X[seen + k]) - P[0]) / k * fps, (Y[seen + k] - P[1]) / k * fps], q = { s, t, X, Y, red, low, seen, P, speed: Math.hypot(...v) };
    stand[al].push(q);
    if (seen <= 2 && to(k) < 0.12 && to(2 * k) < 0.25) {   // it stands there: onto the line, if it is not far off
      const half = reach(m, s, f0), S = startPlace(P[0], P[1], field, low, half), off = Math.hypot(S[0] - P[0], S[1] - P[1]);
      const over = P[0] > -half && P[0] < AHEAD && off > 0.03 && !(low && Math.min(P[1], field.width - P[1]) < UNDER - HALF + 0.1);      // over the bump, or in the hub
      q.S = off <= OFF_MAX ? S : P;
      if (off <= OFF_MAX && (off > 0.12 || over)) { q.still = true; plan[s] = q; }
      continue;
    }
    // back along its motion, to the lane it came through or the place it backed away from
    const past = P[0] > AHEAD, away = past ? v[0] > 0.5 : P[0] < -HALF && v[0] < -0.5, edge = past ? AHEAD : -HALF;
    const back = away && seen < fps ? clip(P[1] - v[1] * ((P[0] - edge) / v[0]), P[1] - 1.5, P[1] + 1.5) : P[1];
    q.via = past ? lane(back, field, low) : null;
    q.S = startPlace(past ? AHEAD : P[0], past ? q.via : back, field, low);
    if (Math.hypot(q.S[0] - P[0], q.S[1] - P[1]) < 0.12 && seen <= 2) q.S = P; else plan[s] = q;
  }
  if (!Object.keys(plan).length) return m;
  // two robots of an alliance do not start in one place: the ones placed by the rule take the nearest free one at the line
  for (const list of Object.values(stand)) {
    const there = list.filter((q) => !plan[q.s]).map((q) => q.S), hit = (p) => there.some((o) => Math.abs(p[0] - o[0]) < APART && Math.abs(p[1] - o[1]) < APART);
    for (const q of list) if (plan[q.s]) {
      const S = q.S;
      for (let d = 0; hit(q.S) && d < field.width; d += 0.05) for (const y of [S[1] - d, S[1] + d])
        if (hit(q.S) && y >= HALF + EDGE && y <= field.width - HALF - EDGE) { const p = [Math.min(S[0], -HALF), y]; if (!hit(p)) q.S = p; }
      there.push(q.S);
    }
  }
  const drives = Object.values(plan).some((p) => !p.still), K = drives ? 3 * Math.floor(Math.min(f0, Math.round(LEAD_S * fps)) / 3) : 0;
  const tracks = { ...m.tracks };
  for (const [s, t] of Object.entries(m.tracks)) {
    if (!t || !t.n) continue;
    const p = plan[s], X = p ? p.X : places(t.x), Y = p ? p.Y : places(t.y), room = p ? K + p.seen : 0;
    X.unshift(...new Array(K).fill(X[0])); Y.unshift(...new Array(K).fill(Y[0]));
    const set = (i, u, y) => { X[i] = p.red ? field.length - (line + u) : line + u; Y[i] = y; };
    let lead = false;
    if (p?.still) {
      const d = [p.S[0] - p.P[0], p.S[1] - p.P[1]], far = Math.max(1.5, 3 * Math.hypot(...d)), u = (i) => (p.red ? field.length - X[i] : X[i]) - line;
      let gone = 0, [pu, py] = p.P;
      for (let i = 0; i < X.length; i++) {
        const a = u(i), b = Y[i];
        if (Math.hypot(a - p.P[0], b - p.P[1]) > 0.25) gone += Math.hypot(a - pu, b - py);      // standing, the measurement only trembles
        pu = a; py = b;
        if (gone >= far) break;
        set(i, a + (1 - gone / far) * d[0], b + (1 - gone / far) * d[1]);
      }
    } else if (p && room > 2) {
      if (p.seen > Math.round(fps)) {                      // long not seen (markNotSeen): it waits at the line, its way is estimated elsewhere
        for (let i = 0; i < room; i++) set(i, ...p.S);
        lead = true;
      } else {
        const way = [p.S];
        if (p.via !== null) {
          if (Math.abs(p.S[1] - p.via) > 0.05) way.push([-HALF, p.via]);      // along the line to its lane
          if (p.P[0] > OUT) way.push([OUT, p.via]); else if (p.P[0] > 0.6) way.push([p.P[0] - 0.3, p.via]);
        }
        way.push(p.P);
        const d = way.reduce((a, q, i) => (i ? a + Math.hypot(q[0] - way[i - 1][0], q[1] - way[i - 1][1]) : 0), 0);
        for (let n = Math.ceil(clip((2 * d) / Math.max(p.speed, 1.5), 0.25, room / fps) * fps); n <= room; n += 3) {
          const c = drive(way, n, p.speed, fps);
          if (fastest(c, fps) > Math.max(TOP, 1.1 * p.speed)) { if (n < room && n + 3 > room) n = room - 3; continue; }
          for (let i = 0; i < room; i++) set(i, ...(i < room - n ? p.S : c[i - room + n]));
          lead = true;
          break;
        }
      }
    }
    const sp = t.sp ? new Array(K / 3).fill(0).concat(t.sp) : t.sp, start = lead ? room : K, est = t.est || [];
    if (sp) for (let i = 0; i < start && i + 3 < X.length; i += 3) sp[i / 3] = Math.round((Math.hypot(X[i + 3] - X[i], Y[i + 3] - Y[i]) / 3) * fps * 100);
    tracks[s] = { ...t, n: t.n + K, x: steps(X), y: steps(Y), sp, start, lead,
      ...(lead && p.seen > 0 && { est: [[f0, f0 + p.seen], ...est.filter(([, b]) => b > f0 + p.seen)] }),
      ...(Array.isArray(t.ids) && t.ids.length && { ids: [[t.ids[0][0], t.ids[0][1] + K], ...t.ids.slice(1)] }) };
  }
  return { ...m, f0: f0 - K, tracks };
}
