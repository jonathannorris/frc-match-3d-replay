// Estimated paths for robots not seen. Run: node --test tests/
import { test } from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import { decode, makeGeo, poseAt, simulateInParts } from "../js/sim.js";
import { drawnAt, markPaths, path, planRotation } from "../js/gappath.js";

const read = (f) => JSON.parse(fs.readFileSync(new URL(f, import.meta.url), "utf8"));
const match = read("../data/2026onwat_qm27.json"), field = read("../data/sample/field.json"), geo = makeGeo(field);
const { samples: gaps, cases, rotation } = read("gappath.json");
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-8, `${a} vs ${b}`);

// Hide a stretch that was seen, including in the replay's held positions.
function hide(s, i, n) {
  const t = match.tracks[s], a = match.f0 + i;
  return decode({ ...match, tracks: { ...match.tracks, [s]: { ...t, est: [...t.est, [a, a + n]] } } }, geo);
}

test("sample: 24 hidden stretches agree to 1 mm at every frame, including detours", () => {
  // Computed separately in Python on the sample at replay precision. Slot, first hidden track index, then
  // x,y pairs in mm (first absolute, the rest differences). Includes escapes, pushes and speed limiting.
  assert.equal(gaps.length, 24);
  for (const [s, i0, mm, deci] of gaps) {
    const n = mm.length / 2, D = hide(s, i0, n), P = markPaths(D)[s], i = i0 + match.f0 - D.f0;     // (the lead of start.js)
    let x = 0, y = 0;
    for (let k = 0; k < n; k++) {
      x += mm[2 * k]; y += mm[2 * k + 1];
      assert.equal(P.has[i + k], 1);
      const off = P.h[i + k] * 180 / Math.PI - deci[k] / 10;      // (whole turns apart is the same)
      assert.ok(Math.abs(off - 360 * Math.round(off / 360)) <= 0.1, s + " heading " + (i + k));
      assert.ok(Math.hypot(P.x[i + k] * 1000 - x, P.y[i + k] * 1000 - y) <= 1, `${s} frame ${i + k}`);
    }
    for (let k = i; k <= i + n; k++) {
      const speed = D.fps * Math.hypot(P.x[k] - P.x[k - 1], P.y[k] - P.y[k - 1]);
      assert.ok(speed <= 13.2 * 0.3048, `${s} frame ${k}, ${speed} m/s`);
    }
  }
});

test("sample: nine closed gaps, no use of the robot's own coast, no change to the held track", () => {
  const D = decode(match, geo), paths = markPaths(D);
  let count = 0;
  for (const [s, P] of Object.entries(paths)) {
    const T = D.tracks[s];
    for (let i = 0; i < T.n; i++) if (P.has[i]) {
      if (!P.has[i - 1]) count++;
      assert.equal(T.ns[i], 1);
      assert.equal(T.x[i], T.x[T.hold[i]]);
      assert.equal(T.y[i], T.y[T.hold[i]]);
      T.rx[i] = 100 + i; T.ry[i] = -i;
    }
  }
  assert.equal(count, 9);
  assert.deepEqual(markPaths(D), paths);
});

// A single robot moving two metres across clear floor, with a short turn through pi.
function crossing(n = 40, before = 16, after = 16, ids) {
  const size = before + n + after, x = Array(size).fill(0), y = Array(size).fill(0);
  x[0] = 700; y[0] = 300;
  if (after) x[before + n] = 200;
  const t = { n: size, x, y, sp: Array(Math.ceil(size / 3)).fill(100), est: [[10 + before, 10 + before + n]], ids };
  const D = decode({ frames: 10 + size, fps: 30, f0: 10, tracks: { R1: t } }, geo);
  D.tracks.R1.head.fill(3).fill(-3, before + n);
  return D;
}

test("both joins interpolate, turning the short way, with a dashed ghost and no jump fade", () => {
  const D = crossing(), T = D.tracks.R1, P = markPaths(D).R1;
  const usual = { x: T.x, y: T.y, h: T.head };
  const at = (i, paths = P) => drawnAt(poseAt(D, "R1", D.f0 + i), usual, paths, i);
  near(at(15).x, 7); near(at(56).x, 9);
  for (let i = 15; i < 56; i++) {
    const p = at(i), q = at(i + 0.5), r = at(i + 1);
    near(q.x, (p.x + r.x) / 2);
    assert.ok(q.x > p.x && r.x > q.x && (r.x - p.x) * D.fps <= 13.2 * 0.3048);
    assert.equal(q.vis, 1);
    assert.equal(q.path, p.ns);
    assert.equal(q.gho, at(i + 0.5, null).gho);
    assert.equal(q.sol, at(i + 0.5, null).sol);
  }
  near(at(35.5).h, Math.PI);
  assert.ok(at(16).h - at(15).h < at(36).h - at(35).h);
  assert.equal(at(35).gho, 1);
  assert.equal(at(55, null).vis, 0);
  assert.equal(at(56, null).vis, 0);
  assert.equal(at(56).vis, 1);
  assert.equal(at(56).path, false);
});

test("duration, open ends and raw unknown names, including a U too brief to show on the label", () => {
  const left = crossing(40, 16, 16, [["C", 15], ["U", 1], ["C", 56]]);
  const right = crossing(40, 16, 16, [["C", 56], ["U", 1], ["C", 15]]);
  assert.equal(left.tracks.R1.name[15], "C");
  for (const D of [crossing(30), crossing(301), crossing(40, 0), crossing(40, 16, 0), left, right]) {
    const P = markPaths(D).R1;
    assert.ok(!P.has.some(Boolean));
    assert.deepEqual(P.vis, D.tracks.R1.vis);
    assert.deepEqual([...P.x], [...D.tracks.R1.x]);
  }
  assert.equal(markPaths(crossing(31)).R1.has[16], 1);
  assert.equal(markPaths(crossing(300)).R1.has[16], 1);
  assert.equal(markPaths(crossing(40, 16, 16, [["P", 16], ["U", 40], ["C", 16]])).R1.has[16], 1);
  assert.equal(markPaths(left).B2, undefined);
});

test("a missing neighbour cancels the pull at that end, and only seen robots push", () => {
  const D = crossing(40, 16, 1), T = D.tracks.R1;
  T.rx[0] = 6.5;
  const pulled = markPaths(D).R1;
  T.est[12] = 1;
  const straight = markPaths(D).R1;
  near(straight.x[25], 7 + 2 * 10 / 41);
  assert.ok(pulled.x[25] > straight.x[25]);
  const other = D.tracks.B1;
  delete D.absent.B1;
  other.rx.fill(8); other.ry.fill(3.4);
  assert.deepEqual(markPaths(D).R1, straight);
  other.est.fill(0);
  assert.ok(markPaths(D).R1.y[35] < 3);
  other.rx.fill(NaN);
  assert.deepEqual(markPaths(D).R1, straight);
});

test("only low robots fit under the trench, no route gives no path, a shorter clock keeps the excess speed", () => {
  const w = { fps: 30, n: 90, field, left: [[3, 1]], right: [[6, 1]] };
  assert.ok(path({ ...w, low: true }).every(p => p[1] <= 1 && p[1] >= 0.49));
  for (const low of [false, undefined]) assert.ok(path({ ...w, low }).some((p) => p[1] > 2));
  const D = crossing(), wall = { kind: "hub", poly: [[7.8, 0], [8.2, 8]] };
  D.geo = { field: { ...field, elements: [wall] } };
  const P = markPaths(D).R1;
  assert.ok(!P.has.some(Boolean));
  assert.equal(P.x[55], 7);
  assert.equal(P.vis[55], 0);
  const fast = path({ ...w, low: true, left: [[6, 3]], right: [[10.5, 3]], n: 31 });
  for (let i = 0; i < fast.length; i++) near(fast[i][0], 6 + 4.5 * (i + 1) / 32);
});

test("sample: identical simulation with paths off and on, down to every part sent by the worker", () => {
  function run(gapPaths) {
    const D = decode(structuredClone(match), geo), parts = [];
    if (gapPaths) markPaths(D);
    simulateInParts(D, D.f0, (part) => {
      if (part.last) delete part.last.ms;     // elapsed wall time
      parts.push(part);
    });
    return parts;
  }
  assert.deepEqual(run(true), run(false));
});

for (const [name, a, b, low, mm] of cases) test("lane geometry and millimetre parity: " + name, () => {
  const curve = path({ field, fps: 30, left: [a], right: [b], n: mm.length / 2, low });
  let x = 0, y = 0;
  for (const [i, p] of curve.entries()) {
    x += mm[2 * i]; y += mm[2 * i + 1];
    assert.ok(Math.hypot(1000 * p[0] - x, 1000 * p[1] - y) <= 1, name + " " + i);
  }
  const points = [a, ...curve, b];
  for (let i = 1; i < points.length; i++) {
    const [u, v] = points[i - 1], [r, s] = points[i];
    assert.ok(Math.hypot(r - u, s - v) * 30 <= 4.000001);
    // Both ends of each part inside the padded structure must be in the same free interval.
    if (name === "post" && v > 0.8487) { assert.ok(s <= v); continue; }
    if (Math.max(u, r) <= 3.5987 || Math.min(u, r) >= 5.6525) continue;
    if (name === "same side") assert.fail("unnecessary crossing");
    const ys = [u, r].map(z => u === r ? v : v + (s - v) * (Math.min(5.6525, Math.max(3.5987, z)) - u) / (r - u));
    assert.ok(ys.every(z => low && z >= 0.4935 && z < 0.8487) || ys.every(z => z > 2.0134 && z < 3.0076));
  }
});

test("changing hidden lane evidence cannot change a route", () => {
  const D = crossing(90), T = D.tracks.R1;
  T.rx.fill(3).fill(6, 106); T.ry.fill(1);
  const before = markPaths(D).R1;
  for (let i = 16; i < 106; i++) { T.rx[i] = 3 + (i - 16) / 30; T.ry[i] = 0.65; }
  assert.deepEqual(markPaths(D).R1, before);
  assert.ok(before.y[60] > 2);
});

test("an unknown robot needs an independent seen trench crossing", () => {
  const D = crossing(90, 60, 30), T = D.tracks.R1;
  T.rx.fill(3).fill(6, 150); T.ry.fill(1);
  assert.ok(markPaths(D).R1.y[105] > 2);
  for (let i = 0; i < 50; i++) { T.rx[i] = 6 - i * 0.06; T.ry[i] = 0.65; }
  assert.ok(markPaths(D).R1.y[105] < 0.85);
  T.est[23] = 1;
  assert.ok(markPaths(D).R1.y[105] > 2);
});

test("an impossible speed leaves the usual ghost in place", () => {
  const D = crossing(31);
  D.tracks.R1.rx.fill(13, 47);
  const P = markPaths(D).R1;
  assert.ok(!P.has.some(Boolean));
  assert.deepEqual(P.vis, D.tracks.R1.vis);
});

for (const [name, p, q, a, b, mm, deci] of rotation) test("turning square: " + name, () => {
  const c = Array.from({ length: 91 }, (_, i) => p.map((v, k) => v + (q[k] - v) * i / 90));
  const rad = Math.PI / 180;
  const plan = planRotation(c, a * rad, b * rad, 30, field);
  assert.ok(plan);
  near(plan.h[0], a * rad);
  near(Math.cos(plan.h.at(-1) - b * rad), 1);
  if (name === "long") assert.ok(plan.h.at(-1) - plan.h[0] < -Math.PI);
  let x = 0, y = 0;
  for (let i = 0; i < 90; i++) {
    const [u, v] = plan.p[i + 1];
    assert.ok(Math.abs(plan.h[i + 1] - plan.h[i]) <= 4 * rad + 1e-8);
    assert.ok(30 * Math.hypot(u - plan.p[i][0], v - plan.p[i][1]) <= 4.000001);
    for (let j = 0; j <= 10; j++) {
      const t = j / 10, h = (1 - t) * plan.h[i] + t * plan.h[i + 1];
      const cx = (1 - t) * plan.p[i][0] + t * u, cy = (1 - t) * plan.p[i][1] + t * v;
      const r = 0.4318 * (Math.abs(Math.sin(h)) + Math.abs(Math.cos(h)));
      if (name === "wall" || name === "overlap") {
        const allowed = name === "overlap" && i < 15 ? 0.4318 * (Math.sin(a * rad) + Math.cos(a * rad)) - p[1] : 0;
        assert.ok(r - cy <= allowed + 1e-8);
      }
      if (name === "hub" && cx >= 4.0287 && cx <= 5.2225) assert.ok(cy + r <= 3.4376);
      if ((name === "trench" || name === "long") && Math.abs(cx - 4.6256) < 0.05)
        assert.ok(cy - r >= 0.0635 && cy + r <= 50.34 * 0.0254);
    }
    if (i === 89) break;
    x += mm[2 * i]; y += mm[2 * i + 1];
    assert.ok(Math.hypot(1000 * u - x, 1000 * v - y) <= 1, name + " position " + i);
    assert.ok(Math.abs(plan.h[i + 1] / rad - deci[i] / 10) <= 0.1, name + " heading " + i);
  }
});

test("a centre that cannot escape in time gives no plan", () => {
  const trapped = Array.from({ length: 10 }, () => [4.6256, 4.0345]);
  assert.equal(planRotation(trapped, 0, 0, 30, field), null);
});
