// Where the robots stand when the match starts (js/start.js)
import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import { withStart, startPlace } from "../js/start.js";

const field = JSON.parse(fs.readFileSync(new URL("../data/sample/field.json", import.meta.url)));
const line = field.zone_bounds.blue_alliance_zone[1], fps = 30, f0 = 90, n = 300;
const steps = (v) => { let p = 0; return v.map((q) => { const c = Math.round(q * 100), d = c - p; p = c; return d; }); };
const places = (d) => { let a = 0; return d.map((q) => (a += q) / 100); };
function match(slot, xy, est = []) {
  const P = Array.from({ length: n }, (_, i) => xy(i / fps));
  return { fps, f0, frames: 600, events: { match_start: f0 }, robots: { [slot]: { alliance: slot[0] === "R" ? "red" : "blue", type: "low" } },
    tracks: { [slot]: { n, x: steps(P.map((p) => p[0])), y: steps(P.map((p) => p[1])), est, sp: new Array(100).fill(0), ids: [["C", n]] } } };
}
const red = (x) => field.length - x;

test("a robot already under way comes from the line, through the trench, and then is where it was measured", () => {
  for (const [slot, side] of [["B1", (x) => x], ["R1", red]]) {
    const m = match(slot, (t) => [side(line + 2 + 3.6 * Math.min(t, 1)), 0.75]), q = withStart(m, field), t = q.tracks[slot], K = f0 - q.f0;
    assert.equal(K, 45); assert.equal(t.n, n + K); assert.equal(t.start, K); assert.equal(t.ids[0][1], n + K); assert.equal(t.sp.length, 100 + K / 3);
    const x = places(t.x), y = places(t.y), u = x.map((v) => side(v) - line);
    assert.ok(u[0] <= 0.41 && u[0] >= -0.46, `starts at ${u[0]}`);
    for (let i = 1; i < K; i++) { assert.ok(u[i] >= u[i - 1] - 0.011, "never backwards"); assert.ok((u[i] - u[i - 1]) * fps < 5.5); assert.ok(Math.abs(y[i] - 0.75) < 0.02); }
    assert.deepEqual(x.slice(K), places(m.tracks[slot].x));
  }
});

test("a robot not seen at the start waits at the line", () => {
  const m = match("B2", (t) => [line + 4 - Math.max(0, t - 4) * 0.5, 4], [[f0, f0 + 120]]), q = withStart(m, field), x = places(q.tracks.B2.x), K = f0 - q.f0;
  for (let i = 0; i < K + 120; i++) assert.ok(x[i] <= line - 0.42 && x[i] >= line - 0.46);
  assert.deepEqual(x.slice(K + 120), places(m.tracks.B2.x).slice(120));
});

test("a robot standing off the line is moved onto it, and is where it was measured once it has driven", () => {
  const m = match("B3", (t) => [line + 1 + Math.max(0, t - 2) * 1.5, 0.8]), q = withStart(m, field), x = places(q.tracks.B3.x);
  assert.equal(q.f0, f0);                                     // no lead needed
  assert.ok(x[0] <= line + 0.41); assert.ok(x[59] <= line + 0.41);
  assert.deepEqual(x.slice(200), places(m.tracks.B3.x).slice(200));
});

test("three robots first seen in one place start side by side", () => {
  const one = (k) => match("B" + k, (t) => [line + 2 - Math.max(0, t - 3) * 0.4, 4 + 0.1 * k], [[f0, f0 + 90]]), m = one(1);
  m.tracks = { ...m.tracks, ...one(2).tracks, ...one(3).tracks }; m.robots = { ...m.robots, ...one(2).robots, ...one(3).robots };
  const q = withStart(m, field), y = [1, 2, 3].map((k) => places(q.tracks["B" + k].y)[0]).sort((a, b) => a - b);
  assert.ok(y[1] - y[0] > 0.86 && y[2] - y[1] > 0.86, y.join());
});

test("a robot does not drive through the trench's post or the hub, nor jump, at 29.97 pictures a second too", () => {
  for (const rate of [30, 29.97, 59.94]) for (const y of [1.2, 1.4, 3.4, 4.2, 6.6]) for (const hidden of [0, 20, 30, 31]) {
    const m = match("B1", (t) => [line + 1.9 + 3 * Math.min(t, 1.5), y], hidden ? [[f0, f0 + hidden]] : []); m.fps = rate;
    const q = withStart(m, field), t = q.tracks.B1, X = places(t.x), Y = places(t.y), long = hidden > Math.round(rate);
    for (let i = 1; i < t.start + (long ? -1 : 1); i++) {
      const u = X[i] - line, d = Math.min(Y[i], field.width - Y[i]);
      assert.ok(Math.hypot(X[i] - X[i - 1], Y[i] - Y[i - 1]) * rate < Math.max(5.7, 3.36 * rate / 30), `${rate} ${y} ${hidden} ${i}`);
      if (u > -0.4 && u < 1.5) assert.ok(d < 0.9 || (d > 1.95 && d < 3.06), `${rate} ${y} ${hidden} ${i}: ${u} ${Y[i]}`);
    }
  }
});

test("left alone: a robot at the line, a place far off, tracks that begin later than the match", () => {
  for (const m of [match("B1", () => [line - 0.44, 3]), match("B1", () => [line + 9, 3])]) assert.equal(withStart(m, field), m);
  const late = match("B1", (t) => [line + 2 + 3 * Math.min(t, 1), 0.75]); late.events.match_start = f0 - 200;
  assert.equal(withStart(late, field), late);
});

test("no start place touches the bump, the trench's post or the wall", () => {
  for (let u = -2; u <= 3; u += 0.1) for (let y = 0; y <= field.width; y += 0.1) {
    const [a, b] = startPlace(u, y, field), d = Math.min(b, field.width - b);
    assert.ok(a >= -0.451 && a <= 0.401 && d >= 0.449);
    if (a > -0.429) assert.ok(d <= 0.85);
  }
});
