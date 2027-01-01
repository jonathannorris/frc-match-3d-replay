// The heading a robot is drawn with, and the room in its hopper. Run: node --test tests/
import { test } from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import { decode, drawnHeading, drawnPath, joinParts, makeGeo, simulateInParts } from "../js/sim.js";

const read = (f) => JSON.parse(fs.readFileSync(new URL(f, import.meta.url), "utf8"));
const match = read("../data/2026onwat_qm27.json"), field = read("../data/sample/field.json"), geo = makeGeo(field);
const turn = (a) => Math.abs(Math.atan2(Math.sin(a), Math.cos(a)));

// The sample without measured headings and with every third launch left out: the fuel the score bar counted then falls
// to robots that have to turn to it
const fewer = { ...match, headings: undefined, launches: { ...match.launches, rows: match.launches.rows.filter((_, i) => i % 3) } };

test("the drawn heading follows the track after every part, the positions stay", () => {
  const D = decode(fewer, geo), J = joinParts(D), first = {}, path = {};
  for (const s in D.tracks) { first[s] = drawnPath(D.tracks[s]); path[s] = { ...first[s] }; }
  let parts = 0, turned = 0;
  simulateInParts(decode(fewer, geo), D.f0, (part) => {
    const done = J.upTo - D.f0;
    J.add(part); parts++;
    for (const s in path) {
      const T = D.tracks[s], before = path[s].h, h = path[s].h = drawnHeading(T);
      for (let i = 0; i < T.n; i++) {
        assert.ok(turn(h[i] - T.head[i]) < 0.5, `${s} ${i}`);
        if (i <= done) assert.ok(turn(h[i] - before[i]) < 1e-3, `${s} ${i}: turned after it was final`);
      }
    }
  });
  for (const s in path) {
    const now = drawnPath(D.tracks[s]);
    assert.deepEqual([now.x, now.y], [first[s].x, first[s].y]);
    for (let i = 0; i < now.h.length; i++) if (turn(now.h[i] - first[s].h[i]) > 0.5) turned++;
  }
  assert.ok(parts > 2);
  assert.ok(turned > 0, "the sample has robots the simulation turns");
});

test("smoothing never reaches across a gap", () => {
  const n = 40, ns = new Uint8Array(n).fill(1, 15, 25), head = Float32Array.from({ length: n }, (_, i) => (i < 25 ? 0 : 0.4));
  const h = drawnHeading({ n, ns, head });
  for (let i = 0; i < n; i++) assert.ok(Math.abs(h[i] - head[i]) < 1e-9);
});

test("a hopper never holds more than fits, and no fuel is lost", () => {
  // two robots wait at their outposts, empty and with a lot to score later: the chute feeds them until they are full
  const rows = ["R1", "B1"].flatMap((s) => Array.from({ length: 70 }, (_, i) => [5000 + 2 * i, 5035 + 2 * i, s, 1, "h", 0, 0, 0, 0, 1]));
  const D = decode({ ...match, headings: undefined, launches: { ...match.launches, rows } }, geo);
  for (const s of ["R1", "B1"]) {
    const T = D.tracks[s], o = geo.outpost[D.robots[s].alliance];
    T.x.fill(o.x + (s === "R1" ? -0.5 : 0.5)); T.y.fill(o.y); T.ns.fill(0);
  }
  const S = simulateInParts(D, D.f0, () => {});
  assert.ok(S.stats.outpostFeeds > 20, "the chute fed them");
  for (const s in D.tracks) assert.ok(Math.max(...S.hop[s]) <= D.robots[s].spec.cap, `${s}: ${Math.max(...S.hop[s])} of ${D.robots[s].spec.cap}`);
  assert.equal(S.stats.totalMin, S.stats.totalMax);
});
