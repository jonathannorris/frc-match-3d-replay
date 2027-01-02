// Which kind of robot each team is drawn with (build_teamlooks.py, team_types_season.json)
import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import { modelOf, lookRow, shooterOf } from "../js/sim.js";

const S = JSON.parse(fs.readFileSync(new URL("../team_types_season.json", import.meta.url)));

const P = JSON.parse(fs.readFileSync(new URL("../team_types_photos.json", import.meta.url)));

test("a double has two fixed lanes", () => {
  const t = Object.keys(P).find((k) => modelOf(k) === "double"), s = shooterOf(t);
  assert.equal(s.turret, false);
  assert.equal(s.lanes.length, 2);
});

test("1690 has one turret (the owner's word)", () => {
  assert.equal(modelOf("1690"), "turret");
  const s = shooterOf("1690");
  assert.equal(s.turret, true);
  assert.equal(s.lanes.length, 1);
});

test("a robot that the season shows turning its shooter has a turret, one that turns itself has none", () => {
  const kind = (t) => lookRow(String(t))[0], described = (t) => modelOf(String(t)) === "described";
  const no = S.turns.filter((t) => !"t2".includes(kind(t)));
  assert.deepEqual(no, []);
  const plainly = (t) => ["turret", "twin"].includes(P[t]?.type) && P[t].sure === "high";      // seen in its own photo
  const yes = [...S.wide, ...S.fixed].filter((t) => !described(t) && !plainly(t) && "t2".includes(kind(t)));
  assert.deepEqual(yes, []);
});

test("no team is in two lists", () => {
  const all = [...S.turns, ...S.wide, ...S.fixed];
  assert.equal(new Set(all).size, all.length);
});

test("a team nobody knows stays plain", () => assert.equal(modelOf("99999"), "plain"));
