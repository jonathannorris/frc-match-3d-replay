// The browser's conversion (js/sitedata.js) and build_data.py must give the same match, value for value: the sample match.
import { test } from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import { buildFromSite } from "../js/sitedata.js";

const read = (f) => JSON.parse(fs.readFileSync(new URL(`../data/${f}`, import.meta.url), "utf8"));
test("sample match: converted in the browser as by build_data.py", () => {
  const id = "2026onwat_qm27", dir = `sample/${id}`;
  const got = buildFromSite(read(`${dir}/frames.json`), read(`${dir}/meta.json`), read("sample/field.json"), read("sample/replay3d/team_types.json"), id);
  assert.deepEqual(JSON.parse(JSON.stringify(got)), read(`${id}.json`));
});
