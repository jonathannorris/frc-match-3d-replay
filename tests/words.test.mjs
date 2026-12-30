// The replay says scoring attempts, passes and fuel: no shooting words and no balls in the texts it shows (names in the code may stay).
import { test } from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";

test("the texts of the replay", () => {
  const s = fs.readFileSync(new URL("../js/replay.js", import.meta.url), "utf8").replace(/\/\*[\s\S]*?\*\//g, "").replace(/^\s*\/\/.*$/gm, "").replace(/\s\/\/ .*$/gm, "");
  // the text between tags, and every quoted or template text with a space or capitals in it, outside ${...}
  const said = [...s.matchAll(/>([^<>`]+)</g), ...s.replace(/\$\{[^{}]*\}/g, "#").matchAll(/"([^"\n]*)"|`([^`<\n]*)`/g)].map((m) => m[1] ?? m[2]);
  const shown = said.filter((t) => /[A-Za-z]\S* \S|^[A-Z ]{4,}$/.test(t) && !/[;=]|&&/.test(t) && !/^(replay3d:|\[perf\]|work )/.test(t));   // not what goes to the console
  assert.ok(shown.some((t) => t.includes("Scoring attempts and passes")), "the texts were found");
  assert.deepEqual(shown.filter((t) => /\b(shots?|shoot\w*|launch\w*|fired?|firing|balls?)\b/i.test(t)).map((t) => t.trim().slice(0, 120)), []);
});
