// Node.js, standard library only. Never evaluate code from a downloaded page.
"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const {readingsGR1, decodeGR1} = require("./web/group.js");

const root = path.join(__dirname, "..");
const doc = fs.readFileSync(path.join(root, "explorer.html"), "utf8");
const element = doc.match(/<script id="readings" type="application\/json">(.*?)<\/script>/s);
assert.ok(element);
const {gr1: gr, frames, ticks, before, after, guard} = JSON.parse(element[1]);
assert.equal(gr.cases.length, 4960);
assert.equal(ticks.length, 253);
assert.equal(guard.length, 199);
assert.ok(ticks.includes(25) && ticks.includes(355));
for (const side of ["before","after"]) {
  assert.equal(frames[side].length, ticks.length);
  assert.ok(frames[side].every(img => img.startsWith("data:image/webp;base64,")));
  const series = side === "before" ? before : after;
  assert.equal(series.curve.length, 1001);
  assert.equal(series.sweep.length, 71);
  assert.equal(series.control.length, 40);
}

// All placements, both controllers, four loss patterns, at both ends of
// the noise slider. The last pattern is deliberately outside the bound.
let decisions = 0, ambiguous = 0;
for (const side of ["before","after"]) {
  for (let k = 0; k < gr.cases.length; k++) {
    const truth = side === "before" ? gr.cases[k] : [0,1,2];
    for (const mode of [0,1,2,3]) {
      for (const noise of [0,99]) {
        const y = readingsGR1(gr, side, k, mode, noise);
        const answer = decodeGR1(gr, y, gr.radius * 0.995, mode >= 2 ? 1 : 0);
        const states = answer.map(item => item.answer);
        for (let j = 0; j < gr.names.length; j++) {
          const expected = truth.includes(j) ? (mode === 3 ? "Undecided" : "Limited") : "Free";
          assert.equal(states[j], expected);
        }
        if (mode === 3) ambiguous++;
        else decisions++;
      }
    }
  }
}
console.log(decisions, "identifications and", ambiguous, "deliberate ambiguities match the records.");

const {nominalTrace, allowedSlots} = require("./web/logs.js");
const commandResults = JSON.parse(fs.readFileSync(path.join(root,"data","commands","summary.json"),"utf8"));
const log = JSON.parse(element[1]).log;
for (const side of ["before","after"]) {
  const report = commandResults[side];
  for (const part of ["lift","vertical","reset","turned","combined"]) {
    const possible = allowedSlots(log[side], part, 0.004);
    const candidates = possible.flatMap((x,i) => x ? [i] : []);
    assert.deepEqual(candidates, report[part].eligible_slots);
  }
  const radius = nominalTrace(log[side]);
  assert.equal(radius.length,200);
  for (const [b,x] of radius) {
    assert.equal(x > 0.4, b <= report.boundary_example.budget);
    if (b) assert.ok(x <= radius[b-1][1]);
  }
  assert.ok(Math.abs(radius[90][1] - 50 * report.boundary_example.nominal_margin) < 1e-12);
  assert.ok(Math.abs(radius[91][1] - 50 * report.boundary_example.next_margin) < 1e-12);
}
console.log("Ten log candidate sets and 400 error budgets passed.");
