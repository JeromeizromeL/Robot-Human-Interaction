// Validate every embedded chart point and displayed metric against the local evidence.
"use strict";
const fs = require("node:fs");
const path = require("node:path");
const zlib = require("node:zlib");
const assert = require("node:assert/strict");
const {unpackReach, niceTick, explainGap} = require("./web/tracking.js");
const root = path.join(__dirname, "..");
const data = path.join(root, "data", "motion");
const doc = fs.readFileSync(path.join(root, "tracking.html"),"utf8");
const match = doc.match(/<script id="trackingData" type="application\/json">(.*?)<\/script>/s);
assert.ok(match);
const set = JSON.parse(match[1]);
const ref = JSON.parse(fs.readFileSync(path.join(data,"trials.json"), "utf8"));
assert.deepEqual(set.summary, JSON.parse(fs.readFileSync(path.join(data,"summary.json"),"utf8")));
assert.equal(set.units, 20000);
let points = 0, largest = 0;
for (const side of ["before","after"]) {
  const file = fs.readFileSync(path.join(data,side+"-motion.csv.gz"));
  const lines = zlib.gunzipSync(file).toString("utf8").trimEnd().split("\n");
  assert.equal(lines.length, 1+199*1001);
  assert.equal(lines[0],"trial,kind,case,tick,torso,velocity,error_m");
  assert.equal(set[side].length, 199);
  for (let i=0; i<199; ++i) {
    const {points:encoded,...summary} = set[side][i];
    assert.ok(encoded);
    assert.deepEqual(summary,ref[side][i]);
    const trace = unpackReach(set[side][i], set.units);
    for (let tick=0;tick<=1000;++tick) {
      const row = lines[1+1001*i+tick].split(",");
      assert.equal(+row[0],i);
      assert.equal(row[1],summary.kind);
      assert.equal(+row[2],summary.case);
      assert.equal(+row[3],tick);
      largest = Math.max(largest,
        Math.abs(Math.abs(+row[5])-trace.speed[tick]),
        Math.abs(+row[6]-trace.error[tick]/1000));
      points+=2;
    }
    for (const curve of [trace.speed,trace.error]) {
      const max = Math.max(...curve);
      assert.ok(niceTick(max*1.03)*4 >= max);
    }
  }
}
assert.ok(largest<=0.5/set.units+1e-14);
for(let i=0;i<199;++i) {
  const msg = explainGap(set.before[i],set.after[i]);
  assert.doesNotMatch(msg,/NaN|undefined|Infinity/);
}
console.log(points, "values checked. Largest rounding error in SI units",largest);
console.log("398 sets of metrics and 199 comparisons verified.");
