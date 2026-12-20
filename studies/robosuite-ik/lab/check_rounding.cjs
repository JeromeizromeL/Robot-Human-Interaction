// Recheck all browser thresholds, displacement witnesses and CSV exports.
// Run with Node 18+ and no packages from the study's root.
const fs = require("node:fs");
const assert = require("node:assert/strict");
const {investigate, exportCSV} = require("./web/rounding.js");
const html = fs.readFileSync("rounding.html", "utf8");
const raw = html.match(/<script type="application\/json" id="dataset">([^<]+)<\/script>/)[1];
const data = JSON.parse(raw);
assert.ok(html.includes(fs.readFileSync("lab/web/rounding.js", "utf8")));
assert.ok(html.includes(fs.readFileSync("lab/web/rounding.css", "utf8")));
const source = JSON.parse(fs.readFileSync("data/motion/trials.json", "utf8"));
const audit = fs.readFileSync("data/rounding/results.csv","utf8").trim().split(/\r?\n/).slice(1);
let count=0, total=0, signed=0;
for(const side of ["before","after"]) {
  assert.equal(data[side].length,199);
  for(const [id,record] of data[side].entries()) {
    const ref = source[side][id];
    assert.equal(ref.sampled_peak,record.sampled);
    assert.equal(ref.peak_speed,record.peak);
    assert.equal(ref.peak_tick,record.peakTick);
    assert.equal(ref.kind,record.kind);
    assert.equal(ref.case,record.case);
    for(const [g,grid] of data.grids.entries()) {
      const result=investigate(record,g);
      const {centers,rate,best,alt,last,hiddenSum,separate,shared}=result;
      const row = [
        side,id,grid,separate,shared,best.value,best.k,best.end/2,...best.window,best.sign,
        Number(best.value>grid*500),Number(record.peak>record.sampled)
      ];
      assert.equal(row.join(","),audit[count]);
      assert.equal(best.value%500,0);
      assert.equal(centers.length,41);
      assert.equal(alt.length,41);
      assert.equal(last[best.k],best.end);
      const csv=exportCSV(result);
      if(side==="after" && id===60 && grid===1000) {
        assert.equal(csv,fs.readFileSync("data/rounding/lift.csv","utf8"));
      }
      const exported=csv.trim().split("\n");
      assert.equal(exported.length,42);
      assert.equal(exported[0],"tick,position,velocity");
      assert.equal(Math.max(...alt.map((v,j)=>Math.abs(v-centers[j]))),best.value);
      for(let j=0;j<=40;++j) {
        assert.ok(Math.abs(last[j]-rate[j])<=1000);
        assert.ok(Math.abs(hiddenSum[j])<=24*Math.abs(best.end));
        for(const x of [last[j],hiddenSum[j],centers[j],alt[j]]) assert.ok(Number.isSafeInteger(x));
        if(j>0) assert.equal(alt[j-1]+hiddenSum[j]+last[j],alt[j]);
        const [tick,height,velocity]=exported[j+1].split(",").map(Number);
        assert.equal(tick,25*j);
        assert.equal(Math.round(height*1000000),centers[j]);
        assert.equal(velocity*2000,rate[j]);
      }
      ++count;
      total += 41;
      signed += best.value > 0;
    }
  }
}
assert.equal(count,audit.length);
assert.equal(count,2786);
console.log(count,"thresholds, windows and witnesses match. Verified",total,"exported data rows.");
console.log(signed,"cases have a strictly positive critical radius.");
