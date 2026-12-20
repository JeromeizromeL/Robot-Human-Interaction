"use strict";
// All distances and per-tick displacements in this study are exact, safe
// integers in nanometres. A 0.5 mm/s velocity radius allows 1,000 nm/tick.
const HALF_RATE = 1000, HIDDEN = 24, NM = 1000000;
const clamp = (value, lo, hi) => Math.max(lo, Math.min(hi, value));

function investigate(record, grid) {
  const centers = record.q[grid].map(x => x * 1000);
  const rate = record.v.map(x => x * 2000);
  function trial(k, end) {
    const cap = HIDDEN * Math.abs(end);
    let critical = 0, single = 0, window = [0, 0], sign = 0;
    // Prefix sums bound the rise and fall over all contiguous windows.
    let low = 0, high = 0, lastMax = 0, lastMin = 0, maxLow = 0, minHigh = 0;
    const lo = [], hi = [];
    for (let j = 1; j < rate.length; ++j) {
      const a = (k === j ? end : rate[j] - HALF_RATE) - cap;
      const b = (k === j ? end : rate[j] + HALF_RATE) + cap;
      lo.push(a);
      hi.push(b);
      const dx = centers[j] - centers[j - 1];
      single = Math.max(single, dx - b, a - dx);
      low += dx - a;
      high += dx - b;
      if (high - minHigh > critical) {
        critical = high - minHigh;
        window = [lastMin, j];
        sign = 1;
      }
      if (maxLow - low > critical) {
        critical = maxLow - low;
        window = [lastMax, j];
        sign = -1;
      }
      if (high < minHigh) { minHigh = high; lastMin = j; }
      if (low > maxLow) { maxLow = low; lastMax = j; }
    }
    return {k, end, value:critical / 2, single:single / 2, lo, hi, window, sign};
  }
  const largest = Math.max(...rate.map(Math.abs)) + HALF_RATE;
  const relaxed = trial(-1, largest);
  let best;
  for (let i = 0; i < rate.length; ++i) {
    for (const direction of [-1, 1]) {
      const candidate = rate[i] + direction * HALF_RATE;
      if (direction * candidate < 0) continue;
      const r = trial(i, candidate);
      if (!best || r.value < best.value) best = r;
    }
  }
  // Reconstruct a history at the critical radius. Every adjacent pair
  // agrees on its shared position. The final sampled rate is kept in its box.
  const {value, lo, hi, k, end} = best;
  const lower = [centers[0] - value], upper = [centers[0] + value];
  for (let j=1; j<centers.length; ++j) {
    lower.push(Math.max(centers[j] - value, lower[j-1] + lo[j-1]));
    upper.push(Math.min(centers[j] + value, upper[j-1] + hi[j-1]));
    if (lower[j] > upper[j]) throw Error("Empty intersection");
  }
  const alt = centers.slice(), last = rate.slice(), hiddenSum = [0];
  const n = alt.length - 1;
  alt[n] = clamp(centers[n], lower[n], upper[n]);
  for (let i = n - 1; i >= 0; --i) {
    const a = Math.max(lower[i], alt[i+1] - hi[i]);
    const b = Math.min(upper[i], alt[i+1] - lo[i]);
    if (a > b) throw Error("Unreachable height");
    alt[i] = clamp(centers[i], a, b);
  }
  last[k] = end;
  for (let i=1; i<=n; ++i) {
    const dx = alt[i] - alt[i-1];
    if (i !== k) last[i] = clamp(dx, rate[i] - HALF_RATE, rate[i] + HALF_RATE);
    hiddenSum.push(dx - last[i]);
    if (Math.abs(dx - last[i]) > HIDDEN * Math.abs(end)) throw Error("Witness rate is too large");
  }
  return {centers,rate,best,alt,last,hiddenSum,largest,separate:relaxed.single,shared:relaxed.value};
}

function exportCSV(caseData) {
  const rows = ["tick,position,velocity"];
  caseData.centers.forEach((q,i) => rows.push([i*25,q/NM,caseData.rate[i]/2000].join(",")));
  return rows.join("\n") + "\n";
}

function launch(data) {
  const $ = s => document.getElementById(s);
  const output = (s,v) => {$(s).textContent = v;};
  const t = (x, decimals=4) => String(Number(x.toFixed(decimals)));
  const mm = x => t(x/NM) + " mm";
  const name = entry => entry.kind === "vertical" ?
    "Vertical " + (entry.case > 0 ? "+" : "") + entry.case + " mm" : "Varied pose " + (1 + entry.case);
  let example, result, native, allowed, height, filename;
  const known = new Map();
  const svg = $("graph");
  $("ticks").innerHTML = "<i></i>".repeat(26);
  data.after.forEach((r, i) => $("trial").add(new Option(name(r),i)));
  data.grids.forEach((g,i) => $("grid").add(new Option(t(g/1000) + " mm",i)));

  function plot() {
    if (!result) return;
    const w = Math.max(180, Math.floor(svg.getBoundingClientRect().width)), small = w < 445;
    const h = small ? 222 : 246;
    const padding = {l:small?41:49,r:22,t:26,b:47};
    const width = w - padding.l - padding.r, depth = h - padding.t - padding.b;
    const x = i => padding.l + width*i/(result.centers.length-1);
    const y = v => padding.t + depth*(0.5 - 0.5*v/height);
    const delta = result.alt.map((a,i) => a - result.centers[i]);
    const poly = delta.map((v,i) => x(i)+","+y(v)).join(" ");
    const [a,b] = result.best.window;
    let s = '<title id="graphicLabel">Alternative position minus rounded reading, in millimetres</title>';
    s += '<desc id="graphDesc">The largest shift in this alternative is '+mm(result.best.value)+
      '. You allow '+mm(allowed)+'. '+$("verdict").textContent+'</desc>';
    s += '<rect x="'+padding.l+'" y="'+y(allowed)+'" width="'+width+'" height="'+
      Math.max(0,y(-allowed)-y(allowed))+'" fill="#daf2ed"/>';
    for (const n of [-1,1]) {
      s += '<path d="M '+padding.l+' '+y(n*allowed)+' h '+width+'" stroke="#00786f" stroke-dasharray="5 4"/>';
    }
    const label = (tx,ty,value,anchor="middle",size=11.3) => '<text x="'+tx+'" y="'+ty+
      '" fill="#415e69" font-size="'+size+'" text-anchor="'+anchor+'">'+value+'</text>';
    s += label(padding.l,15,"Height shift (mm)","start",12);
    for (const m of [-1,-0.5,0,0.5,1]) {
      s += '<path d="M '+padding.l+' '+y(m*height)+' h '+width+'" stroke="'+
        (m === 0 ? "#849da4":"#d2e2e3")+'"/>';
      s += label(padding.l-6,y(m*height)+4,t(m*height/NM,3),"end",small?10.5:11.5);
    }
    for (let j=0;j<=40;j+=small?10:5) s += label(x(j),h-23,j*50,"middle",small?10.3:11.5);
    s += label(x(20),h-6,"Time in simulation (ms)","middle",12);
    s += '<polyline fill="none" stroke="#c34b25" stroke-width="2.25" stroke-linejoin="round" points="'+poly+'"/>';
    delta.forEach((v,i) => {
      const highlight = result.best.value > 0 && (a === i || b === i);
      s += '<circle cx="'+x(i)+'" cy="'+y(v)+'" r="'+(highlight?4.6:small?1.75:2.65)+
        '" fill="'+(highlight?'#102f43':'#c34b25')+'" stroke="white" stroke-width="0.85"><title>'+
        i*50+' ms, '+mm(v)+'</title></circle>';
    });
    svg.setAttribute("viewBox","0 0 "+w+" "+h);
    svg.setAttribute("height",h);
    svg.innerHTML=s;
  }

  function adjust(nanometres) {
    allowed = nanometres;
    $("radius").value = String(allowed/500);
    $("radius").setAttribute("aria-valuetext",mm(allowed));
    output("value","±" + mm(allowed));
    const strict = allowed < result.best.value;
    $("result").classList.toggle("maybe", !strict);
    output("verdict",strict ? "A peak was missed" : "The log is inconclusive");
    output("interpret",strict ?
      "Every compatible history has a hidden speed higher than every sampled speed. The orange alternative needs more freedom than this band allows." :
      "The orange alternative fits. It matches the rounded record without needing a higher hidden speed. Faster histories are also possible.");
    output("decision",allowed < result.separate ? "An individual 50 ms gap already proves it." :
      strict ? "The proof needs the full log. Each 50 ms gap alone passes the simpler check." :
      allowed === result.best.value ? "At equality, an alternative first becomes possible." :
      "A larger allowance cannot rule out a history that already fits.");
    output("command","python rounded_peak.py "+filename+" --dt 0.002 --steps 25 --rate-error 0.5 --position-error "+t(allowed/NM));
    output("graph-caption", (allowed === native ? "The band uses half the rounding increment." :
      "This is a hypothetical error bound. The recorded simulation might fall outside a narrower band.") +
      (result.best.value === 0 ? " No shift is needed." : " Dark dots mark the limiting pair of samples."));
    plot();
  }

  function change() {
    const side=$("side").value, i=+$("trial").value, g=+$("grid").value;
    const grid = data.grids[g];
    example = data[side][i];
    filename="tiago-"+side+"-"+i+"-"+grid+"um.csv";
    result=investigate(example,g);
    native=grid*500;
    const best=result.best;
    const target=Math.max(best.value,native)*1.3;
    const scale=10**Math.floor(Math.log10(target));
    height=Math.ceil(target/scale)*scale;
    $("radius").max = String(height/500);
    $("below").disabled = best.value === 0;
    $("reveal").open=false;
    output("single",mm(result.separate));
    output("limit",mm(best.value));
    const key=side+g;
    if(!known.has(key)) {
      let count=0, separate=0;
      for (const record of data[side]) {
        const r=investigate(record,g);
        count+=Number(r.best.value > native);
        separate+=Number(r.separate > native);
      }
      known.set(key,[count,separate]);
    }
    const [count,separate]=known.get(key);
    output("sample-note","With the "+(side==="after"?"corrected":"original")+" controller and "+t(grid/1000)+
      " mm rounding, the full log proves a miss for "+count+" of 199 targets. Separate gaps do so for "+
      separate+". These counts use half an increment of uncertainty.");
    output("truth","The 20 Hz readings peak at "+t(example.sampled*1000,3)+" mm/s. The 500 Hz trace reaches "+
      t(example.peak*1000,3)+" mm/s at "+(example.peakTick*2)+" ms. "+
      (example.peak>example.sampled ? "The faster recording contains a higher speed." : "The sampled record captured the peak."));
    const [a,b]=best.window;
    if(best.value>0) {
      const distance = best.sign*(result.centers[b] - result.centers[a]);
      const bound = distance - 2*best.value;
      output("interval","The limiting interval runs from "+a*50+" to "+b*50+" ms");
      output("explain","Take "+(best.sign===1?"up":"down")+" as positive. The reported displacement over this interval is "+
        mm(distance)+". When sample "+best.k+" sets the hidden speed ceiling at "+t(Math.abs(best.end)/2000)+
        " mm/s, the largest possible signed displacement is "+mm(bound)+".");
      output("detail","The difference is "+mm(2*best.value)+". Splitting it equally between the two height readings requires "+
        mm(best.value)+" at each end. This is the most favorable choice after testing the possible signed rates at all 41 samples.");
    } else {
      output("interval","The reported heights already fit");
      output("explain","A compatible history can keep every reported height unchanged. The velocity readings still allow ±0.5 mm/s.");
      output("detail","The alternative uses sample "+best.k+" at "+best.k*50+
        " ms to bound the hidden speeds at "+t(Math.abs(best.end)/2000)+
        " mm/s. A larger hidden peak is possible, but the log alone cannot prove it.");
    }
    $("rows").replaceChildren();
    result.centers.forEach((q,j) => {
      const row=document.createElement("tr");
      const vals=[j*50,t(q/NM),example.v[j],t(result.alt[j]/NM),j?t(result.hiddenSum[j]/(HIDDEN*2000),5):"—",t(result.last[j]/2000)];
      for(const item of vals) {
        const cell=document.createElement("td");
        cell.textContent=item;
        row.appendChild(cell);
      }
      $("rows").appendChild(row);
    });
    adjust(native);
  }

  function reset() {
    $("side").value="after";
    $("trial").value="60";
    $("grid").value="3";
    change();
  }
  $("reset").onclick=reset;
  $("radius").oninput=e=>adjust(Number(e.target.value)*500);
  $("boundary").onclick=()=>adjust(result.best.value);
  $("below").onclick=()=>adjust(Math.max(0,result.best.value-500));
  $("actual").onclick=()=>adjust(native);
  $("save").onclick=()=>{
    const link=document.createElement("a");
    link.href=URL.createObjectURL(new Blob([exportCSV(result)],{type:"text/csv;charset=utf-8"}));
    link.download=filename;
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(()=>URL.revokeObjectURL(link.href),1500);
  };
  for (const id of ["side","trial","grid"]) $(id).onchange=change;
  reset();
  new ResizeObserver(plot).observe(svg.parentElement);
}

if (typeof document !== "undefined") launch(JSON.parse(document.getElementById("dataset").textContent));
if (typeof module !== "undefined") module.exports = {investigate, exportCSV};
