"use strict";

function unpackReach(row, units) {
  const bytes = Uint8Array.from(atob(row.points), c => c.charCodeAt(0));
  if (bytes.length !== 4004) throw new Error("Each trace needs 1,001 samples");
  const view = new DataView(bytes.buffer);
  const speed = [], error = [];
  for (let i = 0; i <= 1000; ++i) {
    speed.push(view.getUint16(i * 4, true) / units);
    error.push(view.getUint16(i * 4 + 2, true) * 1000 / units);
  }
  return {speed, error};
}

function explainGap(a, b) {
  const speed = b.peak_speed - a.peak_speed;
  const error = (b.rms_m - a.rms_m) * 1000;
  function describe(delta, unit, decimals) {
    const value = Math.abs(delta);
    if (value <= 1e-7) return "unchanged at the displayed precision";
    const size = value < 10 ** -decimals ? "less than " + (10 ** -decimals).toFixed(decimals) : value.toFixed(decimals);
    return size + " " + unit + (delta > 0 ? " higher" : " lower");
  }
  return "With the correction, peak torso speed was " + describe(speed, "m/s", 3) +
    ". Across the two seconds, RMS hand error was " + describe(error, "mm", 1) + ".";
}

function niceTick(top) {
  const raw = Math.max(top, 0.001) / 4;
  const k = 10 ** Math.floor(Math.log10(raw));
  return k * [1, 1.25, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10].find(x => x * k >= raw);
}

if (typeof module !== "undefined") module.exports = {unpackReach, explainGap, niceTick};

if (typeof document !== "undefined") {
  const el = id => document.getElementById(id);
  const archive = JSON.parse(el("trackingData").textContent);
  const ns = "http://www.w3.org/2000/svg";
  const red = "#b5401e", green = "#006d64", ink = "#102f43", gray = "#ccdcde";
  const statuses = ["before", "after"];
  const cases = archive.before.length;
  const number = x => x.toLocaleString("en-US");
  const fixed = (x, d=3) => x.toFixed(d);
  const ms = k => k === null ? "Never" : (2*k) + " ms";
  function child(parent, name, value) {
    const x = document.createElement(name);
    if (value !== undefined) x.textContent = value;
    parent.append(x);
    return x;
  }
  function svg(parent, name, attrs, text) {
    const item = document.createElementNS(ns, name);
    for (const [key, value] of Object.entries(attrs)) item.setAttribute(key, value);
    if (text !== undefined) item.textContent = text;
    parent.append(item);
    return item;
  }
  const stats = archive.summary.all;
  el("avoided").textContent = number(stats.before.over_commands) + " to " + stats.after.over_commands;
  el("cost").textContent = stats.lower_speed_higher_rms + " of " + cases;
  function label(row) {
    if (row.kind === "vertical") {
      return (row.case === 0 ? "Hold at reset" : (row.case < 0 ? "Lower " : "Lift ") + Math.abs(row.case) + " mm");
    }
    return "Varied pose " + (row.case + 1);
  }
  const menu = el("trial");
  const vertical = child(menu, "optgroup");
  vertical.label = "Vertical offsets";
  const poses = child(menu, "optgroup");
  poses.label = "Seeded poses";
  archive.before.forEach((r, i) => {
    const option = child(r.kind === "vertical" ? vertical : poses, "option", label(r));
    option.value = i;
  });
  let index = 60, tick = 355, signals, overlays;
  function plot(key) {
    const root = el(key);
    root.replaceChildren();
    const traces = signals.map(x => x[key]);
    const hand = key === "error";
    const step = niceTick(Math.max(...traces.flat(), hand ? 27 : 0.05) * 1.03);
    const top = step * 4;
    const X = k => 65 + 415 * k / 1000;
    const Y = v => 205 - 186 * v / top;
    for (let i = 0; i <= 4; ++i) {
      const y = Y(i * step);
      svg(root, "line", {x1:65, x2:480, y1:y, y2:y, stroke:gray});
      svg(root, "text", {x:57, y:y+4, "text-anchor":"end"}, String(Number((i * step).toFixed(4))));
      svg(root, "text", {x:X(i * 250), y:227, "text-anchor":"middle"}, (i/2).toFixed(1));
    }
    svg(root, "text", {x:270, y:249, "text-anchor":"middle"}, "Seconds");
    if (hand) {
      svg(root, "line", {x1:65, x2:480, y1:Y(25), y2:Y(25), stroke:"#626981", "stroke-width":1.6, "stroke-dasharray":"3 4"});
    }
    // Draw the solid line first so ties leave both encodings visible.
    for (const slot of [1, 0]) {
      const signal = traces[slot];
      const colour = slot === 0 ? red : green;
      const path = signal.map((v, i) => (i === 0 ? "M" : "L") + X(i).toFixed(2) + " " + Y(v).toFixed(2)).join(" ");
      svg(root, "path", {d:path, stroke:colour, fill:"none", "stroke-width":slot ? 2.6 : 2.2, "stroke-dasharray":slot ? "none" : "7 4"});
      if (el("samples").checked) {
        for (let k = 0; k <= 1000; k += 25)
          svg(root,"circle",{cx:X(k),cy:Y(signal[k]),r:2.45,stroke:colour,fill:"white","stroke-width":1.2});
      }
    }
    const cursor = svg(root,"line",{y1:12,y2:205,stroke:ink,"stroke-width":1.4,opacity:0.75});
    const markers = [red, green].map(fill => svg(root,"circle",{r:5.1,fill,stroke:"white","stroke-width":1.6}));
    const caption = el(key+"Now");
    caption.replaceChildren();
    const a = child(caption, "span"); a.className="before";
    child(caption, "span","   /   ");
    const b = child(caption, "span"); b.className="after";
    const suffix = hand ? " mm" : " m/s";
    const format = v => fixed(v,hand ? 2 : 4) + suffix;
    root.onclick = event => {
      const pt = new DOMPoint(event.clientX, event.clientY).matrixTransform(root.getScreenCTM().inverse());
      cursorAt(Math.round((pt.x - 65) * 1000/415));
    };
    return k => {
      cursor.setAttribute("x1", X(k)); cursor.setAttribute("x2",X(k));
      markers.forEach((m,i) => {m.setAttribute("cx",X(k)); m.setAttribute("cy",Y(traces[i][k]));});
      a.textContent = "Original " + format(traces[0][k]);
      b.textContent = "Corrected " + format(traces[1][k]);
    };
  }
  function cursorAt(t) {
    tick = Math.max(0,Math.min(t,1000));
    el("time").value = tick;
    el("time").setAttribute("aria-valuetext", ms(tick));
    el("clock").textContent = ms(tick) + " / 2,000 ms";
    el("minus").disabled = tick === 0;
    el("plus").disabled = tick === 1000;
    overlays.forEach(update => update(tick));
  }
  function redraw() {
    overlays = [plot("speed"),plot("error")];
    cursorAt(tick);
  }
  function loadCase(i) {
    index = Math.max(0,Math.min(i,cases-1));
    menu.value = index;
    const pair = statuses.map(side => archive[side][index]);
    const [a,b] = pair;
    signals = pair.map(x => unpackReach(x, archive.units));
    el("case-title").textContent = label(a);
    el("prev").disabled = index === 0;
    el("next").disabled = index === cases-1;
    for (const button of document.querySelectorAll("[data-case]"))
      button.setAttribute("aria-pressed", +button.dataset.case === index);
    const detail = a.kind === "vertical"
      ? "Both hand targets move vertically with orientation held fixed."
      : "The arm angles and lift define two reachable hand poses. The saved case index is " + a.case + ".";
    el("scenario").textContent = "Pair " + (index+1) + " of " + cases + ". " + detail;
    el("finding").textContent = explainGap(a, b);
    const rows = [
      ["Largest absolute IK request (m/s)", r => fixed(r.peak_command)],
      ["Requests over 0.200 m/s", r => r.over_commands + " of 40"],
      ["Peak at 20 Hz (m/s)", r => fixed(r.sampled_peak,5)],
      ["Peak lower bound from positions and rates (m/s)", r => fixed(r.inferred_floor,5)],
      ["Peak at 500 Hz (m/s)", r => fixed(r.peak_speed,5)],
      ["Time of 500 Hz peak",r => ms(r.peak_tick)],
      ["Two-second hand RMS (mm)", r => fixed(1000*r.rms_m,2)],
      ["Final hand error (mm)", r => fixed(1000*r.final_m,2)],
      ["First below 25 mm",r => ms(r.first_below_tick)],
      ["Below 25 mm for the final 100 ms", r => r.terminal_100ms ? "Yes" : "No"]
    ];
    el("outcomes").replaceChildren();
    for (const [name, format] of rows) {
      const tr = child(el("outcomes"),"tr");
      child(tr,"th",name).scope = "row";
      for (const row of pair) child(tr,"td",format(row));
    }
    const missed = pair.filter(x => x.inferred_floor > x.sampled_peak + 1e-10);
    el("missed").textContent = missed.length === 2 ?
      "For both versions the logged positions already prove a peak above the sampled speeds." :
      missed.length === 1 ? "The recorded displacement proves a missed peak for the " +
      (missed[0] === a ? "original" : "corrected") + " version. For the other version this test is inconclusive." :
      "The displacement check is inconclusive for both versions. Compare the actual high-rate readings to see what happened.";
    tick = b.peak_tick;
    redraw();
  }
  function groupResults() {
    const item = archive.summary[el("group").value];
    const n = item.before.trials;
    const measures = [
      ["Original runs with a request above the setting",item.before.over_trials],
      ["Corrected runs with a request above the setting",item.after.over_trials],
      ["Lower peak speed after correction",item.differences.peak_speed.lower],
      ["Lower peak speed and higher tracking RMS",item.lower_speed_higher_rms],
      ["Original below 25 mm for the final 100 ms",item.before.last_100ms_below_25mm],
      ["Corrected below 25 mm for the final 100 ms",item.after.last_100ms_below_25mm]
    ];
    const dest = el("comparison");
    dest.replaceChildren();
    for (const [text, count] of measures) {
      const row = child(dest,"div"); row.className="row";
      const line = child(row,"p"); child(line,"span",text); child(line,"strong",count+" / "+n);
      const bar = child(row,"div"); bar.className="bar";bar.setAttribute("aria-hidden","true");
      child(bar,"span").style.width = (count*100/n)+"%";
    }
  }
  const differences = archive.after.map(r=>r.peak_speed-r.sampled_peak);
  el("miss").onclick = () => loadCase(differences.indexOf(Math.max(...differences)));
  el("miss").textContent = "Largest missed peak after correction";
  menu.onchange = () => loadCase(+menu.value);
  el("prev").onclick=()=>loadCase(index-1);
  el("next").onclick=()=>loadCase(index+1);
  el("group").onchange=groupResults;
  for (const b of document.querySelectorAll("[data-case]")) b.onclick=()=>loadCase(+b.dataset.case);
  el("time").oninput = () => cursorAt(+el("time").value);
  el("samples").onchange=redraw;
  el("minus").onclick=()=>cursorAt(tick-1);
  el("plus").onclick=()=>cursorAt(tick+1);
  el("peakA").onclick=()=>cursorAt(archive.before[index].peak_tick);
  el("peakB").onclick=()=>cursorAt(archive.after[index].peak_tick);
  el("end").onclick=()=>cursorAt(1000);
  loadCase(index);
  groupResults();
}
