"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const data = JSON.parse($("readings").textContent);
  $("readings").remove();
  const sides = ["before", "after"];
  const colours = ["#b6411f", "#006f65"];
  const ink = "#102f43", grey = "#526d7b", faint = "#d8e4e7";
  const f = (x, d = 3) => (Math.abs(x) < Math.pow(10, -d) / 2 ? 0 : x).toFixed(d).replace("-", "−");
  const signed = x => (x > 0 ? "+" : "") + f(x, 0);
  const txt = (x, y, content, size = 16, fill = grey, anchor = "middle", bold = false) =>
    '<text font-family="Segoe UI,Arial,sans-serif" x="' + x + '" y="' + y + '" fill="' + fill +
    '" font-size="' + size + '" text-anchor="' + anchor + '" font-weight="' + (bold ? "650" : "400") +
    '" dominant-baseline="middle">' + content + "</text>";
  const rect = (x, y, w, h, fill, stroke, radius = 8) =>
    '<rect x="' + x + '" y="' + y + '" width="' + w + '" height="' + h + '" rx="' + radius +
    '" fill="' + fill + '" stroke="' + stroke + '" stroke-width="1.5"/>';
  const line = (x1, y1, x2, y2, colour, width = 1, dash = "") =>
    '<line x1="' + x1 + '" y1="' + y1 + '" x2="' + x2 + '" y2="' + y2 + '" stroke="' + colour +
    '" stroke-width="' + width + '" stroke-dasharray="' + dash + '"/>';
  const circle = (x, y, colour) => '<circle cx="' + x + '" cy="' + y +
    '" r="6" fill="' + colour + '" stroke="white" stroke-width="2"/>';
  const poly = (points, colour, dash = "") => '<polyline points="' + points +
    '" fill="none" stroke="' + colour + '" stroke-width="3" stroke-linecap="round" stroke-linejoin="round" stroke-dasharray="' + dash + '"/>';
  const find = (list, key) => list.find(row => row[0] === key);
  function chooser(id, change) {
    $(id).querySelectorAll("button").forEach(button => button.addEventListener("click", () => {
      $(id).querySelectorAll("button").forEach(b => b.setAttribute("aria-pressed", String(b === button)));
      change(button.dataset.choice);
    }));
  }
  $("hero").src = data.pose.reset;
  $("poseA").src = data.pose.patched;
  $("poseB").src = data.pose.bounded;
  function mapping(mode) {
    const ok = mode === "patched", slot = ok ? 0 : 3, hue = colours[Number(ok)];
    let g = txt(115, 21, "Model ID", 22, ink, "middle", true) +
      txt(483, 21, "Solver slot", 22, ink, "middle", true);
    const names = [["Base X", "Base Y", "Base yaw", "Torso"], ["Torso", "Head 1", "Head 2", "R arm 1"]];
    for (let k = 0; k < 2; k++) {
      for (let j = 0; j < 4; j++) {
        const left = k ? 378 : 8, top = 49 + 65 * j;
        const selected = j === (k ? slot : 3);
        const fill = !k || ok ? "#dff2ee" : "#fce3d8";
        const edge = k ? hue : colours[1];
        g += rect(left, top, 214, 52, selected ? fill : "#f4f7f7", selected ? edge : "#dce6ea");
        g += txt(left + 23, top + 27, j, 21, selected ? edge : grey, "middle", true);
        g += line(left + 47, top + 10, left + 47, top + 42, "#b4c5cd", 1);
        g += txt(left + 65, top + 27, names[k][j], 23, ink, "start", selected);
      }
    }
    const y = 75 + slot * 65;
    g += '<path d="M222 270 C318 270 279 ' + y + ' 365 ' + y + '" fill="none" stroke="' + hue +
      '" stroke-width="4.5" stroke-linecap="round"/>';
    g += '<path d="M359 ' + (y-9) + ' l16 9 -16 9 z" fill="' + hue + '"/>';
    g += txt(301, 316, "First four entries in each list", 18, grey);
    $("mapping").innerHTML = g;
    $("mapping").setAttribute("aria-label", "Model ID 3 maps to " + (ok ? "slot 0, torso" : "slot 3, first right-arm joint"));
    $("mapTitle").textContent = ok ? "Slot 0 controls the torso" : "Slot 3 controls the arm";
    $("mapDesc").textContent = ok ? "Looking up the torso by its name applies the limit to the first entry in the controller’s own list." :
      "Reusing the simulator’s ID places the torso limit on the right arm. The torso loses its extra cap.";
    $("mapRate").textContent = f(find(data[ok ? "after" : "before"].sweep, 200)[1]) + " m/s";
    $("mapRate").className = "big " + (ok ? "teal" : "rust");
  }
  chooser("lookup", mapping);
  mapping("original");

  // Build each plot once. Updating a selection only moves the markers.
  function graph(id, series, xTicks, yTicks, yLimits, unit, threshold = false) {
    const svg = $(id), W = svg.viewBox.baseVal.width, H = svg.viewBox.baseVal.height;
    const x0 = 46, x1 = W-34, y0 = H-44, y1 = 17;
    const xx = v => x0 + (x1 - x0) * (v - xTicks[0]) / (xTicks[xTicks.length - 1] - xTicks[0]);
    const yy = v => y0 - (y0-y1) * (v-yLimits[0]) / (yLimits[1]-yLimits[0]);
    let body = "";
    for (const v of yTicks) {
      body += line(x0, yy(v), x1, yy(v), v === 0 ? "#afc4ce" : faint, v === 0 ? 1.7 : 1.1);
      body += txt(x0-9, yy(v), String(v).replace("-", "−"), 17, grey, "end");
    }
    for (const v of xTicks) body += txt(xx(v), y0+23, String(v).replace("-", "−") + unit, 17);
    if (threshold) for (const y of [-0.2, 0.2]) body += line(x0, yy(y), x1, yy(y), grey, 2.2, "2 5");
    for (const [j, values] of series.entries()) {
      body += poly(values.map(v => xx(v[0]).toFixed(2) + "," + yy(v[1]).toFixed(2)).join(" "), colours[j], j ? "7 4" : "");
    }
    svg.innerHTML = body + '<g class="marker"></g>';
    const marker = svg.querySelector(".marker");
    return idx => {
      const x = xx(series[0][idx][0]);
      marker.innerHTML = line(x, y0, x, y1, grey, 1.4, "4 3") +
        series.map((s, i) => circle(x, yy(s[idx][1]), colours[i])).join("");
    };
  }
  const sweep = graph("sweep", sides.map(k => data[k].sweep), [-100,0,100,200,250], [-2,-1,0,1,2], [-2.05,2.1], "", true);
  function lift() {
    const mm = Number($("height").value), idx = (mm + 100) / 5;
    $("heightRead").textContent = signed(mm) + " mm";
    $("height").setAttribute("aria-valuetext", signed(mm) + " millimetres");
    sweep(idx);
    const a = data.before.sweep[idx], b = data.after.sweep[idx];
    const row = (metric, left, right) => '<tr><th scope="row">' + metric + '</th><td>' + left + '</td><td>' + right + '</td></tr>';
    const over = Math.abs(a[1]) > 0.200000001;
    $("results").innerHTML = row("Rate (m/s)",f(a[1]),f(b[1])) +
      row("Goal (mm)",f(a[2]*1000,1),f(b[2]*1000,1)) +
      row("Above cap?",over ? '<b class="rust">Yes</b>' : "No", '<b class="teal">No</b>');
    $("explainRate").textContent = mm === 0 ?
      "The hand targets stay fixed. Posture control still requests " + f(a[1]) + " m/s at the torso as the joints move toward their rest positions. The corrected request stops at −0.200 m/s." :
      over ?
      "The original command magnitude is " + f(Math.abs(a[1])/0.2, 2) + " times the setting. The corrected torso target moves by at most 20 mm in one solve." :
      "The original torso rate is already inside the cap. This target alone cannot reveal which slot received the limit.";
  }
  $("height").addEventListener("input", lift);
  $("quickLift").querySelectorAll("button").forEach(b => b.onclick = () => { $("height").value = b.dataset.mm; lift(); });
  lift();

  const velocity = graph("speeds", sides.map(k => data[k].curve.map((r,i) => [i/500, r[0]])), [0,0.5,1,1.5,2], [0,.2,.4,.6], [-.07,.62], "s");
  const distance = graph("gaps", sides.map(k => data[k].curve.map((r,i) => [i/500, r[1]*1000])), [0,0.5,1,1.5,2], [0,50,100,150,200], [0,209], "s");
  let playing = false, start = 0, handle = 0, prev = -1;
  function display(frame) {
    if (prev === frame) return;
    prev = frame;
    const tick = data.ticks[frame], timestamp = (tick/500).toFixed(3);
    $("timeline").value = frame;
    $("timeline").setAttribute("aria-valuetext", timestamp + " seconds");
    $("clock").textContent = timestamp + " s";
    velocity(tick); distance(tick);
    const stat = (metric, val) => "<div><dt>" + metric + "</dt><dd>" + val + "</dd></div>";
    sides.forEach((k,i) => {
      const suffix = i ? "After" : "Before";
      $("image"+suffix).src = data.frames[k][frame];
      const r = data[k].curve[tick], cmd = data[k].control[Math.max(0,Math.floor((tick-1)/25))];
      $("motion"+suffix).innerHTML = stat("Command", f(cmd[0])+" m/s") + stat("Velocity", f(r[0])+" m/s") + stat("Hand error", f(r[1]*1000,1)+" mm");
    });
    $("motionNote").textContent = tick === 0 ?
      "Both torsos start at 100 mm. The initial rate requests differ even before the first physics step. Playback runs at one-fifth speed." :
      tick === 25 ? "At 0.050 seconds the original torso reaches its highest simulated speed of 0.525 m/s. Its initial IK command was 1.414 m/s." :
      tick === 355 ? "At 0.710 seconds the corrected torso reaches 0.084 m/s. The neighbouring 20 Hz readings both round to 0.072 m/s." :
      tick === 1000 ? "The final hand errors are similar. The original reach first fell below 25 mm at 0.506 seconds and the corrected one at 0.856 seconds." :
      "The left plot measures torso velocity. The right plot shows the root mean square of the two distances to the hand targets. Lower is closer.";
  }
  function stop() {
    playing = false;
    cancelAnimationFrame(handle);
    $("play").textContent = prev === data.ticks.length-1 ? "Replay" : "Play";
  }
  function advance(now) {
    if (!playing) return;
    const target = Math.min(1000, Math.max(0, (now-start)/10));
    let next = prev;
    while (next + 1 < data.ticks.length && data.ticks[next+1] <= target) next++;
    display(next);
    if (next === data.ticks.length-1) stop();
    else handle = requestAnimationFrame(advance);
  }
  $("timeline").max = data.ticks.length-1;
  $("timeline").oninput = e => { display(Number(e.target.value)); stop(); };
  $("play").onclick = () => {
    if (playing) return stop();
    if (prev === data.ticks.length-1) display(0);
    playing = true;
    $("play").textContent = "Pause";
    start = performance.now()-10*data.ticks[prev];
    handle = requestAnimationFrame(advance);
  };
  $("jump").querySelectorAll("button").forEach(b => b.onclick = () => { display(data.ticks.indexOf(Number(b.dataset.tick))); stop(); });
  document.addEventListener("visibilitychange", () => { if (document.hidden) stop(); });
  display(0);

  // Compare all 16 hypotheses, including the control with no special cap.
  const labels = ["Lift", "Head 1", "Head 2", ...["Right","Left"].flatMap(s => Array.from({length:6}, (_,i)=>s+" "+(i+1)))];
  const probe = data.probe;
  const hypotheses = ["No extra cap", ...labels];
  const templates = hypotheses.map((_, i) => probe.ref.map((y,j) => i !== j+1 ? y :
    Math.max(probe.q[j]-probe.cap[j], Math.min(probe.q[j]+probe.cap[j], y))));
  function showScores(which) {
    const score = probe.scores[Number(which)], min = Math.min(...score);
    const hidden = score.filter(x => x < 1e-10).length;
    $("bars").innerHTML = score.map((v,j) =>
      '<div role="listitem" class="' + (v < 1e-10 ? "absent" : "") + '"><strong>' + labels[j] +
      '</strong><span>' + f(v*100,2) + '%</span><div class="track" aria-hidden="true"><i style="width:' +
      (v*200) + '%"></i></div></div>').join("");
    $("visibility").textContent = hidden ? hidden+" axes remain invisible. A limit on any of these axes can leave the reference output unchanged." :
      "All 15 joints are visible using one paired target. The weakest signal is head 1 at " + f(min*100,4) +
      "% of travel. Starting the head away from rest gives the controller a reason to move it.";
  }
  chooser("library", showScores);
  showScores(2);
  for (const [i,name] of hypotheses.entries()) $("source").add(new Option(name, String(i)));
  $("source").add(new Option("Constructed midpoint", "mid"));
  $("source").value = "4";
  function classify() {
    const mid = $("source").value === "mid";
    const obs = mid ? probe.ref.map((v,j) => (v + templates[2][j]) / 2) : probe.readings[Number($("source").value)];
    const err = Number($("noise").value)/100000;
    $("noiseRead").textContent = f(100*err) + "%";
    $("noise").setAttribute("aria-valuetext", f(100*err) + " percent of joint travel");
    const ranks = templates.map((t,i) => ({name: hypotheses[i], distance: Math.max(...t.map((v,j) => Math.abs(v - obs[j]) / probe.scale[j]))})).sort((a,b)=>a.distance-b.distance);
    const fit = ranks.filter(v => v.distance <= err + 1e-12);
    $("classify").textContent = !fit.length ? "No compatible explanation" :
      fit.length === 1 ? "One match · " + fit[0].name : fit.length+" possible explanations";
    $("classify").className = "big-result " + (fit.length === 1 ? "teal" : "rust");
    $("nearby").textContent = (fit.length > 1 ? fit.map(x => x.name).join(", ")+". " : "") +
      "The two nearest predictions differ from this reading by " + f(100*ranks[0].distance,5) + "% and " +
      f(100*ranks[1].distance,5) + "% of travel. " + (mid ?
        "The midpoint is equally far from no cap and a cap on head 1." :
        "Increase the error tolerance to see which alternatives become plausible.");
  }
  $("noise").oninput = classify;
  $("source").onchange = () => { $("noise").value = $("source").value === "mid" ? 573 : 0; classify(); };
  $("midpoint").onclick = () => { $("source").value = "mid"; $("noise").value = 573; classify(); };
  classify();

  initGroupLesson(data.gr1, $, f, chooser);
  initLogLesson(data.log, labels, $, f, chooser, graph);

  const goals = data.guard;
  goals.forEach(([kind,n],i) => $("goal").add(new Option(kind === "vertical" ?
    "Vertical reach · " + signed(n) + " mm" : "Bimanual pose " + n, i)));
  function evaluate() {
    const [, , fraction, a, b, guarded] = goals[Number($("goal").value)];
    const metrics = ["Right · mm", "Left · mm", "Right · °", "Left · °"];
    $("four").innerHTML = metrics.map((name,i) => {
      const cvt = x => f(x * (i < 2 ? 1000 : 180/Math.PI), 2);
      const cell = x => {
        const delta = x - a[i];
        const label = Math.abs(delta) <= 1e-10 || cvt(a[i]) === cvt(x) ? "" : delta < 0 ?
          '<strong class="teal" aria-label="lower error">↓ </strong>' : '<strong class="rust" aria-label="higher error">↑ </strong>';
        return "<td>" + label + cvt(x) + "</td>";
      };
      return '<tr><th scope="row">' + name + "</th><td>" + cvt(a[i]) + "</td>" + cell(b[i]) + cell(guarded[i]) + "</tr>";
    }).join("");
    const worsened = b.filter((x,i) => x > a[i] + 1e-10).length;
    let verdict = fraction === 1 ? "The full proposal passes all four checks." : fraction === 0 ?
      "Keep the corrected command. None of the six candidates passed all four checks." :
      "Use 1/"+Math.round(1/fraction)+" of the way from the corrected command to the bounded proposal.";
    $("outcome").textContent = verdict + (worsened ? " The full proposal increases " + worsened + " of the four errors." : "") +
      " Values are rounded here. The test uses the full recorded precision.";
  }
  $("goal").value = "60";
  $("goal").onchange = evaluate;
  $("decisions").querySelectorAll("button").forEach(b => b.onclick = () => {
    const mode = b.dataset.mode;
    const idx = mode === "200" ? 60 : goals.findIndex(r => mode === "half" ? r[2]>0 && r[2]<1 : r[2] === Number(mode));
    $("goal").value = String(idx);
    evaluate();
  });
  evaluate();

  const questions = [
    ["Why did the right arm receive the torso limit?",
      ["The gripper sat too high.", "The program reused the simulator joint ID in a shorter list.", "The arm had reached its physical stop."],
      1, "The scene begins with three base joints. The controller begins with the torso. Position 3 in the shorter list belongs to the right arm."],
    ["What does 1.414 m/s describe?",
      ["The original IK rate request.", "The highest simulated velocity.", "A speed measured on a physical robot."],
      0, "The original peak in the physics trace is 0.525 m/s. The rate request first becomes a position target."],
    ["Why can a turned head help identify a limiter?",
      ["It raises the hand targets.", "The head is a gripper joint.", "A posture controller tries to bring it back to rest."],
      2, "At rest the head has no correcting motion. Turning it makes a cap on a head joint visible even though that joint cannot move a gripper."],
    ["Does lower local cost guarantee both hands improve?",
      ["Yes, each joint is inside its limit.", "No. One position or orientation error can increase.", "Yes, if there are at least two hands."],
      1, "The cost combines linear and angular errors. Forward kinematics checks each hand independently. These checks concern one requested endpoint."]
  ];
  function resetQuiz() {
    const answers = Array(questions.length).fill(null);
    const score = () => {
      const answered = answers.filter(x => x !== null).length;
      $("score").textContent = answers.filter(Boolean).length + " correct · " + answered + " of " + questions.length + " answered";
    };
    $("quiz").replaceChildren();
    questions.forEach(([question, choices, correct, reasoning], i) => {
      const field = document.createElement("fieldset");
      const legend = document.createElement("legend");
      legend.textContent = i+1 + ". " + question;
      field.append(legend);
      const feedback = document.createElement("p");
      feedback.setAttribute("aria-live", "polite");
      choices.forEach((choice, j) => {
        const label = document.createElement("label"), input = document.createElement("input");
        input.type = "radio"; input.name = "q" + i; input.value = j;
        input.onchange = () => {
          const ok = j === correct;
          answers[i] = ok;
          feedback.className = ok ? "teal" : "rust";
          feedback.textContent = (ok ? "Correct. " : "Try again. ") + reasoning;
          score();
        };
        label.append(input,document.createTextNode(choice));
        field.append(label);
      });
      field.append(feedback);
      $("quiz").append(field);
    });
    score();
  }
  $("retry").onclick = () => { resetQuiz(); $("quiz").querySelector("input").focus(); };
  resetQuiz();
})();
