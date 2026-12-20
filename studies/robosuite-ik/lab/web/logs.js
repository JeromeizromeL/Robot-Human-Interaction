// Nominal radius and candidate test for an exactly-one-member group.
function nominalTrace(columns) {
  const sorted = columns.map(c => [...c].sort((a,b) => b-a));
  return Array.from({length: 200}, (_,b) => {
    const signals = sorted.map(c => c[2*b] || 0).sort((a,b) => a-b);
    return [b, 50 * signals[1]];
  });
}

function allowedSlots(columns, range, eps) {
  const [lo,hi] = {lift:[60,61], vertical:[0,71], reset:[0,199], turned:[199,398], combined:[0,398]}[range];
  return columns.map(row => Math.max(...row.slice(lo,hi)) <= eps);
}

function initLogLesson(log, labels, get, format, chooser, graph) {
  let side = "before", trace, marker;
  function count() {
    const b = Number(get("faultCount").value);
    get("faultRead").textContent = b + " / 398";
    marker(b);
    const radius = trace[b][1];
    const rank = 2*b+1;
    get("radiusResult").textContent = (radius > 0.4 ?
      "Guaranteed at this allowance. " : "No worst-case guarantee. ") +
      "The strict radius is " + format(radius,4) + "% of travel. " +
      (rank <= 398 ? "Each alternative must be ruled out on at least " + rank + " rows to guarantee identification." :
       "There are too few rows for a majority.");
  }
  function shortlist() {
    const bits = allowedSlots(log[side],get("logRange").value,0.004);
    const possible = labels.filter((_,j) => bits[j]);
    get("possibilities").replaceChildren(...bits.map((ok,j) => {
      const cell = document.createElement("span");
      cell.textContent = (ok ? "● " : "– ") + labels[j];
      cell.setAttribute("role","listitem");
      cell.setAttribute("aria-label",labels[j] + (ok ? " possible" : " excluded"));
      cell.className = ok ? "fits" : "";
      return cell;
    }));
    get("possibleResult").textContent = possible.length === 1 ?
      "One possible joint · " + possible[0] + ". The other 14 each have at least one reading outside the allowed interval." :
      possible.length + " possible joints. " + (bits[0] ? "The torso remains a candidate." :
        "The torso moves too far to have received this limit.") + " Both head joints are still possible because they stay at rest.";
  }
  function refresh(v) {
    side = v;
    trace = nominalTrace(log[side]);
    marker = graph("faultPlot",[trace,trace.map(([x])=>[x,0.4])],[0,50,100,150,199],[0,0.2,0.4,0.6],[-0.015,0.613],"");
    shortlist(); count();
  }
  chooser("logSide",refresh);
  get("logRange").onchange = shortlist;
  get("faultCount").oninput = count;
  get("faultExamples").querySelectorAll("button").forEach(b => b.onclick = () => {
    get("faultCount").value = b.dataset.b; count();
  });
  refresh("before");
}

if (typeof module === "object" && module.exports) module.exports = {nominalTrace, allowedSlots};
