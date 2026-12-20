// Restore the four full response vectors without using the placement label.
function readingsGR1(gr, side, index, mode, percent) {
  const readings = gr.references.map(row => row.slice());
  const changes = gr[side][index];
  const n = gr.names.length;
  for (let k = 0; k < changes.length; k += 2) {
    const i = Math.floor(changes[k] / n), j = changes[k] % n;
    readings[i][j] = gr.values[changes[k+1]];
  }
  return readings.map((row,i) => {
    if ((mode >= 1 && i === 0) || (mode === 3 && i === 3)) return null;
    if (mode >= 2 && i === 1) return gr.references[i].slice();
    return row.map((v,j) => v + (j % 2 === 0 ? 1 : -1) * percent / 100 * gr.radius * gr.scale[j]);
  });
}

// The lesson uses a design that separates every coordinate on every row.
// Only the observation intervals and the budget enter the decisions.
function decodeGR1({positions, references, scale, step}, readings, tolerance, budget) {
  return positions.map((q,j) => {
    const eps = tolerance * scale[j];
    const low = q - step - eps, high = q + step + eps;
    const rows = readings.map((row,i) => {
      const ref = references[i][j];
      if (row === null) return {ref, value: null, fits: "Missing"};
      const value = row[j];
      const member = value >= low && value <= high;
      const free = Math.abs(value - ref) <= eps;
      return {ref, value, member, free, fits: member ? (free ? "Both" : "Limited") : (free ? "Free" : "Neither")};
    });
    const againstFree = rows.filter(r => r.free === false).length;
    const againstMember = rows.filter(r => r.member === false).length;
    const answer = againstFree > budget ? (againstMember > budget ? "Inconsistent" : "Limited") :
                   (againstMember > budget ? "Free" : "Undecided");
    return {j, rows, low, high, eps, againstFree, againstMember, answer};
  });
}

function initGroupLesson(gr, get, format, chooser) {
  get("gr1Image").src = gr.photo;
  const axis = get("inspectAxis"), tolerance = 0.995 * gr.radius;
  const names = gr.names.map(n => n.replace(/^R /,"Right ").replace(/^L /,"Left "));
  names.forEach((name,j) => axis.add(new Option(name, String(j))));
  let side = "before", decoded = [], budget = 1;

  function showEvidence() {
    const chosen = decoded[Number(axis.value)];
    get("bands").textContent = "Limited readings must lie between " + format(chosen.low,4) +
      " and " + format(chosen.high,4) + " rad. Free readings must lie within " + format(chosen.eps,5) +
      " rad of the reference. Both bands already include the allowed error.";
    get("probeRows").innerHTML = chosen.rows.map((row,i) => {
      const hue = row.fits === "Limited" ? "teal" : row.fits === "Missing" ? "lighter" : "";
      const number = row.value === null ? "—" : format(row.value,4);
      return '<tr><th scope="row">' + (i + 1) + '</th><td>' + format(row.ref,4) + '</td><td>' +
        number + '</td><td class="' + hue + '">' + row.fits + '</td></tr>';
    }).join("");
    const conflict = (n,what) => n + (n === 1 ? " reading contradicts " : " readings contradict ") + what;
    get("evidence").textContent = names[chosen.j] + " · " + chosen.answer + ". " +
      conflict(chosen.againstFree, "free movement") + " and " +
      conflict(chosen.againstMember, "membership in the limited group") + ". " +
      (budget ? "Allow one wrong row." : "All retained rows must agree.");
  }

  function update(resetAxis) {
    const index = Number(get("groupCase").value)-1;
    const level = Number(get("perturb").value);
    const mode = Number(get("damage").value);
    budget = mode >= 2 ? 1 : 0;
    const responses = readingsGR1(gr, side, index, mode, level);
    decoded = decodeGR1(gr, responses, tolerance, budget);
    const marked = decoded.filter(v => v.answer === "Limited" || v.answer === "Undecided");
    const ambiguous = marked.some(v => v.answer === "Undecided");
    const normal = index === 0;
    const caseText = (index+1).toLocaleString("en-US") + " / 4,960";
    get("caseNumber").textContent = caseText;
    get("groupCase").setAttribute("aria-valuetext",caseText);
    get("actualOrder").textContent = "Slots 0, 1 and 2 contain " +
      gr.cases[index].map(j => names[j].toLowerCase()).join(", ") + ".";
    get("dose").textContent = format(level*gr.radius,3) + "% of travel";
    get("perturb").setAttribute("aria-valuetext", level + "% of the strict radius");
    get("damageNote").textContent = [
      "All four measured responses are present.",
      "Response 1 is missing. The other three remain.",
      "Response 1 is missing. Response 2 is replaced by the free reference.",
      "Responses 1 and 4 are missing. Response 2 is replaced by the free reference."
    ][mode] + " The slider adds a small error to each unaltered response.";
    get("groupResult").textContent = ambiguous ? "Three joints are undecided" : "Identified limited group";
    get("members").className = ambiguous ? "uncertain" : "";
    get("members").replaceChildren(...marked.map(v => {
      const item = document.createElement("li");
      item.textContent = names[v.j];
      return item;
    }));
    get("membership").textContent = ambiguous ?
      "One of two retained rows may be wrong. For each listed joint, one row supports a limit and the other supports free movement. The decoder leaves both possibilities open." :
      (side === "after" ? "The corrected solver limits all three waist joints in every placement." :
       normal ? "In the usual order the three waist joints occupy the first three slots. The original lookup happens to work." :
       "The original solver limits the joints in the first three slots. At least one waist joint loses its extra limit.") +
       (mode === 2 ? " The two remaining reliable answers agree." : "");
    if (resetAxis) axis.value = String(marked[0].j);
    showEvidence();
  }
  chooser("gr1Mode",next => { side = next; update(true); });
  get("chooseCase").querySelectorAll("button").forEach(b => b.onclick = () => {
    get("groupCase").value = b.dataset.case;
    update(true);
  });
  get("groupCase").oninput = () => update(true);
  get("damage").onchange = () => update(false);
  get("perturb").oninput = () => update(false);
  axis.onchange = showEvidence;
  update(true);
}

// Let the offline verifier use the exact same decoder without a browser.
if (typeof module === "object" && module.exports) {
  module.exports = {readingsGR1, decodeGR1};
}
