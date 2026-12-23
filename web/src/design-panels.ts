import { caps, html, icon, num } from "./model";
import {
  components,
  dim,
  elapsed,
  lengthUnit,
  money,
  pct,
  readable,
  scale,
  type Budget,
  type Candidate,
  type Catalog,
  type Category,
  type Design,
  type Item,
  type Parameter,
  type Spec,
  type Study,
} from "./design-model";

export const limits: Record<Parameter, [number, number]> = {
  length: [0.04, 1.5],
  width: [0.035, 1.5],
  height: [0.012, 0.5],
  upper: [0.015, 0.6],
  lower: [0.015, 0.6],
  crank: [0.004, 0.25],
  reach: [0.05, 1.5],
  radius: [0.012, 0.4],
  frequency: [0.1, 4],
  amplitude: [0.05, 1.5],
  phase: [-3.142, 3.142],
  ratio: [0.25, 10],
  motors: [0, 22],
  legs: [0, 8],
  arms: [0, 2],
  payload: [0, 25],
  distance: [0.005, 20],
  duration: [0.5, 30],
  friction: [0.05, 2],
  slope: [-35, 35],
  obstacle: [0, 0.5],
  maxLength: [0, 10],
  maxWidth: [0, 10],
  maxHeight: [0, 10],
  maxMass: [0, 1000],
  maxCost: [0, 1000000],
  minRuntime: [0, 10000],
  minMargin: [0, 100],
  maxError: [0, 2],
  minSpeed: [0, 50],
  minClearance: [0, 2],
  cable: [0.1, 100],
};
const drive = {
  base: "wheels",
  arms: 2,
  motors: 0,
  armType: "serial",
  duration: 7,
  distance: 0.2,
  radius: 0.039,
  length: 0.19,
  width: 0.145,
  height: 0.06,
  reach: 0.19,
  payload: 0.08,
  frequency: 1.2,
  amplitude: 0.8,
  maxLength: 0,
  maxWidth: 0,
  maxHeight: 0,
} as const;
export const presets: Record<string, Partial<Spec>> = {
  "Two-motor walker": {},
  "Jumping biped": {
    task: "jump",
    motor: "25d",
    power: "3s",
    ratio: 0.6,
    amplitude: 1,
    distance: 0.03,
    duration: 1.5,
  },
  Quadruped: { legs: 4, motors: 4 },
  "Six-legged turn": { legs: 6, task: "turn", distance: 0.06 },
  "Eight-legged walker": { legs: 8, length: 0.26, maxLength: 0.5 },
  "Differential wheels": { base: "wheels", distance: 0.3 },
  "Tracked drive": { base: "tracks", distance: 0.25 },
  "Stationary arm": { ...drive, base: "fixed", arms: 1, task: "pick", distance: 0.12 },
  "Wheeled arm": { ...drive, task: "carry", arms: 1 },
  "Two-arm carry": { ...drive, task: "carry" },
  "Walking manipulator": {
    ...drive,
    base: "walker",
    arms: 2,
    motors: 8,
    length: 0.16,
    width: 0.12,
    height: 0.06,
    payload: 0.08,
    task: "carry",
    distance: 0.15,
    duration: 9,
    legs: 6,
    linkage: "crank",
    reach: 0.21,
    crank: 0.019,
    maxWidth: 0.36,
    maxHeight: 0.34,
  },
  "Open search": {
    base: "auto",
    motors: 2,
    legs: 0,
    linkage: "auto",
    material: "auto",
    power: "auto",
    sbc: "auto",
    motor: "auto",
  },
};
type Options = Record<string, string>;
export const options = (pairs: Options, current: unknown) =>
  Object.entries(pairs)
    .map(
      ([key, label]) =>
        `<option value="${html(key)}" ${key === String(current) ? "selected" : ""}>${html(label)}</option>`,
    )
    .join("");
const pick = (s: Spec, k: keyof Spec, label: string, choices: Options) =>
  `<label class="d-field"><span>${label}</span><select data-spec="${k}" id="d-${k}">${options(choices, s[k])}</select></label>`;
export function fact(label: string, value: unknown) {
  return `<div class="fact"><span>${html(label)}</span><strong>${html(value)}</strong></div>`;
}
function field(s: Spec, k: Parameter, label: string, unit = "", range?: 0 | 1) {
  const multiplier = scale(k, s);
  const fmt = (v: number) => Number((v / multiplier).toFixed(5));
  const digits = range === undefined ? s[k] : s.ranges[k][range];
  const suffix = k === "minSpeed" ? s.units + "/s" : multiplier === lengthUnit(s) ? s.units : unit;
  const [lo, hi] = limits[k];
  const count = ["legs", "arms", "motors"].includes(k);
  const labelId = range === undefined ? k : k + "-" + range;
  const title = range === undefined ? label : label + (range === 0 ? " minimum" : " maximum");
  const input = `<span class="d-number"><input type="number" aria-label="${title}${suffix ? " (" + suffix + ")" : ""}" data-spec="${k}" ${range === undefined ? "" : `data-bound="${range}"`} required min="${Math.floor((lo / multiplier) * 1e5) / 1e5}" max="${Math.ceil((hi / multiplier) * 1e5) / 1e5}" id="d-${labelId}" step="${count ? (k === "legs" ? 2 : 1) : "any"}" value="${fmt(digits)}">${suffix ? `<span>${suffix}</span>` : ""}</span>`;
  return range === undefined ? `<label class="d-field"><span>${label}</span>${input}</label>` : input;
}
function parameter(s: Spec, k: Parameter, label: string, unit = "") {
  const count = ["arms", "legs", "motors"].includes(k);
  const mode = s.ranges[k] ? "range" : s.locks.includes(k) || count ? "fixed" : "search";
  const pair =
    mode === "range"
      ? `<div class="d-range"><span>Limits</span>${field(s, k, label, unit, 0)}<span>–</span>${field(s, k, label, unit, 1)}</div>`
      : "";
  const modes: Options = count
    ? { fixed: "Exact", range: "Range" }
    : { search: "Vary", fixed: "Fixed", range: "Range" };
  const control = count
    ? pick(
        s,
        k,
        label,
        Object.fromEntries(
          Array.from({ length: limits[k][1] + 1 }, (_, i) => i)
            .filter((i) => k !== "legs" || i % 2 === 0)
            .map((i) => [i, !i && k !== "arms" ? "Auto" : String(i)]),
        ),
      )
    : field(s, k, label, unit);
  return `<div class="d-param">${control}<select data-mode="${k}" aria-label="${label} search mode">${options(modes, mode)}</select></div>${pair}`;
}

export function requirements(s: Spec, catalog: Catalog) {
  const legs = s.base === "walker" || s.base === "auto";
  const mission = {
    travel: "Travel",
    turn: "Drive through a turn",
    jump: "Jump",
    reach: "Reach",
    pick: "Pick and place",
    carry: "Carry through a turn",
  };
  const target =
    ({ jump: "Rise", reach: "Tool radius", carry: "Carry distance" } as Options)[s.task] ??
    "Distance";
  return `<div class="section">
   <label class="d-field">Preset<select id="d-preset">${options({ "": "Choose a starting point…", ...Object.fromEntries(Object.keys(presets).map((v) => [v, v])) }, "")}</select></label>
   ${pick(s, "task", "Task", mission)}
   ${pick(s, "base", "Base", { auto: "Auto", walker: "Walking", wheels: "Differential wheels", tracks: "Tracks", fixed: "Stationary" })}
   ${parameter(s, "motors", "Total motors")}
   ${legs ? parameter(s, "legs", "Legs") : ""}
   ${parameter(s, "arms", "Arms")}
   ${legs ? pick(s, "linkage", "Linkage", { auto: "Auto", parallel: "Parallel", crank: "Crank", fourbar: "Four-bar", serial: "Serial · telescopic", klann: "Klann-inspired", jansen: "Jansen-inspired", novel: "Synthesized" }) : ""}
   ${s.arms || s.ranges.arms ? pick(s, "armType", "Arm type", { auto: "Auto", serial: "Serial", scara: "SCARA", parallel: "Parallel" }) : ""}
   ${s.base === "tracks" ? `<label class="actions"><input type="checkbox" data-spec="belt" ${s.belt ? "checked" : ""}>Articulated belts</label>` : ""}
   </div>
   <h3 class="fw-heading">Task limits</h3><div class="section d-grid">
   ${s.task === "pick" ? "" : field(s, "distance", target)}${field(s, "duration", "Time", "s")}${field(s, "payload", "Payload", "kg")}${field(s, "minRuntime", "Runtime", "min")}
   ${["travel", "turn", "carry"].includes(s.task) ? field(s, "minSpeed", "Min speed") : ""}${["pick", "reach", "carry"].includes(s.task) ? field(s, "maxError", "Max error") : ""}
   ${s.base !== "fixed" ? field(s, "minClearance", "Clearance") : ""}${field(s, "minMargin", "Min margin", "×")}
   </div>
   <h3 class="fw-heading">Maximum size · ${s.units}</h3><div class="section">
   <div class="d-triple">${field(s, "maxLength", "Length")}${field(s, "maxWidth", "Width")}${field(s, "maxHeight", "Height")}</div>
   <div class="d-grid">${field(s, "maxMass", "Mass", "kg")}${field(s, "maxCost", "Cost", "$")}</div>
   <p class="muted">Zero removes a limit.</p>
   </div>
   <h3 class="fw-heading">Components</h3><div class="section">${Object.entries(components)
     .map(([key, label]) => {
       const k = key as Category;
       return `<div class="d-component">${pick(s, k, label, { auto: "Auto", ...Object.fromEntries(Object.entries(catalog[k]).map(([id, item]) => [id, item.name + (s[k] === id && s.overrides[k] ? " *" : "")])) })}<button data-component="${k}" aria-label="Edit ${label}" title="Inspect or edit ${label.toLowerCase()}" ${s[k] === "auto" ? "disabled" : ""}>${icon("settings")}</button></div>`;
     })
     .join("")}
   ${s.power === "plug" ? field(s, "cable", "Cable length") : ""}</div>
   <h3 class="fw-heading">Environment</h3><div class="section">
   ${s.world ? `<p>Copied environment · ${s.world.obstacles.length} obstacles · friction ${num(s.world.friction, 2)}</p>` : field(s, "friction", "Friction")}
   ${field(s, "slope", "Slope", "°")}${field(s, "obstacle", "Threshold")}
   <div class="actions"><button id="d-world">Copy active environment</button>${s.world ? '<button id="d-clear-world">Remove</button>' : ""}</div>
   </div>`;
}
export function dimensions(s: Spec) {
  const walker = s.base === "walker" || s.base === "auto";
  const wheeled = ["auto", "wheels", "tracks"].includes(s.base);
  return `<div class="section"><p>Drag a dimension handle or enter a value. Set Fixed to keep it during search.</p>
  ${parameter(s, "length", "Length")}${parameter(s, "width", "Width")}${parameter(s, "height", "Height")}
  </div>
  ${
    walker || wheeled || s.arms
      ? `<h3 class="fw-heading">Mechanism</h3><div class="section">
   ${walker ? parameter(s, "upper", "Upper link") + parameter(s, "lower", "Lower link") + parameter(s, "crank", "Crank") : ""}
   ${wheeled ? parameter(s, "radius", "Wheel radius") : ""}${s.arms ? parameter(s, "reach", "Reach") : ""}
   ${s.linkage === "novel" && walker ? `<details><summary>Linkage genes</summary><div class="d-genes">${s.genes.map((v, i) => `<input type="number" min="0" max="7" step="1" data-gene="${i}" value="${v}" aria-label="Gene ${i + 1}">`).join("")}</div></details>` : ""}
  </div>`
      : ""
  }
  <h3 class="fw-heading">Controller</h3><div class="section">
   ${parameter(s, "ratio", "Reduction", "×")}${parameter(s, "frequency", "Frequency", "Hz")}${parameter(s, "amplitude", "Amplitude")}${walker ? parameter(s, "phase", "Phase", "°") : ""}
   ${s.policy.length ? '<button id="d-clear-policy">Clear learned policy</button>' : ""}
  </div><div id="d-joints"></div>`;
}
export function jointInfo(m: Design) {
  const names = new Set<string>();
  for (const g of m.geoms) {
    const id = g.name.match(/^(leg\d+_|arm\d+_|left_|right_)/)?.[0];
    if (id) names.add(id);
  }
  return `<h3 class="fw-heading">Inspect · ${m.joints.length} joints</h3><div class="section">
 ${names.size ? `<label class="d-field">Show<select id="d-isolate">${options({ "": "Assembly", ...Object.fromEntries([...names].map((id) => [id, readable(id)])) }, "")}</select></label>` : ""}
 <div class="d-scroll">${m.joints.map((j, i) => `<button class="item" data-joint="${i}"><span class="${j.powered ? "driven" : "passive"}">${html(readable(j.name))}</span><span id="d-angle-${i}">${j.powered ? "Powered" : "Passive"}</span></button>`).join("")}</div>
 <p id="d-focus"></p></div>`;
}
const catalogLabels: Record<string, [string, string]> = {
  volume: ["Volume", ""],
  length: ["Length", ""],
  width: ["Width", ""],
  height: ["Height", ""],
  density: ["Density", "kg/m³"],
  wall: ["Wall", ""],
  fill: ["Solid fraction", ""],
  strength: ["Strength", "MPa"],
  modulus: ["Modulus", "MPa"],
  price: ["Estimated price", "$"],
  V: ["Voltage", "V"],
  amps: ["Current", "A"],
  Wh: ["Capacity", "Wh"],
  watts: ["Power", "W"],
  rpm: ["Free speed", "rpm"],
  torque: ["Stall torque", "N·m"],
  continuous: ["Continuous torque", "N·m"],
  kg: ["Mass", "kg"],
  stallA: ["Stall current", "A"],
  idleA: ["Idle current", "A"],
  driverKg: ["Driver + harness", "kg"],
  channelKg: ["Per motor channel", "kg"],
  pivotKg: ["Per pivot allowance", "kg"],
  armKg: ["Per arm hardware", "kg"],
  driverW: ["Driver power", "W"],
  gearEfficiency: ["Gear efficiency", "0–1"],
  driverPrice: ["Driver cost", "$"],
  channelPrice: ["Per channel", "$"],
  pivotPrice: ["Per joint", "$"],
};
export function catalogScale(k: string, s: Spec) {
  return ["wall", "length", "width", "height"].includes(k)
    ? lengthUnit(s)
    : k === "volume"
      ? lengthUnit(s) ** 3
      : 1;
}
export function componentDetails(s: Spec, k: Category, item: Item) {
  const src = item.source.startsWith("https://")
    ? `<a href="${html(item.source)}" target="_blank" rel="noreferrer">Supplier reference ↗</a> · Includes estimates`
    : "Engineering estimate";
  return `<p>${src} · Values apply to this concept. ${k === "material" ? "Price per kilogram." : ""}</p><form id="d-catalog">
 ${Object.entries(item)
   .filter(([, v]) => typeof v === "number")
   .map(([key, v]) => {
     const val = s.overrides[k]?.[key] ?? (v as number);
     const [label, suffix] = catalogLabels[key] ?? [readable(key), ""];
     const mult = catalogScale(key, s);
     return `<label class="d-field">${html(label)}<span class="d-number"><input type="number" data-override="${html(key)}" required step="any" min="${["price", "Wh", "idleA"].includes(key) ? 0 : "0.000000001"}" ${key === "fill" ? 'max="1"' : ""} value="${+(val / mult).toPrecision(7)}"><span>${suffix || (mult !== 1 ? s.units + (key === "volume" ? "³" : "") : "")}</span></span></label>`;
   })
   .join("")}
 <div class="actions"><button type="button" id="d-revert">Reset component</button><span class="spacer"></span><button class="primary">Apply</button></div></form>`;
}
function range(m: Design, key: string, label: string, suffix: string, digits: number) {
  const bounds = m.report.ranges[key];
  const v = m.report[key as "mass"];
  return fact(
    label,
    num(v, digits) +
      " " +
      suffix +
      (bounds ? `  (${num(bounds[0], digits)}–${num(bounds[1], digits)})` : ""),
  );
}
export function warnings(m: Design) {
  const r = m.report;
  return [
    ...r.violations.map((v) => `<p class="warning">Limit · ${html(v)}</p>`),
    ...r.warnings.map((v) => `<p class="muted">${html(v)}</p>`),
  ].join("");
}
function layout(m: Design) {
  const pack = m.report.layout,
    s = m.spec;
  if (!pack?.fits) return "";
  const xyz = (point: number[]) => point.map((v) => dim(v, s)).join(" × ") + " " + s.units;
  return `<details><summary>Electronics fit</summary>
    <button id="d-inside">View inside chassis</button>
    ${pack.boxes.map((b) => fact(b.name === "sbc" ? "Computer" : "Power", xyz(b.size))).join("")}
    ${fact("Minimum chassis", xyz(pack.required))}
    ${fact("Gap / wall clearance", dim(pack.gap, s) + " / " + dim(pack.clearance, s) + " " + s.units)}
    ${pack.alternatives.length ? "<p class=muted>Other package arrangements</p>" : ""}
    ${pack.alternatives.map((a) => fact(readable(a.split) + " split", xyz(a.required))).join("")}
  </details>`;
}
export function summary(m: Design) {
  const r = m.report,
    s = m.spec;
  return `<h3 class="fw-heading">Engineering estimates</h3><div class="section">
 ${fact("Envelope", r.dimensions.map((v) => dim(v, s)).join(" × ") + " " + s.units)}
 ${fact("Motor count", r.motors)}
 ${range(m, "mass", "Mass", "kg", 2)}
 ${range(m, "cost", "Components", "USD", 2)}
 ${range(m, "watts", "Input", "W", 1)}
 ${r.runtime === null ? fact("Runtime", "Tethered") : range(m, "runtime", "Runtime", "min", 0)}
 <details><summary>Structure &amp; drive</summary>
 ${fact("Section", dim(r.section, s) + " " + s.units)}
 ${range(m, "stress", "Stress", "MPa", 2)}${fact("Deflection", dim(r.deflection, s) + " " + s.units)}${fact("Motor temperature rise", num(r.temperatureRise, 1) + " °C")}${fact("Margin", num(r.margin, 2) + "×")}
 ${fact("Buckling load", num(r.buckling, 1) + " N")}${fact("Peak torque", num(r.peakTorque, 2) + " N·m")}
 ${fact("Peak current", num(r.peakA, 2) + " A")}${fact("Mass center XYZ", r.com.map((v) => dim(v, s)).join(" / ") + " " + s.units)}
 </details>${layout(m)}${warnings(m)}</div>`;
}
export function exportPanel(m?: Design) {
  if (!m) return '<div class="section"><p>Resolve the requirements to export this concept.</p></div>';
  return `<div class="section">
 <button id="d-bundle" class="primary">${icon("download")} Download package (.zip)</button>
 <button id="d-json">Save editable concept (.json)</button>
 <p>Rough STEP assembly, SVG drawing, URDF with constraints, MuJoCo scene and controller, replay, parts, dimensions, pivots, worked kinematics and engineering report.</p>
 <p class="muted">Concept geometry. Verify fits and loads before fabrication.</p></div>
 <h3 class="fw-heading">Estimated parts · ${money(m.report.cost)}</h3><div class="section">
 <table class="d-bom"><thead><tr><th>Part</th><th>Qty</th><th>kg</th><th>USD</th></tr></thead><tbody>${m.report.bom.map((row, i) => `${m.report.bom[i - 1]?.assembly === row.assembly ? "" : `<tr><th colspan="4">${html(row.assembly)}</th></tr>`}<tr><td>${html(row.name)}</td><td>${row.qty}</td><td>${num(row.kg, 3)}</td><td>${num(row.cost, 2)}</td></tr>`).join("")}</tbody></table>
 </div>`;
}
export function explore(b: Budget, s: Spec) {
  return `<div class="section">
 <label class="d-field">Budget<select id="d-budget">${options({ 300: "Explore · 5 min", 3600: "Optimize · 1 hour", 28800: "Deep search · 8 hours", custom: "Custom…" }, [300, 3600, 28800].includes(b.seconds) ? b.seconds : "custom")}</select></label>
 <label class="d-field" id="d-seconds-row" ${[300, 3600, 28800].includes(b.seconds) ? "hidden" : ""}>Time · seconds<input id="d-seconds" type="number" min="1" max="86400" value="${b.seconds}"></label>
 <label class="d-field">Mechanisms<select id="d-discovery">${options({ both: "Known and new", families: "Known families", novel: "New graphs only" }, b.discovery)}</select></label>
 ${(s.base === "auto" || s.base === "walker") && s.linkage !== "auto" ? `<p class="muted">Walking linkage fixed to ${html(s.linkage)} unless searching new graphs only. <button id="d-vary">Vary linkage</button></p>` : ""}
 <div class="d-grid"><label class="d-field">Seed<input type="number" id="d-seed" min="0" max="2147483647" value="${b.seed}"></label><label class="d-field">Local workers<input type="number" id="d-workers" min="1" max="8" value="${b.workers}"></label></div>
 <label class="actions"><input id="d-learn" type="checkbox" ${b.learning ? "checked" : ""}>Reinforcement learning</label>
 <label class="actions"><input id="d-watch" type="checkbox">Watch leading design</label>
 <button id="d-start" class="primary">${icon("train")} Start local search</button>
 </div><h3 class="fw-heading">Studies</h3><div class="section"><select id="d-studies" aria-label="Design study"></select><div id="d-progress"></div></div><div id="d-candidates"></div>`;
}
export function changedEngine(s: Study) {
  return s.compatible === false
    ? '<p class="warning">This study used another simulation version. Replays use the current model. Start a new search to validate these results.</p>'
    : "";
}
export function progress(s: Study) {
  const running = s.status === "running";
  const actions =
    s.compatible === false
      ? []
      : running
        ? ["pause", "cancel"]
        : s.status === "paused"
          ? ["resume", "cancel"]
          : s.status === "complete"
            ? ["extend"]
            : s.status === "failed"
              ? ["resume"]
              : [];
  const points = s.history.map(
    (v, i) => `${+(((i + 1) * 290) / s.history.length).toFixed(2)},${+(50 - v * 48).toFixed(2)}`,
  );
  return `${changedEngine(s)}${fact(caps(s.status), elapsed(s.elapsed) + " / " + elapsed(s.seconds))}<progress max="${s.seconds}" value="${Math.min(s.seconds, s.elapsed)}"></progress>
 ${fact("Generation", s.generation)}${fact("Tested", s.tested)}
 ${s.message ? `<p class="${s.status === "failed" ? "warning" : "muted"}">${html(s.message)}</p>` : ""}
 ${s.history.length ? `<svg viewBox="0 0 294 54" width="100%" role="img" aria-label="Best completion fraction by generation"><path d="M0 2 H292 M0 26 H292 M0 50 H292" stroke="#c6c9c6"/><polyline points="${points.join(" ")}" fill="none" stroke="#126353" stroke-width="2"/><circle cx="290" cy="${50 - s.history.at(-1)! * 48}" r="3" fill="#126353"/></svg>${fact("Best completion", pct(s.history.at(-1)!))}` : ""}
 <div class="actions">${actions.map((a) => `<button data-study-action="${a}">${a === "extend" ? "Add selected budget" : caps(a)}</button>`).join("")}</div>`;
}
export function candidateLabel(c: Candidate, i: number) {
  return `#${i + 1} · ${c.spec.base === "walker" ? c.spec.legs + " legs / " + c.spec.linkage : c.spec.base} · ${pct(c.success)}`;
}
export function candidates(s?: Study) {
  if (!s?.candidates.length) return "";
  return `<h3 class="fw-heading">Alternatives</h3><div class="section">
 <button id="d-compare">Compare finalists</button>
 ${s.compatible !== false && s.status === "complete" && s.candidates[0].success > 0 && !s.candidates[0].violations.length ? "<p>Recommended · #1</p>" : ""}
 ${s.candidates.map((c, i) => `<button class="item" data-candidate="${html(c.id)}"><span>${html(candidateLabel(c, i))}</span><span>${num(c.mass, 2)} kg</span></button>`).join("")}
 </div>`;
}
function evidence(c: Candidate, s: Spec) {
  if (!c.outcomes?.length && !c.lineage?.length) return "";
  return `<details><summary>Trials and lineage</summary>
  ${c.lineage?.length ? `<p>${html(c.lineage.join(" → "))}</p>` : ""}
  ${(c.outcomes ?? [])
    .map(
      (o) => `<div class="d-outcome">
  ${fact("Seed " + o.seed, o.success ? "Success" : o.reason)}
  ${fact("Forward / energy", dim(o.distance, s) + " " + s.units + " / " + num(o.wh, 4) + " Wh")}
  ${fact("Heading / tilt", num((o.heading * 180) / Math.PI, 1) + "° / " + num((o.tilt * 180) / Math.PI, 1) + "°")}</div>`,
    )
    .join("")}
  </details>`;
}
export function comparison(pair: Candidate[], s: Spec, validation: boolean) {
  const cell = (label: string, get: (c: Candidate) => string) =>
    `<tr><td>${label}</td>${pair.map((c) => `<td>${html(get(c))}</td>`).join("")}</tr>`;
  return `<table class="d-bom"><thead><tr><th>${validation ? "Held-out trials" : "Screening"}</th><th>A</th>${pair[1] ? "<th>B</th>" : ""}</tr></thead><tbody>
 ${cell("Success", (c) => (c.trials ? Math.round(c.success * c.trials) + "/" + c.trials : "Rejected"))}
 ${cell("Lower bound", (c) => pct(c.score))}
 ${cell("Wh / task", (c) => num(c.wh, 4))}
 ${cell("Mass · kg", (c) => num(c.mass, 3))}
 ${cell("Cost", (c) => money(c.cost))}
 ${cell("Motors", (c) => String(c.spec.motors))}
 ${cell("Material", (c) => readable(c.spec.material))}
 ${cell("Chassis · " + s.units, (c) => [c.spec.length, c.spec.width, c.spec.height].map((v) => dim(v, s)).join(" × "))}
 ${pair.some((c) => c.spec.base === "walker") ? cell("Links · " + s.units, (c) => (c.spec.base === "walker" ? [c.spec.upper, c.spec.lower, c.spec.crank].map((v) => dim(v, s)).join(" / ") : "—")) : ""}
 ${cell("Design ID", (c) => c.id)}
 ${cell("Topology", (c) => c.topology.slice(0, 9))}
 ${cell("Parent", (c) => c.parent || "Seed")}
 </tbody></table>
 ${pair
   .map(
     (c, i) =>
       `<div class="section"><p><strong>${i ? "B" : "A"}</strong> · ${html(c.reason)}</p>${evidence(c, s)}${c.violations
         .filter((v) => v !== c.reason)
         .map((v) => `<p class="warning">${html(v)}</p>`)
         .join(
           "",
         )}<button data-use="${html(c.id)}">Edit ${i ? "B" : "A"} as a new concept</button></div>`,
   )
   .join("")}`;
}
