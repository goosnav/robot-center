import type { Frame, Geom, Spec } from "./design-model";
import { html, num } from "./model";

export type Kind = "parallel" | "radial" | "vacuum";
export type Field =
  | "width"
  | "height"
  | "mass"
  | "maxClamp"
  | "friction"
  | "acceleration"
  | "factor"
  | "flange"
  | "boltCircle"
  | "opening"
  | "stroke"
  | "finger"
  | "thickness"
  | "pad"
  | "torque"
  | "pinion"
  | "efficiency"
  | "cup"
  | "vacuum"
  | "seal";
export type Tool = Record<Field, number> & {
  version: 1;
  kind: Kind;
  name: string;
  object: "box" | "cylinder";
  material: "pla" | "petg" | "aluminum";
  units: "in" | "mm";
};
export type Library = {
  presets: Record<Kind, Tool>;
  limits: Record<Field, [number, number]>;
  saved: { spec: Tool; id: string }[];
};
export type Report = {
  kg: number;
  cost: number;
  tcp: number;
  motors: number;
  hold: number;
  toolCenter: number;
  wristMoment: number;
  demand: number;
  ratio: number;
  violations: string[];
  warnings: string[];
  gap: number;
  entry: number;
  reserve: number;
  headroom: number;
  normal: number;
  perJaw: number;
  stress: number;
  strength: number;
  deflection: number;
  pressure: number;
  minTorque: number;
  land: number;
  minCup: number;
  fingerWidth: number;
  padWidth: number;
  bom: { assembly: string; name: string; qty: number; kg: number; cost: number; note: string }[];
};
export type Option = {
  spec: Tool;
  report: Report;
  label: string;
  passed?: number;
  runs?: { label: string; success: boolean; reason: string; jawWork?: number }[];
};
export type Preview = { spec: Tool; report: Report; geoms: Geom[]; frames: Frame[] };
export type Test = {
  geoms: Geom[];
  frames: (Frame & { pads: number; gripN: number; lift: number; slip: number })[];
  phases: { name: string; time: number }[];
  success: boolean;
  reason: string;
  lift: number;
  slip: number;
  error: number;
  contacts: number;
  gripN: number;
  cycleClamp: number;
  jawWork: number;
  acceleration: number;
};
export type Tab = "Part" | "Tool" | "Analysis" | "BOM";

export const drives = (e?: Tool | null) => Number(!!e && e.kind !== "vacuum");
export const tcp = (e: Tool) => (e.kind === "vacuum" ? 0.042 : 0.024 + e.finger - e.pad / 2);
export function attach(robot: Spec, e: Tool | null, parallel = robot.armType === "parallel") {
  const s = structuredClone(robot);
  if (s.motors) s.motors += (drives(e) - drives(s.effector)) * s.arms;
  if (parallel && s.task === "reach") {
    const offset = (tool?: Tool | null) => (tool ? tcp(tool) : 0.0225 * s.reach);
    s.distance += offset(e) - offset(s.effector);
  }
  s.effector = e;
  return s;
}
const labels: Record<Field, string> = {
  width: "Width",
  height: "Height",
  mass: "Mass",
  maxClamp: "Max clamp",
  friction: "Pad friction μ",
  acceleration: "Acceleration",
  factor: "Load factor",
  flange: "Flange diameter",
  boltCircle: "Bolt circle",
  opening: "Max opening",
  stroke: "Travel per jaw",
  finger: "Finger length",
  thickness: "Thickness",
  pad: "Pad length",
  torque: "Input torque",
  pinion: "Pinion radius",
  efficiency: "Efficiency",
  cup: "Cup diameter",
  vacuum: "Vacuum Δp",
  seal: "Effective seal",
};
export const family = { parallel: "Parallel jaws", radial: "Radial jaws", vacuum: "Vacuum cup" };
const units: Partial<Record<Field, [number, string]>> = {
  mass: [0.001, "g"],
  acceleration: [1, "m/s²"],
  factor: [1, "×"],
  maxClamp: [1, "N"],
  friction: [1, ""],
  efficiency: [0.01, "%"],
  seal: [0.01, "%"],
  torque: [1, "N·m"],
  vacuum: [1000, "kPa"],
};
export const scale = (e: Tool) => (e.units === "in" ? 0.0254 : 0.001);
export const measure = (e: Tool, x: number, precision = e.units === "in" ? 3 : 2) =>
  num(x / scale(e), precision) + " " + e.units;
export const unit = (e: Tool, k: Field) => units[k] ?? [scale(e), e.units];
export const title = (s: string) => `<h3 class="fw-heading">${s}</h3>`;
export const fact = (name: string, value: string) =>
  `<div class="e-fact"><span>${name}</span><span>${value}</span></div>`;
export const notes = (r: Report) =>
  r.violations.map((v) => `<p class="warning">${html(v)}</p>`).join("");
export function fields(e: Tool, lib: Library, tab: Tab) {
  const field = (k: Field) => {
    const [a, u] = unit(e, k);
    const [min, max] = lib.limits[k].map((x) => x / a);
    const val = +num(e[k] / a, 6);
    const label = k === "width" && e.object === "cylinder" ? "Diameter" : labels[k];
    return `<label class="e-edit"><span>${label}</span><input id="e-${k}" type="number" step="any" required data-param="${k}" aria-label="${label}" value="${val}" title="${+num(min, 5)} – ${+num(max, 5)} ${u}"><span>${u}</span></label>`;
  };
  const list = (...keys: Field[]) => keys.map(field).join("");
  const select = (name: "material" | "object", label: string, options: Record<string, string>) =>
    `<label class="e-edit"><span>${label}</span><select id="e-${name}" data-param="${name}">${Object.entries(
      options,
    )
      .map(([k, v]) => `<option value="${k}" ${k === e[name] ? "selected" : ""}>${v}</option>`)
      .join("")}</select></label>`;
  const cup = e.kind === "vacuum";
  if (tab === "Part")
    return (
      title("Part geometry") +
      `<div class="section">${select("object", "Shape", { box: "Square block", cylinder: "Cylinder" })}${list("width", "height", "mass")}</div>` +
      title("Vertical lift") +
      `<div class="section">${cup ? field("seal") : list("friction", "maxClamp")}${list("acceleration", "factor")}${cup ? "" : "<small>Max clamp limits the sum of pad forces. Set 0 for no limit.</small>"}</div>`
    );
  return (
    title(family[e.kind]) +
    `<div class="section">${cup ? list("cup", "vacuum") : list("opening", "stroke", "finger", "thickness", "pad")}</div>` +
    (cup
      ? ""
      : title("Shared drive") +
        `<div class="section">${list("torque", "pinion", "efficiency")}</div>`) +
    title("Wrist mount") +
    `<div class="section">${select("material", "Stock", { pla: "Printed PLA", petg: "Printed PETG", aluminum: "6061-T6" })}${list("flange", "boltCircle")}<small>4 × M3 at 90° intervals. Check the mating plate and access to the screws.</small></div>`
  );
}

function chart(t: Test) {
  const end = t.frames.at(-1)!.time;
  const at = (x: number) => ((x / end) * 300).toFixed(2);
  function series(key: "gripN" | "lift", ink: string) {
    const peak = Math.max(0.0001, ...t.frames.map((f) => f[key]));
    const points = t.frames
      .map((f) => at(f.time) + "," + num(63 - (57 * Math.max(0, f[key])) / peak, 2))
      .join(" ");
    return `<polyline fill="none" stroke="${ink}" stroke-width="1.7" points="${points}"/>`;
  }
  return `<small class="e-legend"><span>Clamp force</span><span>Lift</span> % of peak</small>
  <svg id="e-chart" viewBox="0 0 300 68" preserveAspectRatio="none" role="img" aria-label="Clamp force and lift versus time, normalized to each trace's peak">
  ${t.phases.map((p) => `<path stroke="#c3c9c7" d="M${at(p.time)},0V68"/>`).join("")}
  ${series("gripN", "#ad4f0f")}${series("lift", "#096553")}
  <path id="e-cursor" stroke="#192833" d="M0,0V68"/></svg>
  <div class="e-phases">${t.phases.map((p) => `<button data-seek="${p.time}">${html(p.name)}</button>`).join("")}</div>`;
}

export function readings(e: Tool, r: Report, tab: Tab, test?: Test) {
  const dim = (x: number) => measure(e, x),
    cup = e.kind === "vacuum";
  const f = (x: number) => num(x, 2) + " N";
  if (tab === "BOM")
    return (
      title("Estimated parts") +
      `<div class="section">${fact("Tool mass", num(r.kg * 1000, 2) + " g")}${fact("Estimated total", "$" + num(r.cost, 2))}<button id="e-csv">Download parts CSV</button></div>` +
      r.bom
        .map(
          (row) =>
            `<div class="section e-line">${fact(row.qty + " × " + html(row.name), "$" + num(row.cost, 2))}<small>${num(row.kg * 1000, 2)} g · ${html(row.note)}</small></div>`,
        )
        .join("")
    );
  const summary =
    title("Lift estimate") +
    `<div class="section">${fact("Axial hold", f(r.hold))}${fact("Required with factor", f(r.demand))}${fact("Hold / required", num(r.ratio, 2) + "×")}${notes(r) || '<span class="e-pass">Meets estimated limits</span>'}</div>`;
  const result = test
    ? title("MuJoCo · " + (test.success ? "Transfer passed" : "Transfer failed")) +
      `<div class="section"><p class="${test.success ? "e-pass" : "warning"}">${html(test.reason)}</p>${chart(test)}${fact("Peak lift", dim(test.lift))}${fact("Peak slip", measure(e, test.slip, 5))}${fact("Minimum loaded pads", String(test.contacts))}${fact("Peak clamp force", f(test.cycleClamp))}${fact("Placement error", measure(e, test.error, 5))}${fact("Peak acceleration", num(test.acceleration, 2) + " m/s²")}${fact("Positive jaw work", num(test.jawWork * 1000, 2) + " mJ")}<small>Commanded wrist path · free part · rigid fingers. Trial uses nominal mass. The load factor applies to estimates.</small></div>`
    : "";
  if (tab === "Part" || tab === "Tool")
    return (
      summary +
      title("Tool center") +
      `<div class="section">${fact("From flange", dim(r.tcp))}${cup ? fact("Sealing land", dim(r.land)) : fact("Entry per jaw", dim(r.entry)) + fact("Travel left", dim(r.reserve))}</div>`
    );
  return (
    result +
    summary +
    title("Centered lift") +
    `<div class="section"><p>F required = m (g + a) × factor</p><small>${e.mass} × (9.81 + ${e.acceleration}) × ${e.factor} = ${f(r.demand)}</small>${
      cup
        ? `<p>F hold = Δp × π D² / 4 × seal</p>${fact("Minimum cup Ø", dim(r.minCup))}${fact("Sealing land", dim(r.land))}`
        : `<p>ΣN = torque × efficiency / pinion radius</p>${fact("Normal per jaw", f(r.perJaw))}${fact("Hold = μ × ΣN", f(r.hold))}${fact("Minimum torque", num(r.minTorque, 4) + " N·m")}${fact("Mean pad pressure¹", num(r.pressure, 1) + " kPa")}<small>¹ Assumes the full pad area bears evenly. Curved surfaces reduce the contact patch.</small>`
    }</div>` +
    (cup
      ? ""
      : title("Finger bending") +
        `<div class="section">${fact("Stock width b", dim(r.fingerWidth))}${fact("Pad width", dim(r.padWidth))}<p>L = length − pad / 2<br>I = b t³ / 12</p>${fact("Stress · N L t / (2 I)", num(r.stress, 2) + " MPa")}${fact("Stock strength", r.strength + " MPa")}${fact("Flex · N L³ / (3 E I)", measure(e, r.deflection, 5))}${fact("Minimum gap", dim(r.gap))}${fact("Palm clearance", dim(r.headroom))}</div>`) +
    title("Horizontal wrist load") +
    `<div class="section">${fact("Tool mass center", dim(r.toolCenter))}${fact("Tool and part moment", num(r.wristMoment, 4) + " N·m")}<small>Static load from the flange with a centered part. Check wrist bearings and drive limits.</small></div>` +
    title("Model limits") +
    `<div class="section">${r.warnings.map((w) => `<p>${html(w)}</p>`).join("")}</div>`
  );
}
