import "./design-joints.css";
import { degrees, dim, lengthUnit, type Spec } from "./design-model";
import { options } from "./design-panels";
import { clamp, html } from "./model";

type Choices = Record<string, string>;
type Arm = Spec["armGenome"];
const axes = { X: "Pitch X", Y: "Roll Y", Z: "Yaw Z", P: "Slide Y" };
const joints = {
  solid: "Solid",
  hinge: "Pitch Y",
  roll: "Roll X",
  twist: "Twist Z",
  slide: "Slide Z",
};
const round = (x: number) => +x.toFixed(5);

function attrs(key: string, label: string) {
  const part = key.split(".");
  const title = part[0] === "arm" && part.length === 3 ? `Joint ${+part[1] + 1} ${label}` : label;
  return `data-joint-gene="${key}" aria-label="${html(title)}"`;
}

function pick(key: string, label: string, current: string | number, choices: Choices) {
  return `<label class="d-field"><span>${label}</span><select ${attrs(key, label)}>${options(choices, current)}</select></label>`;
}

function field(
  key: string,
  label: string,
  value: number,
  lo: number,
  hi: number,
  unit = "",
  scale = 1,
) {
  return `<label class="d-field"><span>${label}</span>
    <span class="d-number"><input type="number" required step="any" ${attrs(key, label)}
      min="${round(lo / scale)}" max="${round(hi / scale)}" value="${round(value / scale)}"
      data-scale="${scale}" data-low="${lo}" data-high="${hi}">${unit ? `<span>${unit}</span>` : ""}</span></label>`;
}

function legs(s: Spec) {
  const g = s.legGenome;
  const tool = s.effector && s.effector.kind !== "vacuum" ? 1 : 0;
  const budget = s.motors - s.arms * (s.armMotors + tool);
  const drives = s.legMotors || Math.max(1, Math.floor(budget / s.legs));
  const active = drives > 1;
  const cable = g.route !== "direct";
  const route: Choices = active
    ? { direct: "Knee servo", cable: "Paired cable", differential: "Hip differential" }
    : { direct: "Spring only", cable: "Hip tendon" };
  const torsion =
    !active ||
    g.foot === "fork" ||
    (drives < 3 && g.hipAxis === "roll") ||
    [g.upperJoint, g.lowerJoint].some((k) => !["solid", "slide"].includes(String(k)));
  const axial = g.upperJoint === "slide" || g.lowerJoint === "slide";
  const span = (side: "upper" | "lower") => {
    const key = side + "Joint",
      split = side + "Split";
    const name = side === "upper" ? "Upper" : "Lower";
    const frac = +g[split];
    const size = (v: number) => dim(v * s[side], s);
    return `<div>${pick("leg." + key, name + " link", g[key], joints)}
      ${
        g[key] === "solid"
          ? ""
          : `<div class="d-joint-split">${field("leg." + split, name + " split", frac, 0.3, 0.7, "%", 0.01)}
      <small class="muted">${size(frac)} + ${size(1 - frac)} ${s.units}</small></div>`
      }</div>`;
  };
  return `<h3 class="fw-heading">Leg joints · ${budget} motors across ${s.legs} legs</h3>
    <div class="section d-joint-editor">
      <div class="d-grid">${pick("leg.bend", "Knee bend", g.bend, { out: "Outward", in: "Inward", front: "Forward", back: "Backward" })}
      ${field("leg.bendAngle", "Bend angle", +g.bendAngle, 0.82, 1.5, "°", degrees)}
      ${span("upper")}${span("lower")}
      ${drives === 3 ? `<div>Hip roll<br><span class="muted">Motor driven</span></div>` : pick("leg.hipAxis", "Hip roll", g.hipAxis, { fixed: "Fixed", roll: "Spring" })}
      ${pick("leg.foot", "Foot", g.foot, { pad: "Pad", fork: "Toe + heel" })}</div>
      ${pick("leg.route", "Knee drive", g.route, route)}
      ${
        cable
          ? `<details id="d-leg-cable"><summary>Cable transmission</summary>
        <div class="d-options">
        ${active ? field("leg.drumRatio", "Drum ratio", +g.drumRatio, 0.72, 1.4) : ""}
        ${!active || g.route === "differential" ? field("leg.coupling", "Hip coupling", +g.coupling, 0.25, 1.4) : ""}
        ${field("leg.cableStiffness", "Pulley stiffness", +g.cableStiffness, 16, 40, "N·m/rad")}
        ${!active ? `<small class="muted">The hip tendon uses 13% of pulley stiffness at the knee.</small>` : ""}
        </div></details>`
          : ""
      }
      ${
        torsion || axial
          ? `<details id="d-leg-springs"><summary>Springs and damping</summary>
        <div class="d-options">
        ${torsion ? field("leg.flex", "Torsion", +g.flex, 2, 30, "N·m/rad") : ""}
        ${axial ? field("leg.slide", "Axial", +g.slide, 900, 5400, "N/m") : ""}
        ${!active ? field("leg.damping", "Knee damping", +g.damping, 0.04, 0.36, "N·m·s/rad") : ""}
        ${!active || g.foot === "fork" ? `<small class="muted">${!active ? "The passive knee uses 24% of torsion stiffness. " : ""}${g.foot === "fork" ? "Each toe and heel uses 16%." : ""}</small>` : ""}
        </div></details>`
          : ""
      }
    </div>`;
}

function arms(s: Spec) {
  const chain = s.armGenome;
  const total = chain.reduce((sum, g) => sum + g.weight, 0);
  const sources: Choices = {};
  const actions: Choices = { "": "Add or remove…" };
  const canAdd = chain.filter((g) => g.source >= 0).length < 2;
  const rows = chain
    .map((g, i) => {
      const key = `arm.${i}.`;
      const follower = g.source >= 0;
      const link = (weight: number) => (s.reach * weight) / (total - g.weight + weight);
      const slide = g.axis === "P";
      const restrict = follower || chain.some((j) => j.source === i);
      const status = follower ? `Follows J${g.source + 1}` : g.remote ? "Remote" : "Direct";
      const drive = follower
        ? pick(key + "source", "Follow", g.source, sources)
        : pick(key + "remote", "Motor", Number(g.remote), { 0: "At joint", 1: "On deck" });
      if (follower) actions["delete" + i] = `Remove J${i + 1}`;
      else if (!slide) {
        sources[i] = `Joint ${i + 1}`;
        if (canAdd) actions["add" + i] = `Add after J${i + 1}`;
      }
      return `<details id="d-arm-joint-${i}">
      <summary>J${i + 1} · ${html(axes[g.axis as keyof typeof axes])}<span>${status} · ${dim(link(g.weight), s)} ${s.units}</span></summary>
      <div class="d-options">
        <div class="d-grid">
          ${pick(key + "axis", "Axis", g.axis, restrict ? { X: axes.X, Y: axes.Y, Z: axes.Z } : axes)}
          ${drive}
          ${field(key + "length", "Link length", link(g.weight), link(0.35), link(2), s.units, lengthUnit(s))}
          ${slide ? "" : field(key + "home", "Home", g.home, -2, 2, "°", degrees)}
        </div>
        ${follower ? pick(key + "gain", "Ratio", g.gain, { "-1": "−1", "-0.5": "−0.5", "0.5": "+0.5", "1": "+1" }) : ""}
        ${slide ? "" : field(key + "spring", "Spring", g.spring, 0, 0.2, "N·m/rad")}
      </div></details>`;
    })
    .join("");
  return `<h3 class="fw-heading">Arm joints · ${s.armMotors} motors per arm</h3>
    <div class="section d-joint-editor">
      <p class="muted">The other links resize to preserve reach. Followers use an existing motor.</p>
      ${rows}
      ${Object.keys(actions).length > 1 ? pick("arm.follower", "Follower", "", actions) : ""}
    </div>`;
}

export function jointControls(s: Spec): string {
  const leg = s.base === "walker" && s.linkage === "morph" && Object.keys(s.legGenome).length;
  const arm = s.arms && s.armType === "morph" && s.armGenome.length;
  return (leg ? legs(s) : "") + (arm ? arms(s) : "");
}

function editFollower(chain: Arm, action: string) {
  // Sources are absolute joint indices. A follower can never drive another joint.
  if (action.startsWith("delete")) {
    const i = Number(action.slice(6));
    if (!(chain[i]?.source >= 0)) return;
    chain.splice(i, 1);
    for (const g of chain) if (g.source > i) g.source--;
  } else if (action.startsWith("add")) {
    const i = Number(action.slice(3));
    const driver = chain[i];
    if (
      !driver ||
      driver.source >= 0 ||
      driver.axis === "P" ||
      chain.filter((g) => g.source >= 0).length >= 2
    )
      return;
    for (const g of chain) if (g.source > i) g.source++;
    driver.weight = Math.max(0.35, driver.weight / 2);
    chain.splice(i + 1, 0, {
      axis: driver.axis,
      weight: driver.weight,
      source: i,
      gain: -1,
      home: 0,
      spring: 0,
      remote: false,
    });
  }
}

export function changeJoint(el: HTMLInputElement, s: Spec): void {
  const [limb, index, key] = (el.dataset.jointGene ?? "").split(".");
  const value =
    el.type === "number"
      ? clamp(+el.value * Number(el.dataset.scale), Number(el.dataset.low), Number(el.dataset.high))
      : el.value;
  if (limb === "leg") {
    if (Object.hasOwn(s.legGenome, index)) s.legGenome[index] = value;
    return;
  }
  if (limb !== "arm") return;
  const chain = s.armGenome;
  if (index === "follower") return editFollower(chain, el.value);
  const joint = chain[+index];
  if (!joint) return;
  switch (key) {
    case "axis":
      joint.axis = el.value;
      if (joint.axis === "P") joint.spring = joint.home = 0;
      break;
    case "length": {
      const rest = chain.reduce((sum, g) => (g === joint ? sum : sum + g.weight), 0);
      joint.weight = clamp((+value * rest) / (s.reach - Number(value)), 0.35, 2);
      break;
    }
    case "remote":
      joint.remote = el.value === "1";
      break;
    case "gain":
    case "source":
    case "home":
    case "spring":
      joint[key] = +value;
  }
}
