import {
  $,
  input,
  caps,
  deg,
  num,
  html,
  options,
  set,
  show,
  pressed,
  storage,
  request,
  type Side,
  type Frame,
  type Gait,
} from "./model";
import type { App } from "./main";
import { nameDialog } from "./shell";
export function gaitControl(tune = true) {
  return `<div class="section"><label class="row">Gait<select id="gait"></select></label>
 <p id="kind" hidden class="warning"></p>${tune ? `<details id="tune"><summary>Tune parameters</summary><div id="parameters"></div><div class="actions"><button id="revert">Restore</button><button id="save-gait">Save as…</button></div></details>` : ""}</div>`;
}
export function validGait(app: App, item: Gait) {
  if (
    item?.robot !== app.robot ||
    item.revision !== app.profile.revision ||
    typeof item.name !== "string" ||
    !app.profile.gaits.some((g) => g.kind === item.kind) ||
    !item.name.trim() ||
    item.name.length > 80 ||
    (item.policy !== undefined &&
      (!Array.isArray(item.policy) ||
        item.policy.length !== app.profile.drives.length ||
        item.policy.some(
          (row) =>
            !Array.isArray(row) ||
            row.length !== 10 ||
            row.some((v) => !Number.isFinite(v) || Math.abs(v) > 10),
        ))) ||
    !item.params
  )
    return false;
  return Object.entries(app.profile.parameters ?? {}).every(
    ([key, v]) =>
      Number.isFinite(item.params[key]) && item.params[key] >= v.min && item.params[key] <= v.max,
  );
}
export function bindGait(app: App) {
  const library = [...app.profile.gaits, ...app.library.gaits];
  let selected = library.findIndex((g) => JSON.stringify(g) === JSON.stringify(app.gait));
  if (selected === -1) selected = library.push(structuredClone(app.gait)) - 1;
  const el = input("gait");
  const update = () => {
    set("kind", "Push-off experiment · simulation only");
    show("kind", app.gait.kind === "jump");
    if ($("parameters")) {
      $("parameters").innerHTML = Object.entries(app.profile.parameters ?? {})
        .map(
          ([k, p]) =>
            `<label class="parameter"><span>${html(p.label)}</span><input aria-label="${html(p.label)}" type="range" id="t-${html(k)}" min="${p.min}" max="${p.max}" step="${p.step}" value="${app.gait.params[k]}"><output id="o-${html(k)}">${num(app.gait.params[k], 2)} ${html(p.unit)}</output></label>`,
        )
        .join("");
      for (const [k, p] of Object.entries(app.profile.parameters ?? {})) {
        const range = input("t-" + k);
        range.oninput = () => {
          app.gait.params[k] = +range.value;
          set("o-" + k, num(+range.value, 2) + " " + p.unit);
          app.gaitChanged();
          (el as unknown as HTMLSelectElement).options[selected].textContent = app.gait.name + " *";
        };
      }
      $("revert").onclick = () => {
        el.value = String(selected);
        el.dispatchEvent(new Event("change"));
      };
      $("save-gait").onclick = () =>
        nameDialog("Save gait", app.gait.name + " copy", async (name) => {
          const gait = { ...app.gait, name };
          await request("/api/gaits/" + app.key, { gait });
          app.gait = gait;
          app.gaitChanged();
          await app.refresh();
          bindGait(app);
          app.status("Gait saved");
        });
    }
  };
  el.innerHTML = options(
    library.map((g) => g.name),
    selected,
  );
  el.onchange = () => {
    selected = +el.value;
    app.gait = structuredClone(library[selected]);
    el.innerHTML = options(
      library.map((g) => g.name),
      selected,
    );
    app.gaitChanged();
    update();
  };
  update();
}
const colors = ["#176044", "#9f5421", "#493f93", "#2062aa", "#ae385f", "#70882c"];
export function plot(
  el: HTMLElement,
  series: { label: string; values: number[] }[],
  xLabel: string,
  unit: string,
) {
  const all = series.flatMap((s) => s.values).filter(Number.isFinite);
  if (!all.length) {
    el.textContent = "Waiting for samples";
    return;
  }
  const lo = Math.min(...all, 0),
    hi = Math.max(...all, 0);
  const span = hi - lo || 1;
  const width = Math.max(185, el.clientWidth - 8),
    h = 86,
    left = 50,
    right = width - 8;
  const y = (v: number) => 12 + ((hi - v) / span) * (h - 20);
  el.innerHTML = `<svg class="plot" role="img" aria-label="${html(xLabel)}" width="100%" height="${h}" viewBox="0 0 ${width} ${h}">
 ${[0, 0.25, 0.5, 0.75, 1].map((t) => `<path d="M${left + (right - left) * t} 9 V${h - 5}" stroke="#ddd"/>`).join("")}
 ${[hi, lo].map((v, i) => `<text x="${left - 5}" y="${i ? h - 5 : 15}" text-anchor="end">${num(v, Math.abs(v) < 10 ? 2 : 1)}</text><path d="M${left} ${i ? h - 8 : 12}H${right}" stroke="#aaa"/>`).join("")}
 <path d="M${left} ${y(0)} H${right}" stroke="#757575"/>
 ${series
   .map(({ values }, i) => {
     const coords = values.map((v, j) => [
       left + ((right - left) * j) / Math.max(1, values.length - 1),
       y(v),
     ]);
     const last = coords.at(-1);
     if (!last) return "";
     return `<polyline points="${coords.map(([x, y]) => num(x) + " " + num(y)).join(" ")}" fill="none" stroke-width="1.7" stroke="${colors[i % colors.length]}"/><circle cx="${last[0]}" cy="${last[1]}" r="2.8" fill="${colors[i % colors.length]}"/>`;
   })
   .join(
     "",
   )}</svg><div class="legend">${series.map(({ label }, i) => `<span style="color:${colors[i % colors.length]}">■ ${html(label)}</span>`).join("")}<span>${html(xLabel)} · ${html(unit)}</span></div>`;
}
// Plot sole centers at the same instant as the rendered linkage, in the fixed-body frame.
function plotFeet(app: App) {
  const feet = app.view.footHistory();
  const points = feet.flatMap((f) => f.points);
  const el = $("traces");
  if (points.length < 2) {
    el.textContent = "Play or scrub the cycle to trace each foot.";
    return;
  }
  const span = (key: "x" | "z", pts = points) => {
    const values = pts.map((p) => p[key]);
    const lo = Math.min(...values),
      hi = Math.max(...values);
    return { lo, hi, d: hi - lo };
  };
  const x = span("x"),
    z = span("z");
  const w = Math.max(200, el.clientWidth - 9),
    h = 86;
  const px = (v: number) => 58 + ((w - 124) * (v - x.lo)) / Math.max(0.001, x.d);
  const py = (v: number) => 63 - (51 * (v - z.lo)) / Math.max(0.001, z.d);
  const color = (side: string) => (side === "left" ? colors[0] : colors[1]);
  el.innerHTML = `<svg class="plot" role="img" aria-label="Sole centers in millimeters, forward and vertical" width="100%" height="${h}" viewBox="0 0 ${w} ${h}">
 <path d="M58 12V63H${w - 66}M58 12H${w - 66}" fill="none" stroke="#999"/>
 <text x="51" y="16" text-anchor="end">${num(z.hi, 2)}</text><text x="51" y="63" text-anchor="end">${num(z.lo, 2)}</text>
 <text x="57" y="81">${num(x.lo, 2)}</text><text x="${w / 2}" y="81" text-anchor="middle">X · mm</text><text x="${w - 66}" y="81" text-anchor="end">${num(x.hi, 2)}</text>
 <text x="51" y="41" text-anchor="end">Z · mm</text>
 ${feet
   .map(({ side, points }) => {
     const last = points.at(-1)!;
     return `<polyline fill="none" stroke="${color(side)}" stroke-width="1.6" points="${points.map((p) => num(px(p.x)) + " " + num(py(p.z))).join(" ")}"/><circle cx="${px(last.x)}" cy="${py(last.z)}" r="3" fill="${color(side)}"/>`;
   })
   .join("")}</svg>
 <div class="legend">${feet.map(({ side, points }) => `<span style="color:${color(side)}">■ ${caps(side)} · ${num(span("x", points).d)} mm forward range · ${num(span("z", points).d)} mm lift range</span>`).join("")}
 <span>Fixed chassis</span></div>`;
}
export class Mechanics {
  active = false;
  phase = 0;
  rate = 0.5;
  time = 0;
  last = 0;
  app: App;
  samples: number[][] = [];
  manual = false;
  pending = false;
  constructor(app: App) {
    this.app = app;
  }
  start() {
    const app = this.app,
      { profile: p, view } = app;
    const side = storage(app.key + "-leg") as Side;
    view.side = ["left", "right"].includes(side) ? side : "center";
    const current = () => p.drives.map((_, i) => +input("d-" + i).value / deg);
    $("panel").innerHTML =
      `<div class="section"><div class="actions" id="sides">${(["center", "left", "right"] as const).map((s) => `<button id="side-${s}">${s === "center" ? "Both" : caps(s) + " leg"}</button>`).join("")}</div>
 <div class="actions"><label class="actions"><input id="joints" type="checkbox" checked>Axes</label>
 <label class="actions"><input id="paths" type="checkbox" checked>Foot paths</label></div>
 <div class="legend"><span class="driven">● Driven · ${p.drives.length}</span><span class="passive">● Passive · ${p.bodies.filter((b) => b.joint && !b.joint.driven).length + p.closures.length}</span></div>
 </div>
 <h3 class="fw-heading">Cycle</h3><div class="section">
 <div class="actions"><button class="primary" id="animate">Play</button><input id="phase" type="range" aria-label="Cycle phase" min="0" max="1" step=".001" value="0"><output id="cycle"></output></div>
 <label class="row">Playback<select id="rate"><option value="0.1">0.1×</option><option value="0.25">0.25×</option><option value="0.5" selected>0.5×</option><option value="1">1×</option></select></label></div>
 ${gaitControl()}
 <h3 class="fw-heading">Drive angles</h3><div class="section" id="drives">
 ${p.drives.map((d, i) => `<label id="drive-row-${i}" class="drive-row"><span>${html(d.name)} · ${html(d.label)}</span><output id="angle-${i}">0°</output><small>${num(d.min * deg)}°</small><input aria-label="${html(d.name)} · ${html(d.label)}" type="range" min="${d.min * deg}" max="${d.max * deg}" value="0" step="any" id="d-${i}"><small>${num(d.max * deg)}°</small></label>`).join("")}
 <button id="zero">Neutral pose</button>
 <p class="muted">${app.edition === "original" ? "These limits describe the simulated linkage." : "Model travel only. Calibrate physical stops on the assembled robot."}</p></div>
 <h3 class="fw-heading">Linkage</h3><div class="section"><p>${p.id === "hm" ? "Each driven link moves one ski. The follower closes a four-bar linkage, so the ski angle depends on the motor angle." : "Two motors on each leg set the foot path through three coupled loops. The third rolls the leg to shift weight between steps."}</p>
 <p>Traces follow the sole centers relative to the chassis. Blue pivots include ${p.closures.length} closed-loop connections.</p>
 <div id="linkdetail"></div></div>`;
    bindGait(app);
    const choose = (s: Side) => {
      view.side = s;
      view.highlight = "";
      storage(app.key + "-leg", s);
      for (const v of ["left", "right", "center"]) pressed("side-" + v, v === s);
      p.drives.forEach((d, i) =>
        show("drive-row-" + i, s === "center" || p.bodies.find((b) => b.name === d.body)?.side === s),
      );
      set("linkdetail", "Select a part in the model to inspect it.");
      view.display();
      view.fit(s === "center" ? "orbit" : s);
      if ($("traces")) this.plotDrives();
    };
    for (const v of ["center", "left", "right"] as const) $("side-" + v).onclick = () => choose(v);
    view.showJoints = true;
    view.showPaths = true;
    input("paths").onchange = () => {
      view.showPaths = input("paths").checked;
      view.display();
    };
    input("joints").onchange = () => {
      view.showJoints = input("joints").checked;
      view.display();
    };
    choose(view.side);
    view.onPick = (name) => {
      const body = p.bodies.find((b) => b.name === name)!;
      view.highlight = name;
      view.display();
      const link = body.joint
        ? (body.joint.driven ? "Driven" : "Passive") +
          " axis · " +
          body.joint.axis.map((a) => num(a, 1)).join(", ")
        : "Fixed component";
      $("linkdetail").innerHTML =
        `<strong>${html(body.label)}</strong><br>${html(link)}<br>${num(body.mass * 1000)} g`;
    };
    view.clearPaths();
    this.phase = 0;
    this.samples = [];
    this.pending = false;
    const slider = input("phase");
    input("rate").value = String(this.rate);
    input("rate").onchange = () => (this.rate = +input("rate").value);
    slider.oninput = () => {
      this.play(false);
      this.phase = +slider.value;
      this.send();
    };
    $("animate").onclick = () => this.play(!this.active);
    const manipulate = () => {
      this.play(false);
      if (!this.manual) view.clearPaths();
      this.manual = true;
      app.send({ type: "mechanics", joints: current() });
      set("cycle", "Manual");
    };
    p.drives.forEach((d, i) => {
      const el = input("d-" + i);
      el.oninput = () => {
        set("angle-" + i, num(+el.value) + "°");
        view.highlight = d.body;
        view.display();
        manipulate();
      };
    });
    $("zero").onclick = () => {
      p.drives.forEach((_, i) => (input("d-" + i).value = "0"));
      view.highlight = "";
      view.display();
      view.clearPaths();
      manipulate();
    };
    $("diagram").innerHTML =
      `<div class="fw-heading">History<select id="metric" aria-label="Mechanics graph"><option value="drive">Drive angles</option><option value="feet">Foot paths · X/Z</option></select></div><div id="traces"></div>`;
    input("metric").onchange = () => this.plotDrives();
    show("diagram", true);
    this.play(!matchMedia("(prefers-reduced-motion: reduce)").matches);
    this.send();
  }
  play(active: boolean) {
    this.active = active;
    this.time = performance.now();
    set("animate", active ? "Pause" : "Play");
  }
  send() {
    if (this.manual) this.app.view.clearPaths();
    this.manual = false;
    input("phase").value = String(this.phase);
    set("cycle", num(this.phase * 100, 0) + "%");
    this.pending = this.app.send({ type: "mechanics", phase: this.phase });
  }
  tick(now: number) {
    if (!this.active || document.hidden) return;
    const dt = (now - this.time) / 1000;
    if (dt < 0.033 || (this.pending && dt < 0.2)) return;
    this.phase = (this.phase + Math.min(0.1, dt) * this.rate * this.app.gait.params.hz) % 1;
    this.time = now;
    this.send();
  }
  frame(frame: Frame) {
    this.pending = false;
    this.app.profile.drives.forEach((_, i) => {
      const angle = frame.joints[i] * deg;
      if (document.activeElement !== input("d-" + i) || this.active)
        input("d-" + i).value = String(angle);
      set("angle-" + i, num(angle) + "°");
    });
    this.samples.push(frame.joints.map((a) => a * deg));
    if (this.samples.length > 130) this.samples.shift();
    if (this.active && performance.now() - this.last < 90) return;
    this.last = performance.now();
    this.plotDrives();
  }
  private plotDrives() {
    if (input("metric").value === "feet") {
      plotFeet(this.app);
      return;
    }
    const side = this.app.view.side;
    plot(
      $("traces"),
      this.app.profile.drives
        .map((d, i) => ({
          label: d.label,
          values: this.samples.map((e) => e[i]),
        }))
        .filter(
          (_, i) =>
            side === "center" ||
            this.app.profile.bodies.find((b) => b.name === this.app.profile.drives[i].body)?.side ===
              side,
        ),
      "Last 130 samples",
      "°",
    );
  }
}
