import { $, button, html, input, num, request, set } from "./model";
import { degrees, lengthUnit, type Spec, type Solution, type PoseQuery } from "./design-model";
import { options } from "./design-panels";
import type { DesignScene } from "./design-scene";
import { WorkspaceMap, mapControls } from "./design-workspace";

type Control = Solution["controls"][number];
const factor = (c: Control, s: Spec) =>
  c.unit === "m" ? lengthUnit(s) : c.unit === "rad" ? degrees : 1;
const units = (c: Control, s: Spec) => (c.unit === "m" ? s.units : c.unit === "rad" ? "°" : "rad/s");
const fmt = (v: number) => String(Number(v.toFixed(5)));
const drive = (a: Solution) => a.part === "drive";
const leg = (a: Solution) => a.part.startsWith("leg");
const axes = (a: Solution, s: Spec) =>
  drive(a)
    ? [
        { label: "Speed", unit: s.units + "/s", factor: lengthUnit(s) },
        { label: "Yaw", unit: "°/s", factor: degrees },
      ]
    : Array.from("XYZ", (label) => ({ label, unit: s.units, factor: lengthUnit(s) }));

function controls(a: Solution, s: Spec) {
  const fields = axes(a, s);
  return `<div class="section">
  <div class="actions"><select id="k-part" aria-label="Mechanism">${options(a.parts, a.part)}</select>
  ${drive(a) ? "" : '<button id="k-isolate" aria-pressed="false">Isolate</button>'}
  <button id="k-reset">Reset</button></div>
  <p class="muted">Chassis frame · +X forward, +Y left, +Z up</p></div>
  ${a.part.startsWith("arm") ? mapControls : ""}
  <h3 class="fw-heading">Forward kinematics · ${a.controls.length} DOF</h3>
  <div class="section">
  ${a.controls
    .map((c, i) => {
      const k = factor(c, s),
        lo = fmt(c.min / k),
        hi = fmt(c.max / k);
      return `<div class="k-control">
      <label for="k-value-${i}">${html(c.label)} · ${html(c.symbol)} (${units(c, s)})</label>
      <small class="muted" title="${lo} to ${hi}">${+num(+lo, 3)} to ${+num(+hi, 3)}</small>
      <input type="range" min="${lo}" max="${hi}" step="any" aria-label="${html(c.label)} slider" id="k-slider-${i}">
      <input type="number" step="any" min="${lo}" max="${hi}" required id="k-value-${i}"></div>`;
    })
    .join("")}
  ${
    leg(a)
      ? `<div class="k-gait"><div class="actions">
  <button id="k-play">Play gait</button><input type="range" min="0" max="${s.duration}" step=".001" value="0" aria-label="Gait time" id="k-time"><output id="k-clock">0.00 s</output></div>
  <small class="muted">Unloaded reference · All legs</small></div>`
      : ""
  }
  <output id="k-point"></output></div>
  <h3 class="fw-heading">Inverse kinematics${drive(a) || a.controls.length >= 3 ? "" : leg(a) ? " · Fixed Y" : " · Fixed X"}</h3>
  <form id="k-form" class="section">
  <div class="${drive(a) ? "d-grid" : "d-triple"}">${fields.map(({ label, unit }, i) => `<label class="d-field">${label} (${unit})<input id="k-target-${i}" type="number" step="any" required></label>`).join("")}</div>
  <div class="actions"><button type="submit" class="primary" id="k-solve">Solve target</button>
  <button type="button" id="k-use">Use current</button></div>
  <output id="k-error" role="status"></output>
  ${
    a.part.startsWith("arm")
      ? ""
      : `<div id="k-plot"></div>
  <p class="muted">${drive(a) ? "Axle midpoint over one second" : (["rrr", "spider", "fivebar", "morph"].includes(s.linkage) ? "Reference foot path · X/Z" : "Foot path at current lift") + " · Select a point to solve"}</p>`
  }
  </form>
  <h3 class="fw-heading">Sensitivity · Jacobian</h3>
  <div class="section"><div id="k-jacobian"></div><div id="k-notes"></div></div>`;
}

// Same scale on both axes. Keep the workspace stable for off-screen targets.
function plot(a: Solution, s: Spec, select: (p: number[]) => void) {
  const [u, v] = a.axes,
    view = $("k-plot"),
    path = a.trace;
  const bounds = (i: number) => {
    const values = path.map((p) => p[i]);
    const lo = Math.min(...values),
      hi = Math.max(...values);
    return [(lo + hi) / 2, hi - lo];
  };
  const [cx, w] = bounds(u),
    [cy, h] = bounds(v),
    k = Math.min(220 / w, 112 / h, 30000);
  const x = (p: number[]) => 174 + (p[u] - cx) * k,
    y = (p: number[]) => 70 - (p[v] - cy) * k;
  const dot = drive(a) ? path.at(-1)! : a.point;
  const t = drive(a) ? null : a.target;
  const inside = t && x(t) >= 40 && x(t) <= 308 && y(t) >= 4 && y(t) <= 136;
  const label = (n: number) => String(+(n / lengthUnit(s)).toPrecision(4));
  const grid = [0, 1, 2, 3, 4]
    .map((i) => `<path d="M${44 + i * 65} 6v128M44 ${6 + i * 32}h260" stroke="#dfe5e5"/>`)
    .join("");
  view.innerHTML = `<svg viewBox="0 0 312 160" role="img" aria-label="${"XYZ"[u]} and ${"XYZ"[v]} ${drive(a) ? "one second trajectory" : "position diagram"} in ${s.units}">
  ${grid}
  <g text-anchor="end"><text x="40" y="12">${label(cy + 64 / k)}</text><text x="40" y="74">+${"XYZ"[v]}</text><text x="40" y="134">${label(cy - 64 / k)}</text></g>
  <text x="44" y="152">${label(cx - 130 / k)}</text>
  <text x="174" y="152" text-anchor="middle">+${"XYZ"[u]} (${s.units})</text>
  <text x="304" y="152" text-anchor="end">${label(cx + 130 / k)}</text>
  <polyline points="${path.map((p) => num(x(p), 2) + "," + num(y(p), 2)).join(" ")}" fill="none" stroke="#05679d" stroke-width="1.7"/>
  ${drive(a) ? `<circle cx="${x(path[0])}" cy="${y(path[0])}" r="4" fill="#365568"/>` : ""}
  ${t && inside ? `<path d="M${x(t)} ${y(t)}L${x(dot)} ${y(dot)}" stroke="#b73e09" stroke-dasharray="3 2"/><circle cx="${x(t)}" cy="${y(t)}" r="8" fill="none" stroke="#b73e09" stroke-width="2"/>` : ""}
  <circle cx="${x(dot)}" cy="${y(dot)}" r="5" fill="#b73e09" stroke="white" stroke-width="1.5"/>
  </svg>${t && !inside ? '<small class="warning">Target outside plot</small>' : ""}`;
  const svg = view.querySelector("svg")!;
  if (!drive(a)) {
    svg.style.cursor = "crosshair";
    svg.onclick = (e) => {
      const matrix = svg.getScreenCTM();
      if (!matrix) return;
      const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(matrix.inverse());
      if (p.x < 44 || p.x > 304 || p.y < 6 || p.y > 134) return;
      const goal = a.point.slice();
      goal[u] = cx + (p.x - 174) / k;
      goal[v] = cy - (p.y - 70) / k;
      select(goal);
    };
  }
}

function jacobian(a: Solution, s: Spec) {
  const fields = axes(a, s);
  return `<table class="d-bom"><thead><tr><th>Output</th>${a.controls.map((c) => `<th>per ${html(c.symbol)} (${units(c, s)})</th>`).join("")}</tr></thead>
  <tbody>${fields.map(({ label, unit, factor: scale }, i) => `<tr><th>${label} (${unit})</th>${a.controls.map((c, j) => `<td>${+((a.jacobian[i][j] * factor(c, s)) / scale).toPrecision(4)}</td>`).join("")}</tr>`).join("")}</tbody></table>
  <p>${drive(a) ? "Multiply each column by its shaft rate and add to get speed and yaw." : "Each column shows how the endpoint moves for a small change in one input, with the others held still."}</p>`;
}

function equations(a: Solution) {
  return a.equations
    .map(
      (row) => `<article><h4>${html(row.title)}</h4><div>
  <div class="k-formula">${html(row.formula)}</div><div class="k-values">${html(row.values)}</div>
  <p class="muted">${html(row.note)}</p></div></article>`,
    )
    .join("");
}

/** Analysis is local to the open concept. Moving a joint cannot edit a design
 * parameter, change a stored trial or send a hardware control request. */
export class Kinematics {
  private pose?: Solution;
  private workspace?: WorkspaceMap;
  private alive = true;
  private busy = false;
  private pending?: PoseQuery;
  private timer = 0;
  private playing = false;
  private epoch = 0;
  private sheet = document.createElement("section");
  private observer = new MutationObserver(() => this.placeSheet());
  constructor(
    private scene: DesignScene,
    private spec: Spec,
    private status: (msg: string) => void,
    private fail: (err: unknown) => void,
    private query: PoseQuery = {},
  ) {
    $("k-panel").innerHTML = '<div class="section">Resolving kinematics…</div>';
    this.sheet.id = "k-sheet";
    this.sheet.innerHTML = `<div class="toolbar"><label for="k-jump">Equations</label><select id="k-jump" aria-label="Equation"></select><span class="spacer"></span><button id="k-download" disabled>Save .txt</button></div><div id="k-rows" tabindex="0" aria-label="Worked equations"></div>`;
    this.placeSheet();
    this.observer.observe(document.documentElement, {
      attributes: true,
      attributeFilter: ["data-layout"],
    });
    $("k-jump").onchange = () => this.focusRow(+input("k-jump").value);
    $("k-download").onclick = () => {
      if (!this.pose) return;
      const link = document.createElement("a");
      link.href = URL.createObjectURL(
        new Blob([this.pose.worksheet], { type: "text/plain;charset=utf-8" }),
      );
      link.download = "kinematics-" + this.pose.part + ".txt";
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href), 10000);
    };
  }
  private placeSheet() {
    if (document.documentElement.dataset.layout === "mobile") {
      if ($("k-form")) $("k-form").after(this.sheet);
      else $("panel").append(this.sheet);
    } else $("d-readout").after(this.sheet);
    if (this.pose) this.focusRow(+input("k-jump").value);
  }
  private focusRow(i: number) {
    const rows = $("k-rows");
    const row = rows.children[i] as HTMLElement | undefined;
    if (!row) return;
    input("k-jump").value = String(i);
    for (const item of rows.children) item.classList.toggle("k-selected", item === row);
    rows.scrollTop = row.offsetTop;
  }
  snapshot(s: Spec) {
    // Preserve exact SI requests across display-unit changes and their undo.
    if (JSON.stringify({ ...this.spec, units: s.units }) === JSON.stringify(s)) return this.query;
  }
  close() {
    this.alive = false;
    this.pause();
    this.observer.disconnect();
    this.scene.solution = undefined;
    this.sheet.remove();
  }
  start() {
    this.update(this.query);
  }
  invalid() {
    this.sheet.hidden = true;
    $("k-panel").innerHTML =
      '<div class="section">Resolve the design limits in Requirements to inspect a mechanism.</div>';
  }
  private pause() {
    window.clearTimeout(this.timer);
    this.playing = false;
    if (this.alive) set("k-play", "Play gait");
  }
  private playback() {
    if (!this.playing) return;
    const time = Math.min((performance.now() - this.epoch) / 1000, this.spec.duration);
    if (time >= this.spec.duration) this.pause();
    this.update({ part: this.pose!.part, time });
  }
  private update(query: PoseQuery) {
    this.query = query;
    this.pending = query;
    button("k-download").disabled = true;
    $("k-panel").setAttribute("aria-busy", "true");
    if (!this.busy) this.flush();
  }
  private async flush() {
    this.busy = true;
    // One outstanding solve per panel. Coalesce intermediate slider events.
    while (this.alive && this.pending) {
      const q = this.pending;
      this.pending = undefined;
      try {
        const next = await request<Solution>("/api/designs/analysis", { spec: this.spec, ...q });
        if (!this.alive || this.pending) continue;
        this.draw(next);
        if (this.playing) this.timer = window.setTimeout(() => this.playback(), 32);
      } catch (e) {
        if (!this.alive || this.pending) continue;
        this.pause();
        this.fail(e);
        set("d-readout", "No solution · Check inputs and limits");
        set("k-error", "Could not solve this request. Previous pose shown.");
        if (!this.pose) {
          $("k-panel").innerHTML =
            '<div class="section">Could not load kinematics.<button id="k-retry">Retry</button></div>';
          $("k-retry").onclick = () => this.start();
        } else input("k-part").value = this.pose.part;
      }
    }
    if (this.alive) $("k-panel").setAttribute("aria-busy", "false");
    this.busy = false;
  }
  private inverse(target: number[], hint?: number[]) {
    this.pause();
    const a = this.pose!;
    this.update({ part: a.part, inputs: hint ?? a.controls.map((c) => c.value), target });
  }
  private bind(a: Solution) {
    const s = this.spec;
    $("k-panel").innerHTML = controls(a, s);
    this.workspace = a.part.startsWith("arm")
      ? new WorkspaceMap(
          this.scene.assemblies[0].model.spec,
          a,
          (target, hint) => this.inverse(target, hint),
          (visible) => this.scene.toggleWorkspace(visible),
        )
      : undefined;
    this.placeSheet();
    $("k-part").onchange = () => {
      this.pause();
      this.update({ part: input("k-part").value });
    };
    $("k-reset").onclick = () => {
      this.pause();
      this.update({ part: a.part });
    };
    if (!drive(a))
      $("k-isolate").onclick = () => {
        const isolate = $("k-isolate").getAttribute("aria-pressed") !== "true";
        $("k-isolate").setAttribute("aria-pressed", String(isolate));
        this.scene.pose(this.pose!, isolate, true);
      };
    a.controls.forEach((c, i) => {
      const slider = input("k-slider-" + i),
        field = input("k-value-" + i);
      const change = () => {
        this.pause();
        const q =
          this.query.inputs && !this.query.target
            ? this.query.inputs.slice()
            : this.pose!.controls.map((c) => c.value);
        q[i] = +field.value * factor(c, s);
        this.update({ part: a.part, inputs: q });
      };
      slider.oninput = () => {
        field.value = fmt(+slider.value);
        change();
      };
      field.onchange = () => {
        if (!field.reportValidity()) return;
        slider.value = field.value;
        change();
      };
      field.onkeydown = (e) => {
        if (e.key === "Enter") field.blur();
      };
    });
    const fields = axes(a, s);
    $("k-form").oninput = () => {
      this.pause();
      set("k-error", "Target edited · Solve to update");
      if (this.workspace) set("w-result", "Target edited · Solve to update");
    };
    $("k-form").onsubmit = (e) => {
      e.preventDefault();
      // Preserve the exact coordinate when the user edited a different axis.
      const prior = this.pose!.target ?? this.pose!.point;
      const goal = fields.map(({ factor }, i) => {
        const raw = input("k-target-" + i).value;
        return raw === fmt(prior[i] / factor) ? prior[i] : Number(raw) * factor;
      });
      if (drive(a)) goal.push(0);
      this.inverse(goal);
    };
    $("k-use").onclick = () => {
      this.pause();
      this.update({ part: a.part, inputs: this.pose!.controls.map((c) => c.value) });
    };
    if (leg(a)) {
      const time = input("k-time");
      time.oninput = () => {
        this.pause();
        this.update({ part: a.part, time: +time.value });
      };
      $("k-play").onclick = () => {
        if (this.playing) {
          this.pause();
          return;
        }
        this.playing = true;
        set("k-play", "Pause gait");
        const t = +time.value;
        this.epoch = performance.now() - 1000 * (t >= s.duration ? 0 : t);
        this.playback();
      };
    }
  }
  private draw(a: Solution) {
    const s = this.spec,
      unit = lengthUnit(s),
      fields = axes(a, s);
    const changed = this.pose?.part !== a.part;
    const inverse = a.target != null;
    const focus =
      changed || inverse !== !!this.pose?.target || (this.pose?.time == null) !== (a.time == null);
    this.pose = a;
    if (changed) this.bind(a);
    this.scene.pose(a, $("k-isolate")?.getAttribute("aria-pressed") === "true", changed);
    button("k-download").disabled = false;
    const vector = (p: number[]) =>
      fields
        .map(({ label, unit, factor }, i) => label + " " + num(p[i] / factor, 4) + " " + unit)
        .join("  ");
    const current = vector(a.point);
    a.controls.forEach((c, i) => {
      const v = fmt(c.value / factor(c, s));
      input("k-slider-" + i).value = v;
      input("k-value-" + i).value = v;
    });
    fields.forEach(({ factor }, i) => {
      input("k-target-" + i).value = fmt((a.target ?? a.point)[i] / factor);
    });
    if (leg(a)) {
      input("k-time").value = String(a.time ?? 0);
      set("k-clock", num(a.time ?? 0, 2) + " s");
    }
    set("k-point", current);
    const error = !inverse
      ? ""
      : a.reached
        ? "Target reached"
        : drive(a)
          ? "Rate limited · Error   " + vector(a.error!)
          : (this.workspace && a.controls.length > 2 && !this.workspace.outside(a.target!)
              ? "No solution found · Miss "
              : "Outside reach · Miss ") +
            Number((a.distance! / unit).toPrecision(4)) +
            " " +
            s.units;
    set("k-error", error);
    $("k-error").className = inverse && !a.reached ? "warning" : "";
    $("k-notes").innerHTML = a.notes.map((note) => `<p class="muted">${html(note)}</p>`).join("");
    $("k-jacobian").innerHTML = jacobian(a, s);
    if (this.workspace) this.workspace.update(a, error);
    else plot(a, s, (p) => this.inverse(p));
    if (!$("k-go")) {
      $("d-readout").innerHTML =
        '<button id="k-go">Equations</button><span id="k-endpoint"></span><span id="k-coords"></span><span class="warning" id="k-singular" hidden>Singular pose</span>';
      $("k-go").onclick = () => {
        this.sheet.scrollIntoView({ block: "nearest" });
        input("k-jump").focus({ preventScroll: true });
      };
    }
    set("k-endpoint", a.endpoint);
    set("k-coords", current);
    $("k-singular").hidden = !a.singular;
    $("d-readout").title = "";
    this.status(
      a.time !== null
        ? "Unloaded gait · Commanded motion"
        : inverse
          ? error
          : "Kinematic pose · Simulate to test loads and contact",
    );
    this.renderSheet(a, focus);
  }
  private renderSheet(a: Solution, focus: boolean) {
    const rows = $("k-rows"),
      jump = input("k-jump");
    if (focus || jump.children.length !== a.equations.length) {
      jump.innerHTML = options(
        Object.fromEntries(a.equations.map((e, i) => [i, e.title])),
        jump.value,
      );
    }
    rows.innerHTML = equations(a);
    if (focus) {
      const key = a.time !== null ? /gait|launch/i : a.target ? /inverse/i : /forward/i;
      const i = Math.max(
        0,
        a.equations.findIndex((r) => key.test(r.title)),
      );
      this.focusRow(i);
    } else rows.children[+jump.value]?.classList.add("k-selected");
  }
}
