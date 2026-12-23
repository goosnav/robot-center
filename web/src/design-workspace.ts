import * as T from "three";
import { $, input, request, set } from "./model";
import { dim, lengthUnit, type Solution, type Spec } from "./design-model";
import "./workspace.css";

type Reach = {
  mode: "plane" | "spatial" | "level";
  samples: number[][]; // x, y, z in the chassis frame followed by independent joint inputs
  limits: number[][]; // center, max radius of each enclosing ball
  outline: number[][];
};

// The 3D layer and the orthographic plot always use the same joint samples.
// Cache per preview, so an edit cannot reuse an obsolete workspace.
const cache = new WeakMap<Spec, Map<string, Promise<Reach>>>();
function reach(spec: Spec, part: string) {
  const byArm = cache.get(spec) ?? new Map<string, Promise<Reach>>();
  cache.set(spec, byArm);
  if (!byArm.has(part)) {
    const pending = request<Reach>("/api/designs/workspace", { spec, part });
    byArm.set(part, pending);
    pending.catch(() => byArm.delete(part));
  }
  return byArm.get(part)!;
}

export class ReachCloud extends T.Points<T.BufferGeometry, T.PointsMaterial> {
  failed = false;
  constructor(spec: Spec, part: string, onLoad: () => void) {
    super(
      new T.BufferGeometry(),
      new T.PointsMaterial({
        color: 0x087868,
        size: 3,
        sizeAttenuation: false,
        transparent: true,
        opacity: 0.45,
        depthWrite: false,
      }),
    );
    this.visible = false;
    reach(spec, part).then(
      ({ samples }) => {
        if (!this.parent) return;
        const xyz = samples.flatMap((p) => p.slice(0, 3));
        this.geometry.setAttribute("position", new T.Float32BufferAttribute(xyz, 3));
        onLoad();
      },
      () => {
        if (!this.parent) return;
        this.failed = true;
        onLoad();
      },
    );
  }
  dispose() {
    this.removeFromParent();
    this.geometry.dispose();
    this.material.dispose();
  }
}

const projections = { YZ: [1, 2, 0], XY: [0, 1, 2], XZ: [0, 2, 1] };

export const mapControls = `<h3 class="fw-heading">Tool workspace</h3>
<div id="k-workspace" class="section">
  <div class="actions">
    <select id="w-plane" aria-label="Workspace projection" disabled>
      <option value="YZ">Y / Z · Front</option>
      <option value="XY">X / Y · Top</option>
      <option value="XZ">X / Z · Side</option>
    </select>
    <button id="w-cloud" aria-pressed="true" title="Show sampled positions on the robot">3D points</button>
  </div>
  <div id="k-plot"><small>Sampling joint limits…</small></div>
  <div id="w-key" class="legend"></div>
  <output id="w-result"></output>
  <p id="w-info" class="muted"></p>
  <details id="w-ranges" hidden></details>
</div>`;

function range(data: Reach, i: number) {
  const pts = (data.mode === "plane" ? data.outline : data.samples).map((p) => p[i]);
  return [Math.min(...pts), Math.max(...pts)];
}
function ranges(data: Reach, s: Spec) {
  const rows = Array.from("XYZ", (axis, i) => {
    const [lo, hi] = range(data, i);
    return `<tr><th>${axis}</th><td>${dim(lo, s)}</td><td>${dim(hi, s)}</td><td>${dim(hi - lo, s)}</td></tr>`;
  }).join("");
  const plane = data.mode === "plane";
  const note = plane
    ? "The outline follows the joint stops in the fixed X plane."
    : (data.mode === "level"
        ? "Red lies beyond at least one strut’s travel at level."
        : "Red lies beyond the full length of the arm and tool.") +
      " Gray has no sampled pose and may still be reachable. Each axis can reach its extreme at a different pose.";
  return `<summary>${plane ? "Position" : "Sampled"} ranges · ${s.units}</summary>
  <table class="d-bom"><thead><tr><th>Axis</th><th>Min</th><th>Max</th><th>Span</th></tr></thead><tbody>${rows}</tbody></table>
  <p class="muted">${note} The map shows positions only. Check the path in simulation.</p>`;
}

type Target = (point: number[], hint?: number[]) => void;
export class WorkspaceMap {
  private host = $("k-plot");
  private move?: () => void;
  private data?: Reach;
  constructor(
    private spec: Spec,
    private pose: Solution,
    private solve: Target,
    toggle: (visible: boolean) => void,
  ) {
    const cloud = $("w-cloud");
    toggle(true);
    cloud.onclick = () => {
      const enabled = cloud.getAttribute("aria-pressed") !== "true";
      cloud.setAttribute("aria-pressed", String(enabled));
      toggle(enabled);
    };
    $("w-plane").onchange = () => this.plot();
    reach(spec, pose.part).then(
      (data) => {
        if (!this.host.isConnected) return;
        this.data = data;
        const plane = data.mode === "plane";
        input("w-plane").disabled = plane;
        $("w-key").innerHTML =
          `<span class="w-ok">${plane ? "Reachable" : `${data.samples.length.toLocaleString()} samples`}</span>${plane ? "" : '<span class="w-open">Unknown</span>'}<span class="w-out">${data.mode === "level" ? "Out at level" : "Out of reach"}</span>`;
        $("w-ranges").innerHTML = ranges(data, spec);
        $("w-ranges").hidden = false;
        this.plot();
      },
      () => {
        if (!this.host.isConnected) return;
        this.host.innerHTML =
          '<small class="warning">Workspace unavailable. Use the target fields to test a point.</small>';
      },
    );
  }
  outside(point: number[]) {
    return (
      this.data?.mode === "spatial" &&
      this.data.limits.some(
        (b) => Math.hypot(point[0] - b[0], point[1] - b[1], point[2] - b[2]) > b[3] + 1e-7,
      )
    );
  }

  update(pose: Solution, error: string) {
    this.pose = pose;
    this.move?.();
    set("w-result", error);
    $("w-result").className = pose.target && !pose.reached ? "warning" : "";
  }

  private plot() {
    const { samples, limits, outline, mode } = this.data!;
    const [u, v, h] = projections[input("w-plane").value as keyof typeof projections];
    const depth = "XYZ"[h];
    const plane = mode === "plane";
    const s = this.spec;
    const [left, right] = range(this.data!, u),
      [bottom, top] = range(this.data!, v);
    const cx = (left + right) / 2,
      cy = (bottom + top) / 2,
      w = right - left,
      height = top - bottom;
    const scale = Math.min(228 / w, 138 / height, 30000);
    const x = (p: number[]) => 171 + (p[u] - cx) * scale;
    const y = (p: number[]) => 85 - (p[v] - cy) * scale;
    const pair = (p: number[]) => `${x(p).toFixed(2)},${y(p).toFixed(2)}`;
    const label = (n: number) => String(+(n / lengthUnit(s)).toFixed(s.units === "in" ? 2 : 0));
    const box = 'x="40" y="6" width="262" height="158"';
    const inside = (a: number, b: number) => a >= 40 && a <= 302 && b >= 6 && b <= 164;

    // Outside any projected enclosing ball is impossible. A convex hull
    // would paint gaps between samples as reachable, so leave them unknown.
    let field = `<rect ${box} fill="#eff2f3"/>`;
    limits.forEach((ball, i) => {
      field = `<defs><clipPath id="w-bound-${i}"><circle cx="${x(ball)}" cy="${y(ball)}" r="${scale * ball[3]}"/></clipPath></defs><g clip-path="url(#w-bound-${i})">${field}</g>`;
    });
    if (plane)
      field = `<polygon points="${outline.map(pair).join(" ")}" fill="#cce9df" stroke="#087868" stroke-width="1.2"/>`;
    const grid = Array.from(
      { length: 5 },
      (_, i) => `M${40 + i * 65.5} 6v158 M40 ${6 + i * 39.5}h262`,
    ).join("");
    const dots = plane
      ? ""
      : `<path id="w-samples" d="${samples.map((p) => `M${pair(p)}h.02`).join("")}" stroke="#087868" opacity=".78" stroke-width="2.1" stroke-linecap="round"/>`;
    this.host.innerHTML = `<svg viewBox="0 0 310 187" role="img" aria-label="Tool workspace in ${s.units}, ${"XYZ"[u]} and ${"XYZ"[v]} axes">
      <rect ${box} fill="#ffe3dc"/>${field}
      <path d="${grid}" stroke="#365568" opacity=".2"/>
      ${dots}
      <g text-anchor="end">
        <text x="36" y="13">${label(cy + 79 / scale)}</text>
        <text x="36" y="89">+${"XYZ"[v]}</text>
        <text x="36" y="162">${label(cy - 79 / scale)}</text>
      </g>
      <text x="40" y="180">${label(cx - 131 / scale)}</text>
      <text x="171" y="180" text-anchor="middle">+${"XYZ"[u]} (${s.units})</text>
      <text x="302" y="180" text-anchor="end">${label(cx + 131 / scale)}</text>
      <g id="w-pointer"></g>
    </svg><small id="w-cursor"></small>`;
    const svg = this.host.querySelector("svg")!;
    const note = mode === "level" ? "Map selections restore a level platform. " : "";
    const hint = plane
      ? `Select a target at X = ${dim(samples[0][0], s)} ${s.units}.`
      : `Select a dot to use its depth. Gaps keep ${depth} fixed.`;
    set("w-info", `${hint} ${note}Collision and load limits untested.`);

    // Reposition the two markers on joint edits without rebuilding the samples.
    const read = (p: number[]) =>
      `X ${dim(p[0], s)}   Y ${dim(p[1], s)}   Z ${dim(p[2], s)} ${s.units}`;
    this.move = () => {
      const { point, target: t } = this.pose;
      const shown = t && inside(x(t), y(t));
      const visible = inside(x(point), y(point));
      $("w-pointer").innerHTML =
        `${shown && visible ? `<path d="M${pair(t)}L${pair(point)}" stroke="#b73e09" stroke-dasharray="3 2"/><circle cx="${x(t)}" cy="${y(t)}" r="8" fill="none" stroke="#b73e09" stroke-width="1.8"/>` : ""}${visible ? `<circle cx="${x(point)}" cy="${y(point)}" r="5" fill="#b73e09" stroke="white" stroke-width="1.5"/>` : ""}`;
      set(
        "w-cursor",
        t && !shown
          ? "Target outside plot"
          : !visible
            ? "Tool outside plot"
            : "Tool · " + read(point),
      );
    };
    this.move();
    const pick = (e: MouseEvent) => {
      const matrix = svg.getScreenCTM();
      if (!matrix) return;
      const p = new DOMPoint(e.clientX, e.clientY).matrixTransform(matrix.inverse());
      if (!inside(p.x, p.y)) return;
      const goal = this.pose.point.slice();
      goal[u] = cx + (p.x - 171) / scale;
      goal[v] = cy - (p.y - 85) / scale;
      let sample: number[] | undefined;
      let radius = 4;
      if (!plane && limits.every((b) => Math.hypot(b[u] - goal[u], b[v] - goal[v]) <= b[3])) {
        for (const row of samples) {
          const d = Math.hypot(x(row) - p.x, y(row) - p.y);
          if (d < radius) {
            radius = d;
            sample = row;
          }
        }
      }
      return {
        target: sample?.slice(0, 3) ?? goal,
        hint: mode === "level" ? Array(6).fill(0) : sample?.slice(3),
      };
    };
    svg.onpointermove = (e) => {
      const hit = pick(e);
      if (hit) set("w-cursor", "Target · " + read(hit.target));
      else this.move?.();
    };
    svg.onpointerleave = () => this.move?.();
    svg.onclick = (e) => {
      const hit = pick(e);
      if (hit) this.solve(hit.target, hit.hint);
    };
  }
}
