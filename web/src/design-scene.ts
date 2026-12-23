import { solid } from "./solid";
import { ReachCloud } from "./design-workspace";
import * as T from "three";
import { $, clamp, html, input, num, set } from "./model";
import { Viewport, applyPose, clearGroup } from "./viewport";
import {
  dim,
  lengthUnit,
  readable,
  type Design,
  type Spec,
  type Frame,
  type Solution,
  type Parameter,
} from "./design-model";

const vec = (v: number[]) => new T.Vector3().fromArray(v);
const ink = "#365568",
  driven = "#b73e09",
  passive = "#05679d";
type Tool = { key: Parameter; label: string; origin: T.Vector3; axis: T.Vector3 };
type XY = { x: number; y: number };
export const layers = [
  "Dimensions",
  "Joints",
  "Motion paths",
  "Balance",
  "Foot contact",
  "Torque",
  "Clearance",
  "Power",
  "Structure",
  "Workspace",
  "Exploded",
  "Electronics",
  "None",
] as const;
type Layer = (typeof layers)[number];

function hull(pts: XY[]) {
  const sorted = pts.sort((a, b) => a.x - b.x || a.y - b.y);
  function chain(xs: XY[]) {
    const out: XY[] = [];
    for (const c of xs) {
      while (out.length > 1) {
        const a = out[out.length - 2],
          b = out[out.length - 1];
        if ((b.x - a.x) * (c.y - a.y) > (b.y - a.y) * (c.x - a.x)) break;
        out.pop();
      }
      out.push(c);
    }
    out.pop();
    return out;
  }
  return chain(sorted).concat(chain(sorted.reverse()));
}
function marker(p: XY, r: number, color: string) {
  return `<circle cx="${p.x}" cy="${p.y}" r="${r}" fill="${color}" stroke="#fff" stroke-width="1.2"/>`;
}
function line(a: XY, b: XY, color = ink) {
  return `<path d="M${a.x} ${a.y} L${b.x} ${b.y}" stroke="${color}" fill="none"/>`;
}
function caption(p: XY, value: string, color = ink) {
  return `<text x="${p.x}" y="${p.y}" fill="${color}">${html(value)}</text>`;
}

class Assembly {
  group = new T.Group();
  origin = new T.Vector3();
  clouds = new Map<string, ReachCloud>();
  parts: T.Mesh<T.BufferGeometry, T.MeshStandardMaterial>[] = [];
  frame: Frame;
  bounds = new T.Box3();
  selected = -1;
  constructor(public model: Design) {
    this.frame = model.frames[0];
    model.geoms.forEach((g, i) => {
      const part = solid(g, i);
      this.group.add(part);
      this.parts.push(part);
      applyPose(part, this.frame.poses[i]);
      if (!["world", "payload"].includes(g.body)) this.bounds.expandByObject(part);
    });
    if (this.bounds.isEmpty()) this.bounds.setFromObject(this.group);
  }
  draw(time: number, layer: Layer, wire: boolean, isolate: string) {
    const frames = this.model.frames;
    const i = frames.findIndex((f) => f.time > time + 1e-7);
    this.frame = frames[i < 0 ? frames.length - 1 : Math.max(0, i - 1)];
    const center = this.bounds.getCenter(new T.Vector3());
    this.parts.forEach((part, i) => {
      const g = this.model.geoms[i];
      applyPose(part, this.frame.poses[i]);
      const split = layer === "Exploded";
      if (split && g.body !== "world") {
        part.position.sub(center).multiplyScalar(1.75).add(center);
        if (g.name === "sbc" || g.name === "power") {
          part.position.z += this.model.spec.height * (g.name === "sbc" ? 2.2 : 1.15);
        }
      }
      if (g.name === "chassis") {
        part.material.opacity = split || layer === "Electronics" ? 0.2 : g.color[3];
        const transparent = part.material.opacity < 1;
        if (part.material.transparent !== transparent) {
          part.material.transparent = transparent;
          part.material.needsUpdate = true;
        }
        part.material.depthWrite = !part.material.transparent;
        part.castShadow = !part.material.transparent;
      }
      part.material.wireframe = wire;
      part.children[0].visible = !wire;
      part.material.emissive.setHex(this.selected === i ? 0xad4900 : 0);
      part.visible = !isolate || g.body.startsWith(isolate) || g.name.startsWith(isolate);
    });
  }
}
export class DesignScene {
  assemblies: Assembly[] = [];
  layer: Layer = "Dimensions";
  time = 0;
  solution?: Solution;
  private showCloud = true;
  edit = false;
  isolate = "";
  private handles: Tool[] = [];
  private drag?: { tool: Tool; x: number; y: number; delta: XY; value: number; target: Element };
  private canvas: HTMLCanvasElement;
  private down?: XY;
  private abort = new AbortController();
  constructor(
    private v: Viewport,
    private modify: (key: Parameter, value: number) => void,
    private inspect: (index: number) => void,
  ) {
    this.canvas = v.renderer.domElement;
    v.group.visible = false;
    v.onRender = () => this.annotate();
    $("viewport").insertAdjacentHTML(
      "beforeend",
      '<svg id="d-overlay"></svg><div id="d-caption"></div>',
    );
    const { signal } = this.abort;
    this.canvas.addEventListener("pointerdown", (e) => (this.down = { x: e.clientX, y: e.clientY }), {
      signal,
    });
    this.canvas.addEventListener(
      "pointerup",
      (e) => {
        if (
          !this.down ||
          Math.hypot(e.clientX - this.down.x, e.clientY - this.down.y) > 4 ||
          !this.assemblies.length
        )
          return;
        const box = this.canvas.getBoundingClientRect(),
          ray = new T.Raycaster();
        ray.setFromCamera(
          new T.Vector2(
            ((e.clientX - box.x) / box.width) * 2 - 1,
            1 - ((e.clientY - box.y) / box.height) * 2,
          ),
          v.camera,
        );
        const hit = ray.intersectObjects(
          this.assemblies[0].parts.filter(
            (p) => p.visible && !(p.name === "chassis" && this.layer === "Electronics"),
          ),
          false,
        )[0];
        this.inspect(hit?.object.userData.i ?? -1);
      },
      { signal },
    );
    this.bindDrag();
  }
  private bindDrag() {
    const svg = $("d-overlay");
    svg.onpointerdown = (e) => {
      const el = (e.target as Element).closest<SVGElement>("[data-handle]");
      if (!el) return;
      const tool = this.handles[Number(el.dataset.handle)],
        a = this.project(tool.origin),
        b = this.project(tool.axis.clone().add(tool.origin));
      if (Math.hypot(b.x - a.x, b.y - a.y) < 5) return;
      svg.setPointerCapture(e.pointerId);
      this.drag = {
        tool,
        x: e.clientX,
        y: e.clientY,
        delta: { x: b.x - a.x, y: b.y - a.y },
        value: this.assemblies[0].model.spec[tool.key],
        target: el,
      };
    };
    svg.onpointermove = (e) => {
      if (!this.drag) return;
      const { x, y, delta, tool, target } = this.drag,
        s = this.assemblies[0].model.spec;
      const step =
        ((e.clientX - x) * delta.x + (e.clientY - y) * delta.y) / (delta.x ** 2 + delta.y ** 2);
      this.drag.value = +Math.max(0.001, s[tool.key] + step).toFixed(5);
      const d = this.drag.value - s[tool.key];
      target.setAttribute("transform", `translate(${d * delta.x} ${d * delta.y})`);
      target.querySelector("text")!.textContent =
        tool.label + " " + dim(this.drag.value, s) + " " + s.units;
    };
    svg.onpointercancel = () => {
      this.drag = undefined;
      this.annotate();
    };
    svg.onpointerup = () => {
      if (!this.drag) return;
      const { tool, value } = this.drag;
      this.drag = undefined;
      if (value !== this.assemblies[0].model.spec[tool.key]) this.modify(tool.key, value);
      this.annotate();
    };
  }
  private reset() {
    for (const a of this.assemblies) {
      for (const cloud of a.clouds.values()) cloud.dispose();
      this.v.scene.remove(a.group);
      clearGroup(a.group);
    }
    this.assemblies = [];
    this.drag = undefined;
    this.v.designBounds = undefined;
  }
  close() {
    this.reset();
    this.v.onRender = undefined;
    this.v.group.visible = true;
    $("viewport").classList.remove("d-stale");
    this.v.scaleUnit = "mm";
    this.abort.abort();
    $("d-overlay").remove();
    $("d-caption").remove();
  }
  load(models: Design[], fit = true) {
    const stewart = (s?: Spec) => s?.armType === "parallel" && s.armMotors === 6;
    const prior = stewart(this.assemblies[0]?.model.spec);
    const front = stewart(models[0].spec) && models.length === 1;
    if (front !== prior && input("camera").value === "orbit") {
      this.v.camera.position
        .copy(this.v.controls.target)
        .add(front ? new T.Vector3(-1.3, 0.76, 0.6) : new T.Vector3(0.8, -1.3, 0.65));
    }
    this.reset();
    this.time = 0;
    this.isolate = "";
    this.assemblies = models.map((m) => new Assembly(m));
    const sep =
      models.length > 1
        ? Math.max(...this.assemblies.map((a) => a.bounds.getSize(new T.Vector3()).length())) * 0.55
        : 0;
    const box = new T.Box3();
    this.assemblies.forEach((a, i) => {
      a.group.position.copy(new T.Vector3(1, 0.78, 0).normalize().multiplyScalar((i ? 1 : -1) * sep));
      a.origin.copy(a.group.position);
      box.union(a.bounds.clone().translate(a.group.position));
      this.v.scene.add(a.group);
    });
    this.v.designBounds = box.expandByScalar(box.getSize(new T.Vector3()).length() * 0.045);
    if (fit) this.v.fit();
    this.draw(0);
  }
  toggleWorkspace(show: boolean) {
    this.showCloud = show;
    if (this.solution) this.draw();
  }
  private workspace(a: Assembly) {
    // The chassis pose keeps each workspace attached during replay and comparison.
    const m = a.model;
    const base = m.geoms.findIndex((g) => g.name === "chassis");
    if (base < 0) return false;
    let changed = false;
    for (let i = 1; i <= m.spec.arms; i++) {
      const part = "arm" + i;
      const enabled = this.solution
        ? this.showCloud && this.solution.part === part
        : this.layer === "Workspace";
      let cloud = a.clouds.get(part);
      if (!cloud && !enabled) continue;
      if (!cloud) {
        cloud = new ReachCloud(m.spec, part, () => {
          this.draw();
        });
        a.clouds.set(part, cloud);
        a.group.add(cloud);
      }
      const visible = enabled && !!cloud.geometry.getAttribute("position");
      if (cloud.visible !== visible) changed = true;
      cloud.visible = visible;
      if (visible) applyPose(cloud, a.frame.poses[base]);
    }
    return changed;
  }
  draw(t = this.time) {
    this.time = t;
    let cloudChanged = false;
    for (const a of this.assemblies) {
      a.draw(t, this.layer, this.v.wire, this.isolate);
      if (a.model.spec.arms && this.workspace(a)) cloudChanged = true;
      if (this.solution) {
        a.model.geoms.forEach((g, i) => {
          if (g.body === "world" || g.body === "payload") a.parts[i].visible = false;
        });
      }
      if (this.assemblies.length > 1) {
        // Track each base independently so quicker designs stay in view.
        const k = a.model.geoms.findIndex((g) => g.name === "chassis");
        const delta = vec(a.frame.poses[k]).sub(vec(a.model.frames[0].poses[k]));
        delta.z = 0;
        a.group.position.copy(a.origin).sub(delta);
      }
    }
    const a = this.assemblies[0];
    if (!a) return;
    const { frame: f, model: m } = a;
    if (cloudChanged) this.frameParts();
    const base = m.geoms.findIndex((g) => g.name === "chassis");
    if (base >= 0) {
      // Keep the moving feet inside the directional light's shadow volume.
      const focus = this.assemblies.length === 1 ? vec(f.poses[base]) : new T.Vector3();
      this.v.sun.position.set(1.6, 1.2, 3).add(focus);
      this.v.sun.target.position.copy(focus);
      const [, , , w, x, y, z] = f.poses[base];
      this.v.yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
      if (m.result && this.assemblies.length === 1 && this.v.follow) {
        const center = this.v.designBounds!.getCenter(new T.Vector3());
        const delta = vec(f.poses[base])
          .sub(vec(m.frames[0].poses[base]))
          .add(center)
          .sub(this.v.controls.target);
        delta.z = 0;
        this.v.camera.position.add(delta);
        this.v.controls.target.add(delta);
        this.v.controls.update();
      }
    }
    this.v.renderer.shadowMap.needsUpdate = true;
    this.v.renderPending = true;
  }
  selectedMechanism() {
    const a = this.assemblies[0];
    const name = this.isolate || a?.model.geoms[a.selected]?.name || "";
    const id = name.match(/^(leg|arm)([0-9]+)_/);
    if (id) return id[1] === "arm" ? "arm" + (Number(id[2]) + 1) : "leg" + id[2];
    if (/^(left|right)_/.test(name)) return "drive";
  }
  pose(solution: Solution, isolate: boolean, fit: boolean) {
    this.solution = solution;
    const a = this.assemblies[0];
    const part = solution.part;
    this.isolate =
      isolate && part !== "drive"
        ? (part.startsWith("arm") ? "arm" + (Number(part.slice(3)) - 1) : part) + "_"
        : "";
    a.model.frames = [solution.frame];
    a.selected = -1;
    this.draw(0);
    if (fit) this.frameParts();
  }
  frameParts() {
    const box = new T.Box3();
    for (const a of this.assemblies) {
      a.group.updateMatrixWorld(true);
      for (const cloud of a.clouds.values()) if (cloud.visible) box.expandByObject(cloud);
      a.parts.forEach((p, i) => {
        if (p.visible && a.model.geoms[i].body !== "world") box.expandByObject(p);
      });
    }
    if (!box.isEmpty()) {
      this.v.designBounds = box.expandByScalar(box.getSize(new T.Vector3()).length() * 0.045);
      this.v.fit();
    }
  }
  private project(v: T.Vector3) {
    const p = v.clone().project(this.v.camera);
    return {
      x: (p.x + 1) * 0.5 * this.canvas.clientWidth,
      y: (1 - p.y) * 0.5 * this.canvas.clientHeight,
    };
  }
  private dimensions(a: Assembly) {
    const { model: m, bounds } = a,
      s = m.spec;
    const center = bounds.getCenter(new T.Vector3()),
      size = vec(m.report.dimensions);
    const point = (x: number, y: number, z: number) =>
      this.project(new T.Vector3(x, y, z).multiply(size).add(center));
    const out: string[] = [];
    const p = point(0.5, -0.5, -0.5),
      q = point(-0.5, -0.5, -0.5);
    const dimension = (a: XY, b: XY, d: number, x: number, y: number) => {
      if (Math.hypot(a.x - b.x, a.y - b.y) < 35) return;
      const start = { x: a.x + x, y: a.y + y },
        end = { x: b.x + x, y: b.y + y };
      out.push(
        line(a, start),
        line(b, end),
        line(start, end),
        marker(start, 2.5, ink),
        marker(end, 2.5, ink),
        caption({ x: (start.x + end.x) / 2, y: (start.y + end.y) / 2 }, dim(d, s) + " " + s.units),
      );
    };
    dimension(q, p, size.x, -12, 18);
    dimension(p, point(0.5, 0.5, -0.5), size.y, 12, 18);
    dimension(point(-0.5, -0.5, 0.5), q, size.z, -20, 0);
    return out.join("");
  }
  private editPoints(a: Assembly) {
    const { spec: s, joints, geoms } = a.model,
      f = a.frame;
    const j = (id: string) => joints.findIndex((j) => j.name === id);
    const g = (id: string) => geoms.findIndex((g) => g.name === id);
    const base = geoms.findIndex((g) => g.name === "chassis");
    if (base < 0) return "";
    const c = vec(f.poses[base]);
    this.handles = [];
    const add = (key: Parameter, label: string, origin: T.Vector3, x: number, y: number, z: number) =>
      this.handles.push({ key, label, origin, axis: new T.Vector3(x, y, z) });
    add("length", "Length", c.clone().add(new T.Vector3(s.length / 2, 0, 0)), 0.5, 0, 0);
    add("width", "Width", c.clone().add(new T.Vector3(0, s.width / 2, 0)), 0, 0.5, 0);
    add("height", "Height", c.clone().add(new T.Vector3(0, 0, s.height / 2)), 0, 0, 0.5);
    if (j("leg2_front_hip") >= 0) {
      const hip = vec(f.joints[j("leg2_front_hip")]);
      const knee = vec(f.joints[j("leg2_front_knee")]);
      const axis = knee.clone().sub(hip).normalize();
      add("upper", "Upper", knee, axis.x, 0, axis.z);
      add("crank", "Half-spacing", hip, 1, 0, 0);
    }
    if (j("leg2_rocker") >= 0) add("upper", "Upper", vec(f.joints[j("leg2_rocker")]), -0.5, 0, 0);
    if (j("leg2_knee") >= 0 && j("leg2_hip") >= 0) {
      const p = vec(f.joints[j("leg2_knee")]);
      const axis = p.clone().sub(vec(f.joints[j("leg2_hip")]));
      if (s.linkage !== "spider") axis.y = 0;
      axis.normalize();
      if (s.linkage === "rrr" || s.linkage === "spider" || s.linkage === "morph")
        add("upper", "Upper", p, axis.x, axis.y, axis.z);
      else add("crank", "Crank", p, axis.x, 0, axis.z);
    }
    if (g("leg2_sole") >= 0) add("lower", "Lower", vec(f.poses[g("leg2_sole")]), 0, 0, -1);
    if (s.base === "wheels" || s.base === "tracks")
      add("radius", "Radius", new T.Vector3(0, -s.width / 2, s.radius), 0, 0, 1);
    if (s.arms)
      add("reach", "Reach", c.clone().add(new T.Vector3(0, s.reach, s.height / 2)), 0, 1, 0);
    const taken: XY[] = [];
    return this.handles
      .map(({ origin, key, label, axis }, i) => {
        const p = this.project(origin),
          b = this.project(origin.clone().add(axis));
        if (Math.hypot(b.x - p.x, b.y - p.y) < 5) return "";
        const dx = p.x < this.canvas.clientWidth / 2 ? -1 : 1;
        const q = {
          x: clamp(p.x + dx * 80, 55, this.canvas.clientWidth - 55),
          y: clamp(p.y + (b.y > p.y ? 28 : -28), 18, this.canvas.clientHeight - 24),
        };
        for (
          let k = 0;
          k < 8 && taken.some((t) => Math.abs(t.x - q.x) < 105 && Math.abs(t.y - q.y) < 24);
          k++
        )
          q.y += k % 2 === 0 ? 26 * (k + 1) : -26 * (k + 1);
        taken.push(q);
        return `<g data-handle="${i}"><title>Drag ${label.toLowerCase()} along the axis</title>${line(p, q)}${marker(p, 5, driven)}<circle cx="${p.x}" cy="${p.y}" r="12" fill="transparent"/><rect x="${q.x - 50}" y="${q.y - 10}" width="100" height="20" fill="#fff" stroke="${ink}"/>${caption(q, label + " " + dim(s[key], s) + " " + s.units)}</g>`;
      })
      .join("");
  }
  private annotate() {
    if (this.drag) return;
    const out: string[] = [];
    this.assemblies.forEach((a, i) => {
      const { frame: f, model: m } = a,
        s = m.spec;
      const project = (p: number[]) => this.project(vec(p).add(a.group.position));
      if (this.assemblies.length > 1) {
        const p = this.project(a.bounds.getCenter(new T.Vector3()).add(a.origin));
        out.push(caption({ x: p.x, y: 20 }, (i ? "B" : "A") + " · " + s.name.slice(0, 26)));
      }
      if (this.layer === "Dimensions" && this.assemblies.length === 1 && !m.result)
        out.push(this.edit && !m.result ? this.editPoints(a) : this.dimensions(a));
      if (this.layer === "Joints" || this.layer === "Torque") {
        m.joints.forEach((j, n) => {
          if (this.isolate && !j.name.startsWith(this.isolate)) return;
          const p = project(f.joints[n] || j.xyz);
          if (this.layer === "Joints")
            out.push(marker(p, j.powered ? 6 : 4, j.powered ? driven : passive));
          else if (j.powered) {
            const torque = Math.abs(f.torques[j.actuator] ?? 0);
            out.push(
              marker(p, 4 + clamp(torque / (m.report.peakTorque || 1), 0, 1) * 10, driven),
              caption({ x: p.x, y: p.y - 20 }, num(torque, 2) + " N·m", driven),
            );
          }
        });
      }
      if (this.layer === "Motion paths") {
        m.geoms.forEach((g, k) => {
          if (
            !/sole|wheel|payload|grip|claw|tool|finger|roller|tire/.test(g.name) ||
            !a.parts[k].visible
          )
            return;
          const points = m.frames
            .filter((f) => f.time <= this.time)
            .map((f) => project(f.poses[k]))
            .map((p) => p.x + "," + p.y);
          out.push(
            `<polyline points="${points.join(" ")}" fill="none" stroke="${i ? driven : passive}" stroke-width="1.6"/>`,
          );
        });
      }
      if (this.layer === "Exploded" || this.layer === "Electronics") {
        for (const p of a.parts)
          if (p.visible && ["sbc", "power"].includes(p.name)) {
            const loc = this.project(p.position.clone().add(a.group.position));
            out.push(caption(loc, p.name === "sbc" ? "Computer" : "Power"));
          }
      }
      if (this.layer === "Foot contact" && m.result?.footfalls) {
        const data = m.result.footfalls;
        const mask = data.masks[Math.round(f.time / data.dt) - 1] ?? 0;
        m.geoms.forEach((g, k) => {
          const match = g.name.match(/^leg(\d+)_sole$/);
          if (!match) return;
          const n = Number(match[1]) - 1;
          const p = project(f.poses[k]);
          const on = Boolean(mask & (1 << n));
          const color = on ? "#1746c7" : "#647382";
          out.push(
            `<circle cx="${p.x}" cy="${p.y}" r="8" stroke="white" stroke-width="4" fill="none"/><circle cx="${p.x}" cy="${p.y}" r="8" stroke="${color}" stroke-width="2" fill="${on ? color : "none"}"/>`,
            caption({ x: p.x, y: p.y + 19 }, (n % 2 ? "R" : "L") + (1 + Math.floor(n / 2)), color),
          );
        });
      }
      if (this.layer === "Balance") {
        const points = (f.support ?? f.contacts.filter((p) => Math.abs(p[2]) < 0.004)).map(project);
        out.push(
          `<polygon points="${hull(points)
            .map((p) => p.x + "," + p.y)
            .join(" ")}" fill="#17887233" stroke="#006254"/>`,
        );
        points.forEach((p) => out.push(marker(p, 3, passive)));
        const p = project(f.com),
          ground = project([f.com[0], f.com[1], 0]);
        out.push(
          line(p, ground),
          marker(ground, 4, ink),
          marker(p, 6, driven),
          caption({ x: p.x, y: p.y - 18 }, "Center of mass"),
        );
      }
      const base = m.geoms.findIndex((g) => g.name === "chassis");
      if (base < 0) return;
      const pose = f.poses[base];
      const rotation = (p: number[]) => new T.Quaternion(p[4], p[5], p[6], p[3]);
      if (this.solution) {
        const { part, trace, chain, target, point } = this.solution;
        const drive = part === "drive";
        const local = (p: number[]) =>
          project([p[0] + pose[0], p[1] + pose[1], p[2] + (drive ? 0.001 : pose[2])]);
        const path = (pts: number[][], color: string, width: number) =>
          `<polyline points="${pts
            .map((p) => {
              const a = local(p);
              return a.x + "," + a.y;
            })
            .join(" ")}" stroke="${color}" stroke-width="${width}" fill="none"/>`;
        out.push(path(trace, "#ffffffb0", 4), path(trace, passive, 1.8));
        if (chain.length) {
          out.push(path(chain, "#fff9", 4), path(chain, ink, 1.5));
          for (const p of chain.slice(0, -1)) out.push(marker(local(p), 3.5, ink));
        }
        const p = local(drive ? trace.at(-1)! : point);
        out.push(marker(p, 6, driven));
        if (target && !drive) {
          const t = local(target);
          out.push(
            line(p, t, driven),
            `<circle cx="${t.x}" cy="${t.y}" r="9" stroke="${driven}" stroke-width="2" fill="none"/>`,
          );
        }
      }
      if (this.layer === "Workspace") {
        // Sweep feet in the moving base frame, then map them into the current pose.
        const q = rotation(pose),
          center = vec(pose);
        m.geoms.forEach((g, k) => {
          if (!/sole/.test(g.name) || !a.parts[k].visible) return;
          const trace = m.frames.map((frame) => {
            const b = frame.poses[base];
            return vec(frame.poses[k])
              .sub(vec(b))
              .applyQuaternion(rotation(b).invert())
              .applyQuaternion(q)
              .add(center);
          });
          const points = trace.map((v) => project(v.toArray()));
          if (points.length > 1) {
            const h = hull([...points]);
            out.push(
              `<polygon points="${h.map((p) => p.x + "," + p.y).join(" ")}" fill="#05679d18" stroke="${passive}" stroke-dasharray="4 2"/>`,
            );
            out.push(
              `<polyline points="${points.map((p) => p.x + "," + p.y).join(" ")}" stroke="${driven}" stroke-width="1.5" fill="none"/>`,
            );
          }
          out.push(marker(project(f.poses[k]), 4, driven));
        });
      }
      if (this.layer === "Clearance") {
        const q = rotation(pose),
          c = vec(pose);
        const corners = [] as T.Vector3[];
        for (const x of [-1, 1])
          for (const y of [-1, 1])
            for (const z of [-1, 1])
              corners.push(
                new T.Vector3((x * s.length) / 2, (y * s.width) / 2, (z * s.height) / 2)
                  .applyQuaternion(q)
                  .add(c),
              );
        const low = corners.sort((a, b) => a.z - b.z)[0],
          p = project(low.toArray()),
          b = project([low.x, low.y, 0]);
        out.push(
          line(p, b, driven),
          marker(b, 4, passive),
          marker(p, 4, driven),
          caption({ x: b.x, y: b.y + 17 }, dim(low.z, s) + " " + s.units),
        );
      }
      if (this.layer === "Structure") {
        const scored = m.geoms
          .map((g, k) => ({ g, k }))
          .filter(({ g, k }) => g.type === "capsule" && a.parts[k].visible)
          .sort((a, b) => b.g.size[1] - a.g.size[1]);
        if (scored.length) {
          const { g, k } = scored[0],
            p = f.poses[k],
            axis = new T.Vector3(0, 0, g.size[1]).applyQuaternion(rotation(p)),
            mid = vec(p);
          const u = project(mid.clone().add(axis).toArray()),
            v = project(mid.clone().sub(axis).toArray());
          out.push(
            line(u, v, driven),
            marker(u, 4, driven),
            marker(v, 4, driven),
            caption({ x: u.x, y: u.y - 14 }, "Ø " + dim(m.report.section, s) + " " + s.units),
          );
        }
      }
      if (this.layer === "Power") {
        const width = this.canvas.clientWidth / this.assemblies.length - 30,
          x = i * (width + 30) + 15,
          y = this.canvas.clientHeight - 42;
        const peak = Math.max(...m.frames.map((f) => f.watts), 0.001),
          end = m.frames.at(-1)!.time || 1;
        const pts = m.frames
          .map((v) => x + (width * v.time) / end + "," + (y - (36 * v.watts) / peak))
          .join(" ");
        out.push(
          `<rect x="${x}" y="${y - 52}" width="${width}" height="58" fill="#ffffffcc" stroke="#c3c8c8"/><polyline points="${pts}" fill="none" stroke="${passive}" stroke-width="1.6"/>`,
          marker({ x: x + (width * f.time) / end, y: y - (36 * f.watts) / peak }, 4, driven),
          caption({ x: x + width / 2, y: y - 39 }, num(f.watts, 2) + " W"),
        );
      }
    });
    $("d-overlay").innerHTML = out.join("");
    const a = this.assemblies[0];
    if (!a) return;
    const { frame: f, model: m } = a,
      r = m.report,
      s = m.spec;
    const labels: Partial<Record<Layer, string>> = {
      Dimensions: m.result
        ? "Swept dimensions · " + r.dimensions.map((d) => dim(d, s)).join(" × ") + " " + s.units
        : "",
      "Foot contact": m.result?.footfalls
        ? "Blue · planted    Open · unloaded"
        : "Simulate a legged concept to inspect its contacts",
      Joints: "Orange · powered    Blue · passive",
      Clearance: "Chassis to floor",
      Workspace: s.arms
        ? Array.from(a.clouds.values()).some((c) => c.failed)
          ? "Tool workspace unavailable"
          : "Green · Tool positions at sampled joint settings" +
            (s.armType === "parallel" && s.armMotors === 6 ? " · Level platform" : "") +
            " · No contact checks"
        : m.result
          ? "Sampled foot travel in the chassis frame"
          : "Simulate to trace the working area",
      Power: m.result ? "Estimated electrical input over time" : "Estimated steady input",
      Torque: "Drive torque · " + num(f.watts) + " W input",
      Balance:
        "Floor contacts · " + (f.support ?? f.contacts.filter((p) => Math.abs(p[2]) < 0.004)).length,
      Structure:
        "Estimated · " +
        num(r.stress, 2) +
        " MPa  /  " +
        num(r.margin, 2) +
        "× margin  /  " +
        dim(r.section, s) +
        " " +
        s.units +
        " section",
      Exploded: "Exploded view · 1.75× spacing",
      Electronics: r.layout?.fits ? "Component envelopes" : "No layout fits this enclosure",
      "Motion paths": m.result ? "Contact and tool paths" : "Run the simulation to trace paths",
    };
    const selected = m.geoms[a.selected];
    set(
      "d-caption",
      selected
        ? readable(selected.name) +
            " · " +
            selected.size
              .filter((v) => v > 0)
              .map((v) => num((2 * v) / lengthUnit(s), 2))
              .join(" × ") +
            " " +
            s.units
        : this.solution
          ? this.solution.parts[this.solution.part] +
            " · " +
            (this.solution.part === "drive" ? "1 s path" : this.solution.endpoint) +
            (a.clouds.get(this.solution.part)?.visible
              ? " · Green samples" +
                (s.armType === "parallel" && s.armMotors === 6 ? " at level" : "")
              : "")
          : (labels[this.layer] ?? ""),
    );
    if (input("d-tick")) set("d-tick", num(f.time, 2) + " s");
    set("d-watts", num(f.watts) + " W");
  }
}
