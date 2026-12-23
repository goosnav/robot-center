import * as T from "three";
import { $, button, input, num, set, show } from "./model";
import { bindView } from "./shell";
import { solid } from "./solid";
import { Viewport, applyPose, clearGroup } from "./viewport";
import { measure, family, type Preview, type Test } from "./effector-model";

export class Bench {
  private view = new Viewport();
  private parts: ReturnType<typeof solid>[] = [];
  private item?: ReturnType<typeof solid>;
  private model!: Preview;
  private test?: Test;
  private playing = false;
  private last = 0;
  private position = 0;
  private showPart = true;
  private dimensions = true;
  constructor() {
    const v = this.view;
    v.page = "design";
    v.camera.position.set(0.58, -1.2, 0.58);
    v.renderer.domElement.ariaLabel = "3D end effector";
    bindView({ view: v });
    v.onCamera = () => (input("camera").value = "orbit");
    v.onDesignDisplay = () => this.draw();
    v.onRender = () => this.annotate();
    $("e-visible").onclick = () => {
      this.showPart = !this.showPart;
      $("e-visible").setAttribute("aria-pressed", String(this.showPart));
      this.scrub(0);
    };
    $("e-measure").onclick = () => {
      this.dimensions = !this.dimensions;
      $("e-measure").setAttribute("aria-pressed", String(this.dimensions));
      this.annotate();
    };
    input("e-travel").oninput = () => this.scrub(+input("e-travel").value);
    $("e-reset").onclick = () => {
      if (this.model) this.load(this.model);
    };
    $("e-play").onclick = () => {
      if (!this.model) return;
      if (!this.test) this.scrub(this.position > 0 ? 0 : this.end());
      else {
        if (this.position >= this.end()) this.position = 0;
        this.playing = !this.playing;
        this.last = performance.now();
        this.draw();
      }
    };
    v.beforeRender = (time) => {
      if (!this.playing || !this.test) return;
      this.position = Math.min(this.end(), this.position + Math.max(0, time - this.last) / 1000);
      this.last = time;
      if (this.position >= this.end()) this.playing = false;
      this.draw();
    };
    document.addEventListener("keydown", (e) => {
      if (
        e.key === "f" &&
        !e.ctrlKey &&
        !e.metaKey &&
        !document.querySelector("dialog[open]") &&
        !(e.target as Element).matches("input,select,textarea")
      )
        v.fit();
    });
  }
  bindChart(t: Test) {
    const jump = (at: number) => {
      if (this.test !== t) this.load(this.model, t);
      this.scrub(at);
    };
    const chart = $("e-chart");
    chart.onclick = (ev) => {
      const b = chart.getBoundingClientRect();
      jump(((ev.clientX - b.left) / b.width) * t.frames.at(-1)!.time);
    };
    $("e-results")
      .querySelectorAll<HTMLButtonElement>("[data-seek]")
      .forEach(
        (b) =>
          (b.onclick = () =>
            jump(t.frames.find((f) => f.time >= Number(b.dataset.seek))?.time ?? this.end())),
      );
    this.cursor();
  }
  private cursor() {
    $("e-cursor")?.setAttribute(
      "transform",
      `translate(${this.test ? (this.position / this.end()) * 300 : 0} 0)`,
    );
  }
  private end() {
    if (this.test) return this.test.frames.at(-1)!.time;
    const e = this.model.spec;
    return this.showPart ? Math.max(0, Math.min(1, (e.opening - e.width) / (2 * e.stroke))) : 1;
  }
  private scrub(value: number) {
    this.playing = false;
    this.position = value;
    this.draw();
  }
  load(p: Preview, t?: Test) {
    const v = this.view,
      g = v.group,
      e = p.spec,
      r = p.report;
    const refit = this.test !== t || !this.model || this.model.spec.kind !== e.kind;
    this.model = p;
    this.test = t;
    this.position = 0;
    this.playing = !!t;
    this.last = performance.now();
    v.scaleUnit = e.units;
    clearGroup(g);
    this.parts = (t ?? p).geoms.map(solid);
    g.add(...this.parts);
    g.rotation.x = t ? 0 : -Math.PI / 2;
    const vacuum = e.kind === "vacuum";
    g.position.z = t ? 0 : r.tcp + (vacuum ? e.height : e.height / 2);
    this.item = undefined;
    if (!t) {
      const size = e.width / 2;
      this.item = solid(
        {
          name: "workpiece",
          body: "payload",
          type: e.object,
          size: e.object === "box" ? [size, size, e.height / 2] : [size, e.height / 2, 0],
          color: [0.07, 0.52, 0.54, 1],
        },
        -1,
      );
      this.item.position.y = r.tcp + (vacuum ? e.height / 2 : 0);
      this.item.rotation.x = Math.PI / 2;
      g.add(this.item);
    }
    set("e-stage", t ? "Transfer trial" : family[e.kind]);
    set(
      "e-meta",
      t
        ? t.success
          ? "Passed"
          : "Failed"
        : vacuum
          ? "External vacuum"
          : "1 drive · " + (e.kind === "parallel" ? 2 : 3) + " jaws",
    );
    input("e-travel").ariaLabel = t ? "Trial time" : "Jaw travel";
    input("e-travel").step = t ? ".001" : ".00001";
    show("e-motion", !vacuum);
    show("e-visible", !t);
    show("e-measure", !t);
    this.draw();
    const box = new T.Box3().setFromObject(g);
    if (t) box.max.z += 0.04;
    const prev = v.designBounds;
    v.designBounds = box;
    if (
      refit ||
      !prev ||
      Math.abs(box.getSize(new T.Vector3()).length() / prev.getSize(new T.Vector3()).length() - 1) >
        0.16
    )
      v.fit();
  }
  private draw() {
    if (!this.model) return;
    const v = this.view,
      { spec: e, report: r, frames } = this.model,
      t = this.test;
    const sample =
      t?.frames
        .slice()
        .reverse()
        .find((f) => f.time <= this.position) ?? t?.frames[0];
    const start = sample ?? frames[0];
    this.parts.forEach((mesh, i) => {
      applyPose(mesh, start.poses[i]);
      if (!t && frames[1])
        mesh.position.lerp(new T.Vector3().fromArray(frames[1].poses[i]), this.position);
      mesh.material.wireframe = v.wire;
      mesh.children[0].visible = !v.wire;
    });
    this.cursor();
    if (this.item) this.item.visible = this.showPart;
    if (t && sample) {
      const phase = t.phases
        .slice()
        .reverse()
        .find((p) => p.time <= sample.time)?.name;
      set("e-play", this.playing ? "Pause" : "Play");
      set("e-position", num(this.position, 2) + " s");
      $("d-readout").innerHTML =
        `<span>${phase}</span><span>${sample.pads} pads</span><span>${num(sample.gripN)} N</span><span>Lift ${measure(e, sample.lift)}</span>`;
    } else {
      set("e-play", this.position > 0 ? "Open" : "Close");
      set("e-position", measure(e, e.opening - 2 * e.stroke * this.position) + " gap");
      $("d-readout").innerHTML =
        `<span>Estimate</span><span>${num(r.kg * 1000)} g</span><span>$${num(r.cost, 2)}</span><span>${num(r.hold, 2)} N hold</span>`;
    }
    button("e-play").disabled = !this.end();
    input("e-travel").max = String(this.end());
    input("e-travel").value = String(this.position);
    v.renderPending = v.renderer.shadowMap.needsUpdate = true;
  }
  private annotate() {
    const overlay = $("d-overlay");
    overlay.replaceChildren();
    if (this.test || !this.model || !this.dimensions) return;
    const { spec: e, report: r } = this.model;
    const w = overlay.clientWidth,
      h = overlay.clientHeight;
    const project = (x: number, z: number) => {
      const p = new T.Vector3(x, 0, z).project(this.view.camera);
      return [((p.x + 1) * w) / 2, ((1 - p.y) * h) / 2];
    };
    const vacuum = e.kind === "vacuum";
    const span = vacuum ? e.cup : e.opening - 2 * e.stroke * this.position;
    const base = vacuum ? e.height : e.height / 2;
    const [a, b] = project(-span / 2, base),
      [c, d] = project(span / 2, base);
    const x = (a + c) / 2,
      y = Math.min(h - 16, Math.max(b, d) + Math.min(108, h * 0.21));
    if (Math.abs(c - a) > 20 && y > 24)
      overlay.innerHTML = `<path d="M${a} ${b}V${y + 6}M${c} ${d}V${y + 6}M${a} ${y}H${c}" stroke="#365568" fill="none"/><text x="${x}" y="${y}" fill="#244553">${vacuum || e.kind === "radial" ? "Ø " : ""}${measure(e, span)}</text>`;
    const [u, top] = project(0, base + r.tcp),
      [end, bottom] = project(0, base);
    const side = Math.min(w - 43, Math.max(a, c) + Math.min(110, w * 0.18));
    if (bottom - top > 54 && w > 460 && side > Math.max(a, c) + 50)
      overlay.insertAdjacentHTML(
        "beforeend",
        `<path d="M${u} ${top}H${side + 6}M${end} ${bottom}H${side + 6}M${side} ${top}V${bottom}" stroke="#365568" fill="none"/><text transform="translate(${side},${(top + bottom) / 2}) rotate(-90)" fill="#244553">TCP ${measure(e, r.tcp)}</text>`,
      );
  }
}
