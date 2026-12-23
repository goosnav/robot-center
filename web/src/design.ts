import type { App } from "./main";
import {
  $,
  input,
  button,
  set,
  show,
  html,
  num,
  icon,
  clamp,
  storage,
  download,
  request,
  type World,
} from "./model";
import { dialog, closeDialog, nameDialog } from "./shell";
import {
  degrees,
  lengthUnit,
  dim,
  money,
  pct,
  readable,
  scale,
  tabs,
  type Category,
  type Library,
  type Budget,
  type Design,
  type Study,
  type Spec,
  type Parameter,
  type Tab,
  type Candidate,
} from "./design-model";
import { mechanism, profile, testsFor, taskName } from "./design-discovery";
import { changeJoint, jointControls } from "./design-joints";
import { parseBrief } from "./design-brief";
import { downloadParts, partsPanel } from "./design-bom";
import { Kinematics } from "./design-analysis";
import { DesignScene, layers } from "./design-scene";
import {
  candidateLabel,
  changedEngine,
  candidates,
  catalogScale,
  comparison,
  componentDetails,
  dimensions,
  explore,
  exportPanel,
  fact,
  jointInfo,
  limits,
  motion,
  options,
  makePresets,
  progress,
  requirements,
  summary,
} from "./design-panels";
import {
  legTypes,
  catalog,
  labelFor,
  firstConcept,
  chooseTask,
  articulated,
  tuned,
} from "./design-types";
import { contacts, schedule } from "./design-gait";
import "./design.css";
import { attach, drives as toolDrives } from "./effector-model";

const tabName = (tab: Tab) =>
  tab === "Requirements"
    ? "Robot type"
    : tab === "Design"
      ? "Geometry"
      : tab === "Explore"
        ? "Evolve"
        : tab;

function read<T>(key: string, fallback: T): T {
  try {
    return JSON.parse(storage("design-" + key) ?? "null") ?? fallback;
  } catch {
    return fallback;
  }
}
const shortName = (s: string) => s.replace(/[^a-z0-9-]/gi, "-").slice(0, 80) || "concept";
const showAngle = (v: number, slide: boolean, s: Spec) =>
  slide ? dim(v, s) + " " + s.units : num(v / degrees, 1) + "°";

export class Designer {
  private scene!: DesignScene;
  private analysis?: Kinematics;
  private tab: Tab = "Requirements";
  private lib?: Library;
  private spec!: Spec;
  private presets!: ReturnType<typeof makePresets>;
  private result?: Design;
  private study?: Study;
  private pair: string[] = [];
  private condition = 0;
  private replayTask = "";
  private tests: Record<string, string[]> = {};
  private jump?: number;
  private get taskList() {
    return this.tests[this.spec.task + this.spec.base] ?? testsFor(this.spec);
  }
  private get jumpHeight() {
    return this.jump ?? (this.spec.task === "jump" ? this.spec.distance : 0.00635);
  }
  private undo: Spec[] = [];
  private world!: World;
  private playback = 0;
  private rate = 1;
  private token = 0;
  private round = 0;
  private poll = 0;
  private requestId = 0;
  private watching = "";
  private budget: Budget = read("budget-v2", {
    seconds: 30,
    seed: 42,
    workers: 4,
    discovery: "discover",
    learning: false,
  });
  constructor(private app: Pick<App, "view" | "status" | "world" | "error">) {}
  private fail(e: unknown) {
    this.app.error(e);
    this.app.status("Check the current design");
  }
  async start() {
    const session = ++this.token;
    this.world = structuredClone(this.app.world);
    this.scene = new DesignScene(
      this.app.view,
      (k, v) => this.edit((s) => (s[k] = clamp(v, ...limits[k]))),
      (i) => this.inspect(i),
    );

    set("identity", "Robot Designer");
    this.app.status("Loading components…");
    set("deskname", "Configuration");

    $("design-help").insertAdjacentHTML(
      "beforebegin",
      `<div id="d-actions" class="actions">
      <button id="d-open" aria-label="Open concept" title="Open concept or import JSON">${icon("folder-open")}<span>Open</span></button>
      <button id="d-save" aria-label="Save concept" title="Save a local snapshot">${icon("save")}<span>Save</span></button>
      <button id="d-undo" title="Undo last design change" aria-label="Undo">${icon("back")}</button>
      <select id="d-units" aria-label="Length units"><option value="in">in</option><option value="mm">mm</option></select></div>`,
    );
    $("work").insertAdjacentHTML(
      "beforebegin",
      `<nav id="d-nav" class="toolbar" aria-label="Robot designer">
    ${tabs.map((label) => `<button data-tab="${label}">${label === "Explore" ? icon("train") : label === "BOM" ? icon("build") : ""}${tabName(label)}</button>`).join("")}
    <select id="d-tabs" aria-label="Designer view">${tabs.map((label) => `<option value="${label}">${tabName(label)}</option>`).join("")}</select>
    <span class="spacer"></span>
    <a href="/effectors" class="button" id="d-tools-link" title="End Effectors" aria-label="End Effectors">${icon("effector")}<span>End Effectors</span></a>
    <button id="d-evolve" class="primary" title="Set a search budget and evolve designs">${icon("train")} Evolve</button>
    <button id="d-test"><svg viewBox="0 0 16 16" width="14" height="14" fill="currentColor" aria-hidden="true"><path d="M3 1 15 8 3 15Z"/></svg> Simulate</button></nav>`,
    );
    $("center").insertAdjacentHTML(
      "afterend",
      `<button id="d-workspace" title="Inspect arm reach" hidden>Workspace</button>`,
    );
    $("wire").insertAdjacentHTML(
      "afterend",
      `<select id="d-layer" aria-label="Overlay">${layers.map((label) => `<option value="${label}">${label === "None" ? "No overlay" : label}</option>`).join("")}</select>`,
    );
    $("viewport").insertAdjacentHTML(
      "afterend",
      `<div id="d-contacts" hidden></div><div id="d-readout" role="status"></div>
      <div class="toolbar" id="d-replay" hidden><button id="d-play">Play</button>
      <select id="d-rate" aria-label="Playback speed"><option value="0.1">0.1×</option><option value="0.25">0.25×</option><option value="0.5">0.5×</option><option value="1" selected>1×</option></select>
      <input type="range" min="0" value="0" step=".01" id="d-time" aria-label="Simulation time">
      <output id="d-tick"></output><output id="d-watts"></output><button id="d-rest">Reset</button></div>`,
    );
    for (const key of ["d-actions", "d-nav"]) $(key).inert = true;
    $("d-open").onclick = () => this.open();
    $("d-save").onclick = () => this.save();
    $("d-undo").onclick = () => {
      if (this.undo.length) {
        this.spec = this.undo.pop()!;
        this.refresh(true);
      }
    };
    $("d-units").onchange = () =>
      this.edit((s) => (s.units = input("d-units").value === "mm" ? "mm" : "in"));
    $("d-nav")
      .querySelectorAll<HTMLButtonElement>("[data-tab]")
      .forEach((el) => (el.onclick = () => this.switch(el.dataset.tab as Tab)));
    $("d-tabs").onchange = () => this.switch(input("d-tabs").value as Tab);
    $("d-evolve").onclick = () => this.switch("Explore");
    $("d-test").onclick = () => this.run();
    $("d-workspace").onclick = () => this.switch("Analysis", "arm1");
    $("d-layer").onchange = () => this.layer(input("d-layer").value as (typeof layers)[number]);
    $("d-play").onclick = () => this.play(!this.playback);
    $("d-rate").onchange = () => {
      this.rate = +input("d-rate").value;
      if (this.playback) this.play(true);
    };
    $("d-time").oninput = () => {
      this.play(false);
      this.draw(+input("d-time").value);
    };
    $("d-rest").onclick = () => {
      if (this.tab === "Compare") {
        this.play(false);
        this.draw(0);
      } else this.refresh(false);
    };
    $("catalog").onclick = (e) => {
      const preset = (e.target as Element).closest("button")?.dataset.preset;
      if (preset && this.lib) this.preset(preset);
    };
    $("panel").onsubmit = (e) => {
      e.preventDefault();
      if ((e.target as Element).id !== "d-brief") return;
      try {
        const parsed = parseBrief(input("d-request").value, this.presets);
        this.replace({ ...this.lib!.defaults, units: this.spec.units, ...parsed });
      } catch (err) {
        this.fail(err);
      }
    };
    $("panel").onchange = (e) => this.change(e.target as HTMLInputElement);
    $("panel").onclick = (e) => {
      const el = (e.target as Element).closest("button");
      if (el) this.action(el).catch((err) => this.fail(err));
    };
    this.app.view.scaleUnit = "in";
    this.app.view.onDesignDisplay = () => this.scene.draw();
    try {
      const lib = await request<Library>("/api/designs");
      if (session !== this.token) return;
      this.lib = lib;
      this.presets = makePresets(lib.starts);
      const draft = read<Partial<Spec>>("draft", {});
      const untouched = Object.entries(draft).every(
        ([k, v]) => JSON.stringify(v) === JSON.stringify(lib.defaults[k as keyof Spec]),
      );
      this.spec = {
        ...lib.defaults,
        ...(untouched ? { ...this.presets[firstConcept], name: firstConcept } : draft),
      };
      for (const key of ["d-actions", "d-nav"]) $(key).inert = false;
      const recent = storage("design-recent");
      this.study = undefined;
      this.tab = "Requirements";
      const mounting = new URLSearchParams(location.search).has("mount");
      const transfer = mounting && sessionStorage.getItem("rc.mount");
      if (transfer) {
        sessionStorage.removeItem("rc.mount");
        history.replaceState(null, "", "/designer");
        this.replace(JSON.parse(transfer));
      } else this.refresh(true);
      const id = lib.studies.find((s) => s.id === recent)?.id ?? lib.studies[0]?.id;
      if (id) this.loadStudy(id);
    } catch (e) {
      if (session !== this.token) return;
      this.fail(e);
      $("panel").innerHTML =
        '<div class="section"><p>Could not open the local designer. Check the running station.</p><button id="d-retry">Retry</button></div>';
    }
  }
  save() {
    if (!this.lib) return;
    nameDialog("Save concept locally", this.spec.name, async (name) => {
      const spec = { ...this.spec, name };
      const item = await request<Library["designs"][number]>("/api/designs/save", spec);
      if (this.lib) this.lib.designs = [item, ...this.lib.designs.filter((d) => d.id !== item.id)];
      this.spec.name = name;
      this.persist();
      this.app.status("Saved · " + name);
    });
  }
  async open() {
    if (!this.lib) return;
    const list = this.lib.designs;
    const examples = this.lib.examples ?? [];
    const evolved = examples
      .map(
        (c, i) =>
          `<div class="d-reference"><strong>${html(c.spec.name)}</strong><div class="actions">${c.profiles.map((p, j) => `<button data-example="${i}" data-profile="${j}" title="Open this design with the tested controls">${html(taskName(p.task))} · ${p.passed}/${p.trials}${p.nominal === false ? " · nominal failed" : ""}</button>`).join("")}</div></div>`,
      )
      .join("");
    dialog(
      "Open concept",
      `<div class="actions"><button id="d-new">New concept</button><button id="d-import">${icon("folder-open")} Import JSON…</button><input type="file" id="d-file" accept=".json,application/json" hidden></div>
     ${evolved ? `<h3>Evolved designs</h3><p>Choose a task to open its tested controls. Counts show passes in five varied conditions. Simulate starts in the nominal condition.</p><div id="d-examples" class="d-scroll">${evolved}</div>` : ""}
     <h3>Saved on this computer</h3><div class="d-scroll">${list.length ? list.map(({ name, spec }, i) => `<button class="item" data-open="${i}"><span>${html(name)}</span><span>${html(spec.base)} · ${html(spec.task)}</span></button>`).join("") : "<p>No saved concepts.</p>"}</div><p class="warning" id="d-import-error"></p>`,
    );
    $("sheet")
      .querySelectorAll<HTMLButtonElement>("[data-example]")
      .forEach(
        (el) =>
          (el.onclick = () => {
            const example = examples[Number(el.dataset.example)];
            const test = example.profiles[Number(el.dataset.profile)];
            closeDialog();
            this.replace({ ...example.spec, ...test.settings, units: this.spec.units });
          }),
      );
    $("d-new").onclick = () => {
      closeDialog();
      this.preset(firstConcept);
    };
    $("sheet")
      .querySelectorAll<HTMLButtonElement>("[data-open]")
      .forEach(
        (el) =>
          (el.onclick = () => {
            closeDialog();
            this.replace(list[Number(el.dataset.open)].spec);
          }),
      );
    $("d-import").onclick = () => input("d-file").click();
    input("d-file").onchange = async () => {
      const file = input("d-file").files?.[0];
      if (!file) return;
      try {
        if (file.size > 2e6) throw Error("Choose a concept smaller than 2 MB.");
        const json = JSON.parse(await file.text());
        const raw = json.spec ?? json;
        if (raw.version !== 1 || !raw.base || !raw.task)
          throw Error("Choose a Robot Designer concept JSON.");
        const draft = { ...this.lib!.defaults, ...raw };
        await request("/api/designs/preview", draft);
        closeDialog();
        this.replace(draft);
      } catch (e) {
        set("d-import-error", String(e));
      }
    };
  }
  private preset(name: string) {
    this.replace({ ...this.lib!.defaults, units: this.spec.units, name, ...this.presets[name] });
  }
  private replace(s: Spec) {
    this.jump = undefined;
    this.tab = "Requirements";
    this.edit((d) => Object.assign(d, structuredClone(this.lib!.defaults), structuredClone(s)));
    $("panel").scrollTop = 0;
  }
  private endAnalysis() {
    this.analysis?.close();
    this.analysis = undefined;
    show("d-layer", true);
  }
  private switch(tab: Tab, requested?: string) {
    if (tab === "Analysis" && this.analysis) return;
    this.endAnalysis();
    const prior = this.tab;
    const mechanism =
      requested ??
      (prior === "Design" && this.result && tab === "Analysis"
        ? this.scene.selectedMechanism()
        : undefined);
    const watched = !!this.watching;
    this.watching = "";
    this.tab = tab;
    show("d-workspace", false);
    this.render();
    $("panel").scrollTop = 0;
    this.scene.edit = tab === "Design";
    if (tab === "Compare" && this.study?.candidates.length) this.compare();
    else if (
      tab === "Analysis" ||
      prior === "Analysis" ||
      watched ||
      prior === "Compare" ||
      (tab === "Design" && this.result?.result)
    )
      this.refresh(false, mechanism);
    else if (!this.result?.result) this.layer(tab === "Design" ? "Dimensions" : "None");
    else this.scene.draw();
  }
  private persist() {
    set("d-name", this.spec.name);
    input("d-units").value = this.spec.units;
    this.app.view.scaleUnit = this.spec.units;
    button("d-undo").disabled = !this.undo.length;
    if (storage("design-draft", JSON.stringify(this.spec)) === null)
      this.app.status("Browser draft unavailable · Save to keep edits");
  }
  private edit(fn: (s: Spec) => void, renew = true) {
    this.undo.push(structuredClone(this.spec));
    if (this.undo.length > 64) this.undo.shift();
    const s = structuredClone(this.spec);
    fn(s);
    this.spec = s;
    this.refresh(renew || this.tab === "Explore");
  }
  private refresh(renew: boolean, part?: string) {
    if (this.tab !== "Analysis") this.endAnalysis();
    this.watching = "";
    this.persist();
    this.play(false);
    this.result = undefined;
    show("d-workspace", false);
    this.scene.edit = this.tab === "Design";
    if (renew) this.render();
    this.layer(this.tab === "Design" ? "Dimensions" : "None");
    show("d-replay", false);
    show("follow", false);
    if (this.tab === "Analysis") {
      const saved = this.analysis?.snapshot(this.spec);
      this.endAnalysis();
      show("d-layer", false);
      this.analysis = new Kinematics(
        this.scene,
        this.spec,
        (msg) => this.app.status(msg),
        (err) => this.fail(err),
        saved ?? { part },
      );
    }
    if (this.tab === "Compare" && this.study?.candidates.length) this.compare();
    else this.fetchModels([this.spec], false);
  }
  private run() {
    if (!this.lib) return;
    if (this.tab === "Analysis" || (this.tab === "Requirements" && this.spec.base === "walker")) {
      this.endAnalysis();
      this.tab = this.spec.base === "walker" ? "Gait" : "Design";
      this.scene.edit = this.tab === "Design";
      this.render();
      $("panel").scrollTop = 0;
    }
    this.watching = "";
    if (input("d-watch")) input("d-watch").checked = false;
    this.play(false);
    this.fetchModels([this.spec], true);
  }
  private async fetchModels(specs: Spec[], simulate: boolean, seed = 0) {
    const id = ++this.requestId;
    const pending = simulate ? "Simulating in MuJoCo…" : "Updating geometry…";
    this.app.status(pending);
    show("message", false);
    set("d-readout", pending);
    show("d-contacts", false);
    $("d-measured")?.replaceChildren();
    $("d-plan")?.replaceChildren();
    button("d-test").disabled = true;
    $("viewport").classList.add("d-stale");
    show("d-replay", false);
    if ($("d-summary")) $("d-summary").replaceChildren();
    if ($("d-joints")) $("d-joints").replaceChildren();
    if ($("d-package")) $("d-package").replaceChildren();
    $("d-bom")?.replaceChildren();
    $("d-allocation")?.replaceChildren();
    try {
      const models = await Promise.all(
        specs.map((s) =>
          request<Design>(
            "/api/designs/" + (simulate ? "simulate" + (seed ? "?seed=" + seed : "") : "preview"),
            s,
          ),
        ),
      );
      if (id !== this.requestId) return;
      const m = models[0];
      const fit =
        !this.scene.assemblies.length ||
        !!this.scene.assemblies[0].model.result ||
        simulate ||
        this.tab !== "Design" ||
        this.scene.assemblies.length > 1;
      this.result = m;
      this.scene.load(models, fit);
      $("viewport").classList.remove("d-stale");
      this.updateReport();
      this.app.status(
        simulate
          ? "MuJoCo · " + m.frames.length + " samples"
          : this.tab === "Design"
            ? "Drag a handle to edit · Select a part to inspect"
            : "Concept · " + readable(m.spec.base) + " · " + m.report.motors + " motors",
      );
      if (this.analysis) {
        this.layer("None");
        this.analysis.start();
      } else if (simulate) {
        show("d-replay", true);
        show("follow", models.length === 1);
        input("d-time").max = String(Math.max(...models.map((m) => m.frames.at(-1)!.time)));
        this.layer(m.result?.footfalls ? "Foot contact" : "Motion paths");
        this.draw(0);
        this.play(true);
      } else this.layer(this.tab === "Design" ? "Dimensions" : "None");
    } catch (e) {
      if (id !== this.requestId) return;
      this.result = undefined;
      set("d-readout", "No current result · Check the requirements");
      this.analysis?.invalid();
      this.fail(e);
    } finally {
      if (id === this.requestId) button("d-test").disabled = false;
    }
  }
  private draw(t: number) {
    this.scene.draw(t);
    input("d-time").value = String(t);
    const cursor = $("d-cursor");
    if (cursor) {
      const x = (100 * t) / Number(input("d-time").max) + "%";
      cursor.setAttribute("x1", x);
      cursor.setAttribute("x2", x);
    }
    const data = this.result?.result?.footfalls;
    if (data && $("d-support")) {
      const i = Math.round(this.scene.assemblies[0].frame.time / data.dt) - 1;
      const count = (data.masks[i] ?? 0).toString(2).split("1").length - 1;
      set(
        "d-support",
        i < 0
          ? "Start"
          : data.blocked[i]
            ? "Body / side"
            : count
              ? count + " planted"
              : data.flights.some(([a, b]) => i >= a && i < b)
                ? "Flight"
                : "Unloaded",
      );
    }
    if (this.tab === "Design" && this.result) {
      this.result.joints.forEach((j, i) =>
        set(
          "d-angle-" + i,
          showAngle(this.scene.assemblies[0].frame.angles[i], j.type === "slide", this.spec),
        ),
      );
    }
  }
  private play(on: boolean) {
    if (on && +input("d-time").value >= +input("d-time").max) this.draw(0);
    this.playback = on ? performance.now() - (this.scene.time * 1000) / this.rate : 0;
    set("d-play", on ? "Pause" : "Play");
  }
  tick(now: number) {
    if (!this.playback || document.hidden) return;
    const t = Math.max(0, ((now - this.playback) * this.rate) / 1000);
    const last = +input("d-time").max;
    this.draw(Math.min(t, last));
    if (t >= last) this.play(false);
  }
  private layer(name: (typeof layers)[number]) {
    const reframing = this.scene.layer === "Exploded" || name === "Exploded";
    this.scene.layer = name;
    input("d-layer").value = name;
    this.scene.draw();
    if (reframing && this.scene.assemblies.length) this.scene.frameParts();
  }
  private inspect(index: number) {
    const a = this.scene.assemblies[0];
    if (!a) return;
    a.selected = index;
    const joint = a.model.joints.findIndex((j) => j.body === a.model.geoms[index]?.body);
    $("panel")
      .querySelectorAll<HTMLElement>("[data-joint]")
      .forEach((el) => el.setAttribute("aria-pressed", String(Number(el.dataset.joint) === joint)));
    const j = a.model.joints[joint];
    set(
      "d-focus",
      j
        ? readable(j.name) +
            " · " +
            (j.limits
              ? j.limits.map((v) => showAngle(v, j.type === "slide", this.spec)).join(" to ")
              : "Unbounded")
        : "",
    );
    this.scene.draw();
  }
  private render() {
    const tab = this.tab,
      s = this.spec;
    const y = $("panel").scrollTop;
    show("catalog", tab === "Requirements");
    $("work").dataset.tab = tab;
    if (tab === "Requirements") {
      const x = $("catalog").scrollLeft,
        y = $("catalog").scrollTop;
      $("catalog").innerHTML = catalog(s);
      $("catalog").scrollLeft = x;
      $("catalog").scrollTop = y;
    }
    $("stage-title").textContent = labelFor(s);
    const expanded = [...$("panel").querySelectorAll<HTMLDetailsElement>("details[open]")]
      .map((d) => d.id)
      .filter(Boolean);
    $("d-nav")
      .querySelectorAll<HTMLElement>("[data-tab]")
      .forEach((el) => el.setAttribute("aria-pressed", String(el.dataset.tab === tab)));
    const motionTab = ["walker", "auto"].includes(s.base) ? "Gait" : "Motion";
    $("d-nav")
      .querySelectorAll('button[data-tab="Gait"],option[value="Gait"]')
      .forEach((el) => (el.textContent = motionTab));
    input("d-tabs").value = tab;
    show("d-test", tab !== "Compare");
    show("d-evolve", tab !== "Explore");
    set(
      "deskname",
      tab === "Requirements" ? "Configuration" : tab === "Gait" ? motionTab : tabName(tab),
    );
    const body =
      tab === "Analysis"
        ? '<div id="k-panel"></div>'
        : tab === "Requirements"
          ? requirements(s, this.lib!.catalog, this.presets)
          : tab === "Design"
            ? dimensions(s) + `<div id="d-joint-edit">${jointControls(s)}</div>`
            : tab === "Gait"
              ? motion(s) + `<div id="d-measured"></div>`
              : tab === "Explore"
                ? explore(this.budget, this.spec, this.taskList, this.jumpHeight)
                : tab === "Compare"
                  ? '<div class="section"><select id="d-studies" aria-label="Design study"></select><div id="d-pair"></div></div>'
                  : tab === "BOM"
                    ? '<div id="d-bom"></div>'
                    : '<div id="d-package"></div>';
    $("panel").innerHTML =
      body +
      (!["Explore", "Compare", "Analysis", "BOM"].includes(tab) ? '<div id="d-summary"></div>' : "");
    for (const id of expanded) $(id)?.setAttribute("open", "");
    if (tab === "Compare" || tab === "Explore") {
      this.studyList();
      this.studyData();
    }
    if (tab === "Explore") void this.layouts();
    if (this.result) this.updateReport();
    $("panel").scrollTop = y;
  }
  private get searchOptions() {
    return {
      spec: this.spec,
      ...this.budget,
      discovery: input("d-discovery")?.value || this.budget.discovery,
      tasks: this.taskList,
      jumpHeight: this.jumpHeight,
    };
  }
  private async layouts() {
    const box = $("d-layouts");
    if (!box) return;
    box.className = "";
    box.textContent = "Checking motor allocations…";
    const options = this.searchOptions;
    set(
      "d-method",
      (
        {
          discover: "Grow new joint chains alongside the selected mechanisms.",
          scratch:
            "Randomize every starting limb. Evolve joints, springs, cable drives and link lengths.",
          invent:
            "Evolve new mechanisms with one starting chain from the editor or a reference design.",
          families: "Keep the selected mechanisms. Refine dimensions and controls.",
          novel: "Generate closed linkages around a driven crank.",
        } as Record<string, string>
      )[options.discovery],
    );
    try {
      const groups = await request<
        { base: string; linkage: string; armType: string; motors: number[]; count: number }[]
      >("/api/designs/layouts", options);
      if (!box.isConnected || options.discovery !== this.searchOptions.discovery) return;
      const count = groups.reduce((v, g) => v + g.count, 0);
      const names = groups.map((g) =>
        [
          g.linkage ? legTypes[g.linkage] : readable(g.base),
          g.armType ? (g.armType === "morph" ? "Generated" : readable(g.armType)) + " arm" : "",
        ]
          .filter(Boolean)
          .join(" + "),
      );
      box.innerHTML = `<details ${groups.length <= 3 ? "open" : ""}><summary>${count} compatible motor allocation${count === 1 ? "" : "s"}</summary>${groups.map((g, i) => fact(names[i], g.motors.length > 5 ? g.motors.length + " budgets" : g.motors.join(", ") + " motors")).join("")}</details>`;
    } catch (err) {
      if (options.discovery !== this.searchOptions.discovery) return;
      box.textContent = String(err);
      box.className = "warning";
    }
  }
  private updateReport() {
    const m = this.result;
    if (!m) return;
    const s = m.spec,
      r = m.report;
    const result = m.result;
    show("d-workspace", !!s.arms && !this.watching && !["Analysis", "Compare"].includes(this.tab));
    const editor = $("d-joint-edit");
    if (editor) {
      const expanded = [...editor.querySelectorAll("details[open]")].map((d) => d.id).filter(Boolean);
      editor.innerHTML = jointControls(s);
      for (const id of expanded) $(id)?.setAttribute("open", "");
    }
    if ($("d-plan")) $("d-plan").innerHTML = schedule(m);
    if (this.scene.assemblies.length === 1) {
      contacts(m, (t) => {
        this.play(false);
        this.draw(t);
      });
      if (m.result) this.draw(this.scene.time);
    }
    const family = labelFor(s);
    const counts = [
      s.base === "walker" ? s.legs + " legs" : "",
      s.arms ? s.arms + (s.arms === 1 ? " arm" : " arms") : "",
      r.motors + " motors",
    ].filter(Boolean);
    $("stage-title").innerHTML = `<strong>${html(family)}</strong><span>${counts.join(" · ")}</span>`;
    if (this.tab === "Compare") set("stage-title", "Compare designs");
    const details = result
      ? `<h3 class="fw-heading">Simulated task</h3><div class="section">
    ${fact("Outcome", result.reason)}${result.steps != null ? fact("Steps / flights", result.steps + " / " + result.flights) : ""}${fact("Forward", dim(result.distance, s) + " " + s.units)}${fact("Heading", num(result.heading / degrees, 1) + "°")}
    ${s.base !== "fixed" ? fact("Mean speed", dim(result.speed, s) + " " + s.units + "/s") + fact("Min clearance", dim(result.clearance, s) + " " + s.units) : ""}
    ${fact("Energy", num(result.wh, 4) + " Wh")}${s.task === "jump" ? fact("Rise", dim(result.jump, s) + " " + s.units) + fact("Flight", num(result.airborne, 2) + " s") : ""}
    ${result.lift != null ? fact("Lift", dim(result.lift, s) + " " + s.units) : ""}
    ${result.error != null ? fact("Target error", dim(result.error, s) + " " + s.units) : ""}
    ${result.shared != null ? fact("Shared grasp", pct(result.shared)) : ""}${result.moving != null ? fact("In motion", pct(result.moving)) : ""}
    ${result.gripPeak != null ? fact("Peak grip", num(result.gripPeak, 2) + " N") : ""}
    </div>`
      : "";
    if ($("d-summary"))
      $("d-summary").innerHTML = details + mechanism(m.report.limbs, m.spec) + summary(m);
    if ($("d-joints")) $("d-joints").innerHTML = jointInfo(m);
    if ($("d-package")) $("d-package").innerHTML = exportPanel(m);
    if ($("d-bom")) $("d-bom").innerHTML = partsPanel(m);
    if ($("d-allocation")) {
      const tools = s.arms * toolDrives(s.effector);
      const base = r.motors - s.arms * s.armMotors - tools;
      const drives =
        base && s.base === "walker" && base % s.legs === 0
          ? `${s.legs} legs × ${base / s.legs}`
          : base
            ? `${base} base`
            : "";
      set(
        "d-allocation",
        [
          drives,
          s.arms ? `${s.arms} arm${s.arms === 1 ? "" : "s"} × ${s.armMotors}` : "",
          tools ? `${tools} tool` : "",
        ]
          .filter(Boolean)
          .join(" + ") + ` = ${r.motors} motors`,
      );
    }
    const reading = this.scene.assemblies
      .map(({ model: m }, i) => {
        const r = m.report,
          ok = m.result?.success && !m.report.violations.length;
        return `<span class="${m.result && !ok ? "warning" : ""}">${this.scene.assemblies.length > 1 ? (i ? "B · " : "A · ") : ""}${html(m.result ? "MuJoCo · " + (m.result.success && m.report.violations.length ? "Limit exceeded" : m.result.reason) : "Estimate")}</span>
        <span>${num(r.mass, 2)} kg</span><span>${num(r.watts, 1)} W</span><span>${money(r.cost)}</span>${r.violations.length ? `<span class="warning">${r.violations.length} limit${r.violations.length === 1 ? "" : "s"} exceeded</span>` : ""}`;
      })
      .join("");
    $("d-readout").innerHTML =
      (this.watching ? "<span>Study · " + html(this.watching) + "</span>" : "") + reading;
    $("d-readout").title = r.violations.join("\n");
    if (this.tab === "Compare") {
      const problems = this.scene.assemblies.flatMap(({ model }, i) =>
        model.report.violations.map((v) => (i ? "B" : "A") + " · " + v),
      );
      set("d-limits", problems.join(" · "));
    }
    if (input("d-isolate")) input("d-isolate").value = this.scene.isolate;
  }
  private change(el: HTMLInputElement) {
    if (this.tab === "Analysis") return;
    const { spec, mode, bound, gene } = el.dataset;
    const key = spec as Parameter;
    if (el.type === "number" && !el.checkValidity()) {
      el.reportValidity();
      el.value = el.defaultValue;
      return;
    }
    if (el.dataset.jointGene) {
      const resolved = this.result?.spec;
      return this.edit((s) => {
        if (resolved) {
          s.legGenome = structuredClone(resolved.legGenome);
          s.armGenome = structuredClone(resolved.armGenome);
          if (s.armGenome.length) s.armMotors = resolved.armMotors;
        }
        changeJoint(el, s);
      });
    }
    if (el.id === "d-preset") {
      if (el.value) this.preset(el.value);
    } else if (mode) {
      this.edit((s) => {
        s.locks = s.locks.filter((k) => k !== mode);
        delete s.ranges[mode];
        if (el.value === "fixed") s.locks.push(mode);
        if (el.value === "range") s.ranges[mode] = [...limits[mode as Parameter]];
      });
    } else if (spec) {
      if (spec === "task") return this.edit((s) => chooseTask(s, el.value, this.lib!.starts));
      if ((spec === "legs" || spec === "arms") && bound === undefined)
        return this.count(spec, +el.value, false);
      if (typeof this.spec[key] === "number") {
        const val = clamp(
          +(Number(el.value) * scale(key, this.spec)).toPrecision(12),
          ...limits[key],
        );
        this.edit((s) => {
          if (bound !== undefined) s.ranges[key][Number(bound)] = val;
          else {
            s[key] = val;
            if (key === "armMotors") s.armGenome = [];
            if (
              key === "legMotors" &&
              val &&
              !["auto", "morph"].includes(s.linkage) &&
              ({ rrr: 3, spider: 3, fivebar: 2 } as Record<string, number>)[s.linkage] !== val
            )
              s.linkage = "auto";
          }
        }, ["duty", "frequency", "gait", "phase", "legMotors", "armMotors", "motors"].includes(key));
        el.defaultValue = el.value;
      } else {
        this.edit((s) => {
          if (["base", "linkage"].includes(spec)) {
            if (spec === "linkage" && el.value !== "auto") s.legMotors = 0;
            if (spec === "base") {
              if (el.value !== "walker" && el.value !== "auto") s.legMotors = 0;
              if (el.value === "fixed") {
                s.arms ||= 1;
                s.task = "reach";
              } else if (el.value !== "walker") s.task = "travel";
            }
          }
          if (Object.hasOwn(s.overrides, spec)) delete s.overrides[spec as Category];
          Object.assign(s, { [spec]: el.type === "checkbox" ? el.checked : el.value });
        });
      }
    } else if (gene !== undefined) this.edit((s) => (s.genes[Number(gene)] = +el.value), false);
    else if (el.id === "d-isolate") {
      this.scene.isolate = el.value;
      this.layer(el.value ? "Joints" : "Dimensions");
    } else if (el.id === "d-task-replay") {
      this.replayTask = el.value;
      this.compare();
    } else if (el.id === "d-condition") {
      this.condition = Number(el.value);
      this.compare();
    } else if (el.id === "d-studies") {
      this.condition = 0;
      this.pair = [];
      this.loadStudy(el.value);
    } else if (el.dataset.channel !== undefined) {
      this.pair[Number(el.dataset.channel)] = el.value;
      this.compare();
    } else if (el.id === "d-watch") {
      if (el.checked) this.watch();
      else this.refresh(false);
    } else if (this.tab === "Explore") {
      if (el.dataset.trial) {
        const tasks = Array.from(
          document.querySelectorAll<HTMLInputElement>("[data-trial]:checked"),
          (x) => x.dataset.trial!,
        );
        if (!tasks.length) {
          el.checked = true;
          return;
        }
        this.tests[this.spec.task + this.spec.base] = tasks;
        if ($("d-jump-row")) show("d-jump-row", tasks.includes("jump"));
        return;
      }
      if (el.id === "d-jump") {
        if (!el.reportValidity() || !el.value) {
          el.value = String(this.jumpHeight / lengthUnit(this.spec));
          return;
        }
        this.jump = +el.value * lengthUnit(this.spec);
        return;
      }
      if (el.id === "d-budget") {
        const custom = el.value === "custom";
        show("d-seconds-row", custom);
        if (custom) input("d-seconds").select();
        else input("d-seconds").value = el.value;
      }
      this.budget = {
        seconds: +input("d-seconds").value,
        seed: +input("d-seed").value,
        workers: +input("d-workers").value,
        discovery: input("d-discovery").value,
        learning: input("d-learn").checked,
      };
      storage("design-budget-v2", JSON.stringify(this.budget));
      if (el.id === "d-discovery") void this.layouts();
    }
  }
  private component(k: Category) {
    const s = this.spec,
      item = this.lib!.catalog[k][s[k]];
    dialog(item.name, componentDetails(s, k, item));
    $("d-revert").onclick = () => {
      closeDialog();
      this.edit((d) => delete d.overrides[k]);
    };
    $("d-catalog").onsubmit = (e) => {
      e.preventDefault();
      const fields = $("d-catalog").querySelectorAll<HTMLInputElement>("[data-override]");
      const overrides: Record<string, number> = { ...s.overrides[k] };
      for (const el of fields)
        if (el.value !== el.defaultValue) {
          const key = el.dataset.override!;
          const v = +(Number(el.value) * catalogScale(key, s)).toPrecision(12);
          if (v === item[key]) delete overrides[key];
          else overrides[key] = v;
        }
      closeDialog();
      this.edit((d) => {
        if (Object.keys(overrides).length) d.overrides[k] = overrides;
        else delete d.overrides[k];
      });
    };
  }
  private count(key: "legs" | "arms", value: number, quick: boolean) {
    this.edit((s) => {
      if (quick) delete s.ranges[key];
      if (key === "legs" && articulated(s) && ["walk", "run"].includes(s.task)) {
        const prev = tuned(this.lib!.starts, s.linkage, s.task, s.legs);
        const next = tuned(this.lib!.starts, s.linkage, s.task, value);
        // Retune only values still matching the original preset.
        for (const k of [
          "upper",
          "lower",
          "length",
          "width",
          "height",
          "lift",
          "stride",
          "duty",
          "frequency",
          "ratio",
          "amplitude",
        ] as const) {
          if (!s.locks.includes(k) && !s.ranges[k] && s[k] === (prev[k] ?? this.lib!.defaults[k]))
            s[k] = next[k] ?? this.lib!.defaults[k];
        }
      }
      s[key] = value;
      if (
        key === "legs" &&
        (this.presets[s.name] || /^(Direct|Five-bar) (hexapod|octopod|walker)$/.test(s.name))
      ) {
        const family = s.linkage === "rrr" ? "Direct" : s.linkage === "fivebar" ? "Five-bar" : "";
        if (family)
          s.name =
            family +
            " " +
            ({ 2: "biped", 4: "quadruped", 6: "hexapod", 8: "octopod" }[value] ?? "walker");
      }
      if (!s.arms) s.armMotors = 0;
      if (!s.arms && ["carry", "pick", "reach"].includes(s.task))
        s.task = articulated(s) ? "walk" : "travel";
    });
  }
  private async action(el: HTMLButtonElement) {
    const { choice, value } = el.dataset;
    if (choice && el.getAttribute("aria-pressed") === "true") return;
    if (choice === "task") return this.edit((s) => chooseTask(s, value!, this.lib!.starts));
    if (choice === "legs" || choice === "arms") return this.count(choice, +value!, true);
    const { component, joint, studyAction, candidate, use } = el.dataset;
    if (el.id === "d-remove-tool")
      return this.replace(
        attach(
          this.spec,
          null,
          this.result?.spec.armType === "parallel" || this.spec.armType === "parallel",
        ),
      );
    if (el.id === "d-parts" || el.id === "d-stock") {
      if (this.result) downloadParts(this.result, shortName(this.spec.name), el.id === "d-stock");
    } else if (el.id === "d-vary-arm") {
      this.budget.discovery = "families";
      this.edit((s) => (s.armType = "auto"));
    } else if (component) this.component(component as Category);
    else if (joint !== undefined && this.result) {
      const j = this.result.joints[+joint];
      this.layer("Joints");
      this.inspect(this.result.geoms.findIndex((g) => g.body === j.body));
    } else if (el.id === "d-inside") this.layer("Electronics");
    else if (el.id === "d-retry") location.reload();
    else if (el.id === "d-world") this.edit((s) => (s.world = structuredClone(this.world)));
    else if (el.id === "d-clear-world") this.edit((s) => (s.world = null));
    else if (el.id === "d-vary") {
      this.budget.discovery = "discover";
      this.edit((s) => (s.linkage = "auto"));
    } else if (el.id === "d-clear-policy") this.edit((s) => (s.policy = []));
    else if (el.id === "d-json") download(this.spec, shortName(this.spec.name) + ".json");
    else if (el.id === "d-bundle") {
      el.disabled = true;
      el.textContent = "Building STEP and replay…";
      const name = shortName(this.spec.name);
      try {
        const response = await fetch("/api/designs/export", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(this.spec),
        });
        if (!response.ok)
          throw Error(
            (await response.json().catch(() => null))?.detail ?? "Package could not be created.",
          );
        const link = document.createElement("a");
        link.href = URL.createObjectURL(await response.blob());
        link.download = name + ".zip";
        link.click();
        setTimeout(() => URL.revokeObjectURL(link.href), 10000);
      } finally {
        el.disabled = false;
        el.textContent = "Download package (.zip)";
      }
    } else if (el.id === "d-start" || studyAction) {
      el.disabled = true;
      const start = !studyAction;
      const question = this.token;
      if (start) {
        set("d-progress", "Starting local search…");
        $("d-candidates").replaceChildren();
      }
      try {
        const s = await request<Study>(
          start ? "/api/studies" : `/api/studies/${this.study!.id}/${studyAction}`,
          start ? this.searchOptions : { seconds: this.budget.seconds },
        );
        if (question !== this.token) return;
        if (start) {
          this.lib!.studies.unshift(s);
          if (this.watching) this.refresh(false);
          this.pair = [];
        }
        await this.loadStudy(s.id, s);
      } catch (err) {
        if (start && this.tab === "Explore") this.studyData();
        throw err;
      } finally {
        el.disabled = start && this.study?.status === "running";
      }
    } else if (candidate || el.id === "d-compare") {
      this.pair = candidate ? [candidate] : [];
      this.switch("Compare");
    } else if (el.id === "d-explore") this.switch("Explore");
    else if (el.id === "d-replay-pair") this.compare();
    else if (el.id === "d-edit-study" && this.study) this.replace(this.study.spec);
    else if (use) {
      const c = this.study?.candidates.find((c) => c.id === use);
      if (c)
        this.replace({
          ...c.spec,
          ...(this.tab === "Compare" ? profile(c, this.replayTask)?.settings : {}),
          units: this.spec.units,
          name: c.spec.name + " · " + c.id.slice(0, 5),
        });
    }
  }
  private watch() {
    const lead = this.study?.candidates[0];
    if (
      !input("d-watch")?.checked ||
      !lead ||
      lead.id === this.watching ||
      lead.topology === "Rejected"
    )
      return;
    this.watching = lead.id;
    this.play(false);
    this.fetchModels([{ ...lead.spec, units: this.spec.units }], false);
  }
  private studyList() {
    const select = input("d-studies");
    if (!select) return;
    const entries = Object.fromEntries(
      this.lib!.studies.map((s) => [s.id, s.name + " · " + s.status + " · " + s.id.slice(0, 4)]),
    );
    select.innerHTML = options(entries, this.study?.id);
    select.hidden = !this.lib!.studies.length;
  }
  private async loadStudy(id: string, existing?: Study) {
    const round = ++this.round;
    window.clearTimeout(this.poll);
    try {
      const current = existing ?? (await request<Study>("/api/studies/" + encodeURIComponent(id)));
      if (round !== this.round) return;
      const was = this.study;
      this.study = current;
      if (was?.id !== current.id) this.watching = "";
      storage("design-recent", current.id);
      const row = this.lib!.studies.find((s) => s.id === id);
      if (row) row.status = current.status;
      if (!was || id !== was.id || was.status !== current.status) this.studyList();
      const changed =
        !was ||
        id !== was.id ||
        current.status !== was.status ||
        was.generation !== current.generation;
      if (this.tab === "Explore" || this.tab === "Compare") this.studyData(changed);
      if (
        this.tab === "Compare" &&
        changed &&
        this.pair.length &&
        this.pair.some((id) => !current.candidates.some((c) => c.id === id))
      )
        this.compare();
      if (
        this.tab === "Compare" &&
        (!was || was.id !== id || (!was.candidates.length && current.candidates.length))
      )
        this.compare();
      if (current.status === "running") this.poll = window.setTimeout(() => this.loadStudy(id), 1000);
    } catch (e) {
      if (round !== this.round) return;
      this.fail(e);
      this.poll = window.setTimeout(() => this.loadStudy(id), 5000);
    }
  }
  private studyData(changed = true) {
    const s = this.study;
    if (this.tab === "Explore") {
      const ring = $("d-progress");
      const focus = ring.contains(document.activeElement)
        ? (document.activeElement as HTMLElement).dataset.studyAction
        : "";
      ring.innerHTML = s
        ? progress(s) + '<button id="d-edit-study">Load starting concept</button>'
        : "<p>No local studies yet.</p>";
      if (focus)
        ring
          .querySelector<HTMLButtonElement>(`[data-study-action="${focus}"]`)
          ?.focus({ preventScroll: true });
      if (changed) {
        $("d-candidates").innerHTML = candidates(s);
        this.watch();
      }
      button("d-start").disabled = this.lib!.studies.some((r) => r.status === "running");
    }
    if (this.tab === "Compare" && changed) this.showPair();
  }
  private selected() {
    const choices = this.study?.candidates ?? [];
    const selected = choices.find((c) => c.id === this.pair[0]) ?? choices[0];
    return [
      selected,
      choices.find((c) => c.id === this.pair[1]) ??
        choices.find(
          (c) =>
            c !== selected &&
            c.success > 0 &&
            !c.violations.length &&
            (c.spec.armType !== selected.spec.armType || c.spec.linkage !== selected.spec.linkage),
        ) ??
        choices.find((c) => c !== selected),
    ].filter((v): v is Candidate => !!v);
  }
  private showPair() {
    const choices = this.study?.candidates ?? [],
      pair = this.selected();
    if (!pair.length) {
      $("d-pair").innerHTML =
        '<p>No candidates to compare yet.</p><button id="d-explore">Open Evolve</button>';
      return;
    }
    const opts = Object.fromEntries(choices.map((c, i) => [c.id, candidateLabel(c, i)]));
    const seeds = Array.from(
      new Set(pair.flatMap((c) => (c.outcomes ?? []).map((o) => o.seed))),
    ).filter((v) => v > 0);
    if (!seeds.includes(this.condition)) this.condition = 0;
    const trialOptions = Object.fromEntries(
      seeds.map((seed, i) => [seed, "Trial " + (i + 1) + " · " + seed]),
    );
    const tasks = Array.from(new Set(pair.flatMap((c) => c.profiles?.map((p) => p.task) ?? [])));
    if (!tasks.includes(this.replayTask)) this.replayTask = tasks[0] ?? "";
    const taskOptions = Object.fromEntries(tasks.map((t) => [t, taskName(t)]));
    $("d-pair").innerHTML =
      pair
        .map(
          (c, i) =>
            `<label class="d-field">${i ? "B" : "A"}<select data-channel="${i}">${options(opts, c.id)}</select></label>`,
        )
        .join("") +
      (tasks.length > 1
        ? `<label class="d-field">Task<select id="d-task-replay">${options(taskOptions, this.replayTask)}</select></label>`
        : "") +
      (seeds.length
        ? `<label class="d-field" id="d-conditions">Replay<select id="d-condition">${options({ "0": "Nominal", ...trialOptions }, this.condition)}</select></label>`
        : "") +
      '<button id="d-replay-pair">Run selected designs</button>' +
      (this.study!.status !== "complete" ? '<p class="muted">Provisional search results</p>' : "") +
      changedEngine(this.study!) +
      '<div class="warning" id="d-limits"></div>' +
      (this.study!.compatible !== false &&
      this.study!.status === "complete" &&
      choices[0].success === 1 &&
      !choices[0].profiles?.some((p) => p.nominal === false) &&
      !choices[0].violations.length
        ? "<p>Recommended · #1</p>"
        : "") +
      comparison(pair, this.spec, this.study!.status === "complete");
  }
  private compare() {
    const pair = this.selected();
    this.pair = pair.map((c) => c.id);
    this.showPair();
    if (!pair.length) {
      this.refresh(false);
      return;
    }
    this.play(false);
    this.fetchModels(
      pair.map((c) => ({
        ...c.spec,
        ...profile(c, this.replayTask)?.settings,
        units: this.spec.units,
        name: c.id + " · " + labelFor(c.spec),
      })),
      true,
      this.condition,
    );
  }
}
