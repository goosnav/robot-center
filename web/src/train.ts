import {
  $,
  input,
  button,
  html,
  num,
  caps,
  options,
  set,
  show,
  request,
  storage,
  type Frame,
  type World,
  type Run,
} from "./model";
import { bindGait, gaitControl, plot } from "./mechanics";
import type { App } from "./main";

type Validation = { passed: number; trials: number; speed: number; falls: number };
type Results = {
  support?: Record<string, { forward: Validation & { single: number } }>;
  seconds: number;
  summary?: Record<string, Record<string, Validation>>;
};
async function validation(robot: string) {
  const target = $("validation");
  try {
    const path = "/api/results/" + robot;
    const { summary, seconds, support } = await request<Results>(path);
    if (!target.isConnected || !summary) return;
    const trail = summary["Trail gait"]?.forward;
    const left = summary.Pivot?.left,
      right = summary.Pivot?.right;
    if (!trail || !left || !right) return;
    const steps = support?.["Reciprocal stride"]?.forward;
    const row = (name: string, v: Validation) =>
      `<tr><td>${name}</td><td>${num(v.passed, 0)} / ${num(v.trials, 0)}</td><td>${num(v.falls, 0)}</td></tr>`;
    target.innerHTML = `<h3 class="fw-heading">Simulation checks</h3>
 <div class="section"><table><thead><tr><th>Preset</th><th>Passed</th><th>Falls</th></tr></thead>
 <tbody>${row("Trail gait", trail)}${row("Pivot left", left)}${row("Pivot right", right)}</tbody></table>
 <p>Trail gait · ${num(trail.speed * 100, 2)} cm/s forward · ${num(seconds, 0)} s trials</p>
 ${steps ? `<p>Reciprocal stride · ${num(steps.speed * 100, 2)} cm/s · ${steps.passed}/${steps.trials} passed the stricter step test. ${steps.falls} falls.</p>` : ""}
 <a href="${path}" download="${robot}-validation.json">Trial data · JSON</a></div>`;
  } catch {
    if (target.isConnected)
      target.innerHTML = '<p class="section muted">No preset validation data available.</p>';
  }
}
const running = (r: Run) => r.status === "running" || r.status === "queued";
const summary = (run: Run) => `${run.name} · ${run.status} · ${run.epoch}/${run.epochs}`;
export class Train {
  selected = "";
  app: App;
  busy = false;
  polling = false;
  last = 0;
  dirty = "";
  constructor(app: App) {
    this.app = app;
  }
  get run() {
    return this.app.library.runs.find((r) => r.id === this.selected);
  }
  async sync() {
    if (this.polling || this.busy) return;
    this.polling = true;
    try {
      await this.app.refresh();
      if (this.app.page === "train") this.update();
    } catch (error) {
      this.app.error(error);
    } finally {
      this.polling = false;
    }
  }
  tick(now: number) {
    if (!this.app.library.runs.some(running) || this.app.page !== "train" || now - this.last < 1400)
      return;
    this.last = now;
    void this.sync();
  }
  async submit(action: string) {
    const app = this.app,
      robot = app.robot;
    if (this.busy) return;
    const epochs = +input("epochs").value;
    if (
      ["new", "extend"].includes(action) &&
      (!Number.isInteger(epochs) || epochs < 1 || epochs > 500)
    ) {
      app.error("Enter 1–500 epochs.");
      return;
    }
    const seed = +input("seed").value;
    if (
      action === "new" &&
      (!Number.isInteger(seed) || seed < 0 || seed > 2147483647 || !input("seed").value)
    ) {
      app.error("Use a whole seed from 0 to 2147483647.");
      return;
    }
    this.busy = true;
    this.update();
    try {
      const run =
        action === "new"
          ? await request<Run>("/api/train/" + robot, {
              method: input("method").value,
              gait: app.gait,
              world: app.world,
              epochs,
              seed,
              remote: input("remote").checked,
            })
          : await request<Run>(
              `/api/runs/${encodeURIComponent(this.selected)}/${action}`,
              action === "extend" ? { epochs } : {},
            );
      if (app.robot !== robot) return;
      this.selected = run.id;
      this.dirty = "";
      await app.refresh();
    } catch (error) {
      app.error(error);
    } finally {
      this.busy = false;
      if (app.page === "train") this.update();
    }
  }
  start() {
    this.dirty = "";
    this.selected = storage(this.app.robot + "-run") ?? "";
    $("panel").innerHTML = `${gaitControl()}
 <h3 class="fw-heading">New experiment</h3><form id="training" class="section">
 <label class="row">Method<select id="method"><option value="cma">Evolution · CMA-ES</option><option value="ppo">Reinforcement · PPO</option></select></label>
 <label class="row">Epochs<input type="number" id="epochs" min="1" max="500" step="1" value="10" required></label>
 <label class="row">Seed<input type="number" id="seed" min="0" max="2147483647" step="1" value="1729" required></label>
 <label class="actions"><input id="remote" type="checkbox">Use remote training server</label>
 <button id="train" class="primary">Start training</button></form>
 <h3 class="fw-heading">Experiments</h3><div class="section"><div class="actions"><select id="runs" aria-label="Select run"></select><button id="refresh">Refresh</button></div>
 <div id="runview">
 <p id="run-label"></p><progress id="progress"></progress>
 <div class="actions">${["pause", "resume", "cancel", "extend"].map((a) => `<button id="job-${a}">${a === "extend" ? "Train more" : caps(a)}</button>`).join("")}</div>
 <p class="warning" id="job-error"></p><div id="results"></div>
 <div class="actions"><button id="replay-run">Replay</button><button id="use">Use best gait</button><a id="export-run" download>Export run</a></div>
 </div></div><div id="validation"></div>`;
    void validation(this.app.robot);
    bindGait(this.app);
    $("training").onsubmit = (e) => {
      e.preventDefault();
      void this.submit("new");
    };
    input("runs").onchange = () => {
      this.selected = input("runs").value;
      this.dirty = "";
      this.update();
    };
    $("refresh").onclick = () => void this.sync();
    for (const action of ["pause", "resume", "cancel", "extend"])
      $("job-" + action).onclick = () => void this.submit(action);
    $("use").onclick = () => {
      const best = this.run?.best;
      if (!best) return;
      this.app.gait = structuredClone(best);
      this.app.gaitChanged();
      this.app.go("simulate");
      this.app.status("Loaded " + best.name);
    };
    $("replay-run").onclick = async () => {
      const id = this.selected;
      button("replay-run").disabled = true;
      try {
        const data = await request<{ frames: Frame[]; world: World }>(
          `/api/runs/${encodeURIComponent(id)}/replay`,
        );
        if (this.app.page === "train" && this.selected === id) {
          this.app.go("simulate");
          this.app.startReplay(data.frames, data.world);
        }
      } catch (e) {
        this.app.error(e);
      } finally {
        if ($("replay-run")) button("replay-run").disabled = false;
      }
    };
    $("diagram").innerHTML =
      `<div class="fw-heading">Training history<select id="metric" aria-label="Training metric"><option value="score">Score</option><option value="distance">Distance</option><option value="speed">Speed</option><option value="energy">Work</option><option value="falls">Falls</option></select><select id="compare" aria-label="Compare run"></select></div><div id="traces"></div>`;
    input("metric").onchange = input("compare").onchange = () => this.chart();
    this.update();
    void this.sync();
  }
  chart() {
    const run = this.run;
    if (!run) return;
    const units = { score: "score", distance: "m", speed: "m/s", energy: "J", falls: "falls" };
    const key = input("metric").value as keyof typeof units;
    const samples = [run];
    const comparison = this.app.library.runs[+input("compare").value];
    if (input("compare").value && comparison && comparison !== run) samples.push(comparison);
    plot(
      $("traces"),
      samples.map((r) => ({
        label: r.name + " · " + r.history.length,
        values: r.history.map((e) => e[key]),
      })),
      samples.length === 2 ? "Run progress" : "Epochs",
      units[key],
    );
  }
  update() {
    const runs = this.app.library.runs;
    if (!this.run) this.selected = runs[0]?.id ?? "";
    const run = this.run;
    button("train").disabled = this.busy;
    show("runview", !!run);
    show("diagram", !!run);
    const signature = JSON.stringify([this.selected, runs.map(summary)]);
    if (signature !== this.dirty) {
      this.dirty = signature;
      input("runs").innerHTML = runs.length
        ? runs.map((r) => `<option value="${html(r.id)}">${html(summary(r))}</option>`).join("")
        : "<option>No runs yet</option>";
      input("runs").value = this.selected;
      input("runs").disabled = !run;
      const prev = input("compare").value;
      input("compare").innerHTML =
        `<option value="">Compare…</option>` +
        options(
          runs.map((r) => r.name),
          -1,
        );
      input("compare").value = prev;
      show("compare", runs.length > 1);
    }
    if (!run) return;
    storage(this.app.robot + "-run", run.id);
    set(
      "run-label",
      `${run.method.toUpperCase()} · ${run.remote ? "Remote" : "Local"} · Seed ${run.seed} · ${caps(run.status)} · ${run.epoch} / ${run.epochs}`,
    );
    const progress = $("progress") as HTMLProgressElement;
    progress.max = run.epochs;
    progress.value = run.epoch;
    show("job-pause", running(run));
    show("job-resume", run.status === "paused" || run.status === "failed");
    show("job-cancel", running(run) || run.status === "paused");
    show("job-extend", run.status === "complete" || run.status === "cancelled");
    for (const a of ["pause", "resume", "cancel", "extend"]) button("job-" + a).disabled = this.busy;
    set("job-error", run.error ?? "");
    button("use").disabled = !run.best;
    button("replay-run").disabled = !run.best;
    ($("export-run") as HTMLAnchorElement).href = `/api/runs/${encodeURIComponent(run.id)}/export`;
    const e = run.history.at(-1);
    $("results").innerHTML = e
      ? `<table><tbody>
 <tr><td>Best score</td><td>${num(run.bestScore, 3)}</td></tr>
 <tr><td>Latest score</td><td>${num(e.score, 3)}</td></tr>
 <tr><td>Travel</td><td>${num(e.distance * 100)} cm</td></tr>
 <tr><td>Speed</td><td>${num(e.speed * 100)} cm/s</td></tr>
 <tr><td>Work</td><td>${num(e.energy)} J</td></tr>
 <tr><td>Falls</td><td>${num(e.falls, 0)}</td></tr></tbody></table>`
      : "";
    this.chart();
  }
}
