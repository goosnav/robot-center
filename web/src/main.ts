import {
  $,
  input,
  caps,
  num,
  html,
  set,
  show,
  storage,
  request,
  download,
  type World,
  type Robot,
  type Edition,
  modelKey,
  editionFor,
  type Profile,
  type Library,
  type Frame,
  type Gait,
  type Page,
  modes,
} from "./model";
import { Viewport } from "./viewport";
import { bindNav, initShell, navButton } from "./shell";
import { Environment, empty, validWorld } from "./environment";
import { Drive } from "./drive";
import { Train } from "./train";
import { build, originalHardware } from "./build";
import { Mechanics, validGait } from "./mechanics";

type Setup = { version: number; robot: Robot; revision: string; world: World; gait: Gait };
const first = (s: string | null): Robot => (s === "fb" || s === "fb-original" ? "fb" : "hm");
const placeholder = (): Library => ({ worlds: [], runs: [], gaits: [] });
export class App {
  view = new Viewport();
  robot: Robot = "hm";
  edition: Edition = "original";
  get key() {
    return modelKey(this.robot, this.edition);
  }
  page: Page = "home";
  ready = false;
  loading = true;
  profile!: Profile;
  gait!: Gait;
  world: World = empty();
  library: Library = placeholder();
  ws?: WebSocket;
  paused = true;
  recording: Frame[] = [];
  replay?: { frames: Frame[]; playing: boolean; at: number; time: number };
  drive = new Drive(this);
  mechanics = new Mechanics(this);
  environment = new Environment(this);
  train = new Train(this);
  private generation = 0;
  private retry = 0;
  private serial = 0;
  constructor() {
    initShell(this);
    const file = input("import");
    file.onchange = async () => {
      const f = file.files?.[0];
      if (!f) return;
      file.value = "";
      try {
        if (f.size > 2e6) throw Error("Setup files must be smaller than 2 MB.");
        const obj: Setup = JSON.parse(await f.text());
        if (!["hm", "fb"].includes(obj.robot) || obj.version !== 1 || !validWorld(obj.world))
          throw Error("Choose an exported Robot Center setup.");
        const edition = editionFor(obj.robot, obj.revision);
        if (obj.robot !== this.robot || edition !== this.edition)
          await this.open(obj.robot, edition, "home");
        if (this.loading || this.edition !== edition || this.robot !== obj.robot) return;
        if (obj.revision !== this.profile.revision || !validGait(this, obj.gait))
          throw Error("Gait does not match this robot and revision.");
        this.gait = obj.gait;
        this.world = obj.world;
        this.environment.undo = [];
        this.persist();
        this.go("simulate");
        this.status("Setup imported");
      } catch (error) {
        this.error(error);
      }
    };
    $("nav").innerHTML = ["home" as Page, ...modes].map((p) => navButton(p)).join("");
    $("workspaces").innerHTML = ["home", ...modes]
      .map((p) => `<option value="${p}">${caps(p)}</option>`)
      .join("");
    input("workspaces").onchange = () => this.go(input("workspaces").value as Page);
    input("edition").onchange = () => this.open(this.robot, input("edition").value as Edition);
    $("playback").onclick = () => {
      if (!this.replay) return;
      const r = this.replay;
      r.playing = !r.playing;
      if (r.at === r.frames.length - 1) r.at = 0;
      r.time = performance.now() - 1000 * r.frames[r.at].time;
      this.showFrame();
    };
    input("seek").oninput = () => {
      const r = this.replay;
      if (r) {
        r.playing = false;
        r.at = +input("seek").value;
        this.showFrame();
      }
    };
    $("exitReplay").onclick = () => this.endReplay();
    this.view.onCamera = () => (input("camera").value = "orbit");
    const tick = (time: number) => {
      if (this.page === "mechanics") this.mechanics.tick(time);
      if (this.page === "train") this.train.tick(time);
      const r = this.replay;
      if (r?.playing) {
        let next = r.at;
        while (next + 1 < r.frames.length && r.frames[next + 1].time <= (time - r.time) / 1000)
          next++;
        if (next !== r.at || next === r.frames.length - 1) {
          r.at = next;
          if (r.at === r.frames.length - 1) r.playing = false;
          this.showFrame();
        }
      }
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
    const params = new URLSearchParams(location.search);
    const robot = params.get("robot") || storage("robot");
    const edition =
      params.get("edition") === "build" && !robot?.endsWith("-original") ? "build" : "original";
    void this.open(first(robot), edition, "home");
  }
  error(e: unknown) {
    const text = e instanceof Error ? e.message : String(e);
    $("message").querySelector("span")!.textContent = text;
    show("message", true);
  }
  status(text: string) {
    set("status", text);
  }
  socket(path: string) {
    return new WebSocket(
      `${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/${path}?robot=${this.key}`,
    );
  }
  send(data: unknown) {
    if (this.ws?.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(data));
      return true;
    }
    return false;
  }
  connect() {
    if (this.loading) return;
    const ws = (this.ws = this.socket("ws"));
    this.ready = false;
    set("connection", "Connecting");
    ws.onopen = () => {
      if (this.ws !== ws) return;
      this.retry = 0;
      this.ready = true;
      this.paused = true;
      this.recording = [];
      set("connection", "Simulator online");
      this.initialize();
      if (this.page === "mechanics") this.mechanics.send();
      this.drive.updateDisabled();
    };
    ws.onmessage = (e) => {
      if (this.ws !== ws) return;
      const data = JSON.parse(e.data);
      if (data.type === "error") {
        this.error(data.error);
        this.mechanics.play(false);
        return;
      }
      if (data.type !== "frame" || this.replay) return;
      const frame = data as Frame;
      if (this.page === "simulate" && frame.mode !== "mechanics") {
        this.paused = !!frame.paused;
        if (!this.paused || this.recording.at(-1)?.time !== frame.time) {
          if (frame.time < (this.recording.at(-1)?.time ?? 0)) this.recording = [];
          this.recording.push(frame);
          if (this.recording.length > 2000) this.recording.shift();
        }
        this.drive.frame(frame);
        this.view.frame(frame);
      } else if (
        frame.mode === "mechanics" &&
        (this.page === "mechanics" || this.page === "control")
      ) {
        this.view.frame(frame);
        if (this.page === "mechanics") this.mechanics.frame(frame);
      }
    };
    ws.onclose = () => {
      if (this.ws !== ws) return;
      this.ready = false;
      this.paused = true;
      set("connection", "Simulator offline · reconnecting");
      if (this.page === "simulate") {
        this.drive.stop();
        this.drive.updateDisabled();
        set("scene-status", "Disconnected");
      }
      setTimeout(
        () => {
          if (this.ws === ws) this.connect();
        },
        Math.min(++this.retry * 1000, 8000),
      );
    };
  }
  async refresh() {
    const generation = this.generation,
      seq = ++this.serial;
    const lib = await request<Library>("/api/library/" + this.key);
    if (generation === this.generation && seq === this.serial) this.library = lib;
  }
  async open(robot: Robot, edition: Edition = this.edition, page: Page = this.page) {
    if (this.profile && robot === this.robot && edition === this.edition && !this.loading) return;
    const seq = ++this.generation;
    this.loading = true;
    this.cleanup();
    this.ws?.close();
    this.ws = undefined;
    this.ready = false;
    this.robot = robot;
    this.edition = edition;
    input("edition").value = edition;
    const key = this.key;
    this.library = placeholder();
    this.environment.undo = [];
    this.recording = [];
    this.page = "home";
    this.view.page = "home";
    this.view.rotate(false);
    this.view.world(empty());
    this.view.display();
    show("loader", true);
    set("loader", "Loading model…");
    show("worknav", false);
    show("stamp", false);
    show("message", false);
    show("follow", false);
    show("scene-status", false);
    set("panel", "");
    set("deskname", "Workspaces");
    set("connection", "Loading…");
    document
      .querySelectorAll<HTMLButtonElement>("[data-robot]")
      .forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.robot === robot)));
    try {
      const profile = await request<Profile>("/robots/" + key + "/profile.json");
      if (seq !== this.generation) return;
      if (profile.id !== robot || editionFor(robot, profile.revision) !== edition)
        throw Error("The available assembly does not match the selected model.");
      this.profile = profile;
      await Promise.all([this.view.load(profile, key), this.refresh().catch((e) => this.error(e))]);
      if (seq !== this.generation) return;
      this.gait = structuredClone(profile.gaits[0]);
      this.world = empty();
      try {
        const draft = JSON.parse(storage(key + "-setup") ?? "null") as Setup;
        if (
          draft?.revision === profile.revision &&
          validWorld(draft.world) &&
          validGait(this, draft.gait)
        ) {
          this.gait = draft.gait;
          this.world = draft.world;
        }
      } catch {
        this.status("Could not restore this setup. Loaded defaults.");
      }
      storage("robot", robot);
      const url = new URL(location.href);
      url.searchParams.set("robot", robot);
      url.searchParams.set("edition", edition);
      history.replaceState(null, "", url);
      this.loading = false;
      this.go(page);
      this.connect();
    } catch (e) {
      if (seq !== this.generation) return;
      this.error(e);
      set("loader", "Could not open assembly.");
      set("connection", "Offline");
      $("panel").innerHTML = '<div class="section"><button id="retry">Retry</button></div>';
      $("retry").onclick = () => this.open(robot, edition, page);
    }
  }
  cleanup() {
    this.drive.disconnect();
    this.mechanics.play(false);
    if (this.ready) this.send({ type: "action", action: "pause" });
    this.view.rotate(false);
    this.view.side = "center";
    this.view.highlight = "";
    this.view.onPick = () => {};
    this.view.exploded = 0;
    this.replay = undefined;
    $("panel").inert = false;
    show("timeline", false);
    show("diagram", false);
    $("diagram").replaceChildren();
  }
  go(page: Page) {
    if (this.loading) return;
    this.cleanup();
    this.page = page;
    const url = new URL(location.href);

    history.replaceState(null, "", url);
    this.view.page = page;
    this.view.rest();
    this.view.display();
    const home = page === "home";
    this.paused = true;
    this.recording = [];
    document.documentElement.dataset.page = page;
    $("app").dataset.page = page;
    const p = this.profile,
      revision = p.revision.toUpperCase();
    document.title = `${p.name} · ${home ? "Robot Center" : caps(page)} · Goosnav Labs`;
    set("deskname", home ? "Workspaces" : caps(page));
    set("identity", home ? "Goosnav Labs" : revision + " · " + p.name);
    set("robotname", p.name);
    set("subtitle", revision + "   /   " + p.drives.length + " actuators");
    this.status(
      ["simulate", "train"].includes(page)
        ? this.gait.name + " · " + this.world.obstacles.length + " obstacles"
        : page === "environment"
          ? "Editing current environment"
          : page === "control"
            ? this.edition === "original"
              ? "Simulation model"
              : "Board control"
            : "Drag to rotate · Scroll to zoom",
    );
    show("stamp", home);
    show("worknav", !home);
    input("workspaces").value = page;
    show("return", !home);
    show("scene-status", false);
    show("message", false);
    show("follow", page === "simulate");
    $("panel").scrollTop = 0;
    $("panel").replaceChildren();
    $("work").scrollTop = 0;
    this.view.world(this.world);
    this.view.fit("orbit");
    this.initialize();
    switch (page) {
      case "home": {
        this.view.rotate(!matchMedia("(prefers-reduced-motion: reduce)").matches);
        const stats = [
          ["Model", revision],
          ["Drive axes", p.drives.length],
          ["Rigid bodies", p.bodies.length],
          [
            "Estimated mass",
            num(
              p.bodies.reduce((sum, b) => sum + b.mass, 0),
              2,
            ) + " kg",
          ],
        ];
        $("panel").innerHTML =
          `<nav class="home-actions" aria-label="Workspaces">${modes.map((m) => navButton(m, true)).join("")}</nav>
 <div class="design-links"><a href="/designer" class="button designer-home" id="designer-home"><img src="/icons/design.svg" alt="" width="28"/><span>Robot Designer<small>Create a robot · Evolve designs · BOM</small></span></a><a href="/effectors" id="effector-home" class="button designer-home"><img src="/icons/effector.svg" width="28" alt=""><span>End Effectors<small>Size, test and mount a tool</small></span></a></div>
 <div class="facts"><h3 class="fw-heading">${html(p.name)}</h3><div>${stats

   .map(([k, v]) => `<div class="fact"><span>${html(k)}</span><span>${html(v)}</span></div>`)
   .join("")}</div></div>`;
        $("designer-home").onclick = $("designer-link").onclick;
        break;
      }
      case "mechanics":
        this.mechanics.start();
        break;
      case "environment":
        this.environment.start();
        break;
      case "simulate":
      case "control":
        if (page === "control" && this.edition === "original") originalHardware(this, "control");
        else this.drive.start();
        break;
      case "train":
        this.train.start();
        break;
      case "build":
        build(this);
        break;
    }
    $("panel").scrollTop = 0;
    bindNav(this);
    $("nav")
      .querySelector<HTMLElement>('[aria-current="page"]')
      ?.scrollIntoView({ block: "nearest", inline: "nearest" });
  }
  private initialize() {
    this.send({ type: "world", world: this.world });
    this.send({ type: "gait", gait: this.gait });
    this.send({ type: "action", action: "reset" });
  }
  action(action: "run" | "pause" | "reset" | "step") {
    if (this.replay) return;
    if (!this.ready) {
      this.error("Waiting for the simulator. Check that Robot Center is running.");
      return;
    }
    this.paused = action !== "run";
    if (this.paused) this.drive.stop();
    if (action === "reset") {
      this.recording = [];
      this.view.rest();
      this.view.fit();
    }
    this.send({ type: "action", action });
  }
  persist() {
    const data = this.setup();
    if (storage(this.key + "-setup", JSON.stringify(data)) === null)
      this.status("Use Tools → Export setup to keep edits. Browser storage unavailable.");
  }
  private setup(): Setup {
    return {
      robot: this.robot,
      revision: this.profile.revision,
      version: 1,
      gait: this.gait,
      world: this.world,
    };
  }
  export() {
    if (!this.loading) download(this.setup(), this.profile.revision + "-setup.json");
  }
  worldChanged() {
    storage("design-world", JSON.stringify(this.world));
    this.persist();
    this.status("Environment · " + this.world.obstacles.length + " obstacles");
    this.initialize();
  }
  gaitChanged() {
    this.persist();
    this.send({ type: "gait", gait: this.gait });
    if (this.page === "mechanics") {
      this.mechanics.samples = [];
      this.view.clearPaths();
      this.mechanics.send();
    }
    this.status(this.gait.name + " · " + num(this.gait.params.hz, 2) + " Hz");
  }
  startReplay(frames: Frame[], world: World) {
    if (!frames.length) {
      this.error("No frames recorded.");
      return;
    }
    this.action("pause");
    this.replay = { frames, at: 0, playing: true, time: performance.now() - frames[0].time * 1000 };
    show("timeline", true);
    input("seek").max = String(frames.length - 1);
    $("panel").inert = true;
    this.view.world(world);
    this.showFrame();
    this.view.fit();
    this.status("Replay · " + frames.length + " frames");
  }
  private showFrame() {
    const r = this.replay;
    if (!r) return;
    const f = r.frames[r.at];
    this.view.frame(f);
    this.drive.frame(f);
    set("playback", r.playing ? "Pause" : "Play");
    input("seek").value = String(r.at);
    set("timestamp", num(f.time, 2) + " s");
  }
  endReplay() {
    this.replay = undefined;
    $("panel").inert = false;
    show("timeline", false);
    this.view.world(this.world);
    this.view.rest();
    this.action("reset");
    this.status(this.gait.name);
  }
}

try {
  if (new URLSearchParams(location.search).has("design")) location.replace("/designer");
  else new App();
} catch (error) {
  set("loader", "3D view unavailable. Use a browser with WebGL 2 enabled.");
  set("status", String(error));
}
