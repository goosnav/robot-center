import {
  $,
  input,
  button,
  deg,
  num,
  html,
  set,
  show,
  pressed,
  storage,
  type State,
  type Frame,
} from "./model";
import { nameDialog } from "./shell";
import type { App } from "./main";
import { bindGait, gaitControl } from "./mechanics";
const codes: Record<string, string> = {
  KeyW: "n",
  ArrowUp: "n",
  KeyS: "s",
  ArrowDown: "s",
  KeyA: "w",
  ArrowLeft: "w",
  KeyD: "e",
  ArrowRight: "e",
};
const labels: Record<string, string> = { n: "Forward", s: "Reverse", w: "Left", e: "Right" };
function boardAddress(value: string) {
  const host = value
    .trim()
    .toLowerCase()
    .replace(/^http:\/\//, "")
    .replace(/\/$/, "");
  const local = /^127\.0\.0\.1:(\d{1,5})$/.exec(host);
  if (local && +local[1] > 0 && +local[1] <= 65535)
    return { host, virtual: true, url: `http://${host}/` };
  const physical = host.replace(/:8080$/, "");
  if (!/^(?:[a-z0-9-]+\.local|(?:\d{1,3}\.){3}\d{1,3})$/.test(physical)) return;
  return { host: physical, virtual: false, url: `http://${physical}:8080/` };
}
export class Drive {
  app: App;
  keys = new Map<string, string>();
  latch = false;
  private simulationSpeed = 1;
  private boardSpeed = 0.25;
  private invited?: ReturnType<typeof setTimeout>;
  // The operator may withdraw consent before the board replies to an arm request.
  private requestedArm = false;
  private get speed() {
    return this.app.page === "control" ? this.boardSpeed : this.simulationSpeed;
  }
  socket?: WebSocket;
  state?: State;
  private saving = "";
  received = 0;
  last = 0;
  constructor(app: App) {
    this.app = app;
    const clear = () => this.stop(true);
    window.addEventListener("blur", clear);
    window.addEventListener("pagehide", clear);
    document.addEventListener("visibilitychange", () => {
      if (document.hidden) clear();
    });
    document.addEventListener("keydown", (e) => {
      if (
        !codes[e.code] ||
        e.ctrlKey ||
        e.metaKey ||
        e.altKey ||
        e.repeat ||
        document.querySelector("dialog[open]") ||
        (e.target as Element)?.matches("input,textarea,select,summary") ||
        !this.canDrive()
      )
        return;
      e.preventDefault();
      this.push(e.code, codes[e.code]);
    });
    document.addEventListener("keyup", (e) => {
      if (this.keys.has(e.code)) this.release(e.code);
    });
    setInterval(() => this.pulse(), 100);
  }
  private canDrive() {
    return (
      !this.app.replay &&
      ((this.app.page === "simulate" && this.app.ready) ||
        (this.app.page === "control" &&
          this.app.edition === "build" &&
          this.requestedArm &&
          !document.hidden &&
          !!this.state?.armed &&
          this.state.mine === true &&
          !this.state.fault))
    );
  }
  private push(id: string, direction: string) {
    this.latch = false;
    this.keys.set(id, direction);
    if (this.app.page === "simulate" && this.app.paused) this.app.action("run");
    this.pulse();
  }
  private release(id: string) {
    this.keys.delete(id);
    this.pulse();
  }
  private indicators() {
    const dirs = [...this.keys.values()];
    if (this.latch) dirs.push("n");
    for (const d of Object.keys(labels)) pressed("move-" + d, dirs.includes(d));
    pressed("auto", this.latch);
    return dirs;
  }
  pulse() {
    if (this.app.page === "control" && this.state && performance.now() - this.received > 1700) {
      this.disconnect();
      this.app.error("Telemetry lost. Reconnect before arming.");
      return;
    }
    if (!this.canDrive()) return;
    const dirs = this.indicators(),
      v = (s: string) => (dirs.includes(s) ? this.speed : 0);
    const command = { forward: v("n") - v("s"), turn: v("w") - v("e") };
    if (this.app.page === "control") {
      if (this.socket?.bufferedAmount === 0) this.command({ action: "drive", command });
    } else if (!this.app.paused || dirs.length) this.app.send({ type: "drive", ...command });
  }
  stop(disarm = false) {
    this.requestedArm = false;
    this.keys.clear();
    this.latch = false;
    this.indicators();
    if (this.app.page === "simulate") this.app.send({ type: "drive", forward: 0, turn: 0 });
    if (this.socket?.readyState === WebSocket.OPEN && this.state?.armed && this.state.mine === true)
      this.command({ action: disarm ? "disarm" : "stop" });
    if (this.app.page === "control") this.updateDisabled();
  }
  disconnect() {
    this.stop(true);
    this.socket?.close();
    clearTimeout(this.invited);
    set("invitation", "");
    set("transfer", "");
    this.saving = "";
    this.socket = undefined;
    this.state = undefined;
    if (this.app.page === "control" && $("pair")) {
      show("pair", true);
      show("linked", false);
      button("connect").disabled = input("host").disabled = input("code").disabled = false;
      set("connect", "Connect");
      this.updateBoard();
      $("feedback").replaceChildren();
      set("readings", "Awaiting connection");
      for (const id of ["sensors", "limit", "stored"]) set(id, "");
      input("gait").disabled = false;
      this.updateDisabled();
      this.app.view.rest();
    }
  }
  command(data: unknown) {
    if (this.socket?.readyState === WebSocket.OPEN) this.socket.send(JSON.stringify(data));
  }
  private updateBoard() {
    const address = boardAddress(input("host").value);
    for (const link of document.querySelectorAll<HTMLAnchorElement>(".board-url")) {
      link.hidden = !address;
      if (address) link.href = address.url;
      else link.removeAttribute("href");
    }
    const kind = address?.virtual ? "Virtual" : "Physical";
    $("scene-status").dataset.board = address?.virtual ? "virtual" : "physical";
    set("scene-status", kind + " · Disconnected");
    set("feedback-title", address?.virtual ? "Simulated feedback" : "Servo feedback");
    this.app.status(kind + " board");
  }
  connect() {
    if (this.app.edition !== "build") return;
    const address = boardAddress(input("host").value);
    if (!address) {
      this.app.error("Use a .local name, a LAN IPv4 address or the virtual board URL.");
      return;
    }
    const { host } = address;
    const code = input("code").value.trim();
    this.disconnect();
    storage("host-" + this.app.robot, host);
    button("connect").disabled = input("host").disabled = input("code").disabled = true;
    set("scene-status", (address.virtual ? "Virtual" : "Physical") + " · Connecting");
    set("connect", "Connecting…");
    const socket = (this.socket = this.app.socket("control"));
    socket.onopen = () => {
      if (socket === this.socket) this.command({ action: "connect", host, code });
    };
    socket.onmessage = (e) => {
      if (socket !== this.socket || this.app.page !== "control") return;
      const data = JSON.parse(e.data);
      if (data.type === "invitation") {
        clearTimeout(this.invited);
        set(
          "invitation",
          String(data.code) + " · Enter this code in Board setup or another device within 3 minutes.",
        );
        this.invited = setTimeout(() => set("invitation", ""), 180000);
        return;
      }
      if (data.type === "error") {
        this.saving = "";
        if (this.requestedArm) this.stop(true);
        this.app.error(data.error);
        if (!this.state) this.disconnect();
        return;
      }
      if (data.type !== "state") return;
      const state = data as State;
      if (state.robot !== this.app.robot || (address.virtual && !state.virtual)) {
        this.app.error("Connected robot does not match this profile.");
        this.disconnect();
        return;
      }
      if (state.armed && state.mine && !this.requestedArm && !this.state?.mine) {
        // A late arm acknowledgment after blur, Stop or page hide must not start heartbeats.
        this.command({ action: "disarm" });
      }
      if (this.state?.mine && !state.mine) {
        this.requestedArm = false;
        this.keys.clear();
        this.latch = false;
        this.indicators();
      }
      if (this.saving && state.gaits?.includes(this.saving)) {
        set("transfer", "Stored “" + this.saving + "” on " + host);
        this.saving = "";
      }
      this.state = state;
      this.received = performance.now();
      show("pair", false);
      show("linked", true);
      input("code").value = "";
      this.updateDisabled();
      const status = state.fault
        ? "Fault"
        : state.armed
          ? state.mine === false
            ? "Armed by another controller"
            : "Armed"
          : state.calibrated
            ? "Disarmed"
            : "Calibration required";
      const kind = state.virtual ? "Virtual" : "Physical";
      $("scene-status").dataset.board = state.virtual ? "virtual" : "physical";
      set("scene-status", kind + " · " + status);
      set("feedback-title", state.virtual ? "Simulated feedback" : "Servo feedback");
      this.app.status(kind + " board · " + host);
      set("device", host + " · " + status);
      set("fault", state.fault || "");
      set("arm", state.armed ? "Disarm" : "Arm");
      button("arm").disabled = state.armed
        ? !state.mine
        : this.requestedArm || !state.calibrated || this.app.gait.kind === "jump";
      input("gait").disabled = state.armed || this.requestedArm;
      button("invite").disabled = state.armed || this.requestedArm;
      set(
        "setup-tip",
        state.calibrated
          ? ""
          : "Pair Board setup to assign servo IDs and calibrate. Use Pair another device to get a fresh code.",
      );
      button("store").disabled = state.armed || this.app.gait.kind === "jump" || !!this.saving;
      set("stored", state.gaits?.join(" · ") || "No patterns loaded");
      set("limit", state.rate_limit ? num(state.rate_limit, 2) + " rad/s · Servo rate limit" : "");
      if (this.received - this.last < 65) return;
      this.last = this.received;
      const valid =
        state.positions.length === this.app.profile.drives.length &&
        state.positions.every((x) => x != null && Number.isFinite(x));
      if (valid) this.app.send({ type: "mechanics", joints: state.positions });
      const angle = (v: number | null) => (v == null ? "—" : num(v * deg));
      $("feedback").innerHTML = this.app.profile.drives
        .map(
          (d, i) =>
            `<tr><td>${html(d.name)} · ${html(d.label)}</td><td>${angle(state.positions[i])}</td><td>${angle(state.target[i])}</td><td>${num(state.volts[i])}</td><td>${num(state.temperatures[i], 0)}</td></tr>`,
        )
        .join("");
      set(
        "readings",
        valid
          ? `${num(state.age_ms, 0)} ms · ${state.virtual ? "Virtual angles" : "Measured angles"}`
          : "Missing readings · Pose held",
      );
      set(
        "sensors",
        Object.entries(state.sensors ?? {})
          .map(([k, v]) => k + " · " + (typeof v === "object" ? JSON.stringify(v) : String(v)))
          .join("\n") || "No additional sensors",
      );
    };
    socket.onclose = () => {
      if (socket === this.socket) {
        this.disconnect();
        this.app.error("Control link closed. Verify the robot address and connection.");
      }
    };
    setTimeout(() => {
      if (socket === this.socket && !this.state) {
        this.disconnect();
        this.app.error("No telemetry. Check the robot network and pairing code.");
      }
    }, 10000);
  }
  updateDisabled() {
    for (const b of document.querySelectorAll<HTMLButtonElement>(".motion button"))
      b.disabled =
        b.id === "stop" && (this.state?.armed || this.requestedArm) ? false : !this.canDrive();
    if ($("auto")) button("auto").disabled = !this.canDrive();
  }
  start() {
    const { app } = this;
    const live = app.page === "control";
    if (live) this.boardSpeed = 0.25;
    const host = storage("host-" + app.robot) || app.robot + ".local";
    $("panel").innerHTML = `${
      live
        ? `<div class="section"><form id="pair"><label class="row">Address<input id="host" placeholder="${app.robot}.local" value="${html(host)}" required autocomplete="off" aria-describedby="address-help" autocapitalize="none"></label>
 <p class="muted" id="address-help">Use the board name or IP. For a virtual board, paste its local URL, e.g. 127.0.0.1:8871.</p>
 <label class="row">Pairing code<input id="code" type="password" autocomplete="off" placeholder="First connection"></label>
 <div class="actions"><button class="primary" id="connect">Connect</button><a class="board-url" target="_blank" rel="noreferrer">Board setup ↗</a></div></form>
 <div id="linked" hidden><p id="device"></p><p class="warning" id="fault"></p>
 <div class="actions"><button id="arm">Arm</button><button id="disconnect">Disconnect</button><button id="store">Store gait…</button></div>
<p id="transfer" role="status"></p>
 <p class="muted" id="setup-tip"></p>
 <div class="actions"><button id="invite">Pair another device</button><a class="board-url" target="_blank" rel="noreferrer">Board setup ↗</a></div>
 <p id="invitation" role="status"></p></div>
 </div>`
        : `<div class="section"><div class="actions transport"><button id="run" class="primary">Run</button><button id="step">Step</button><button id="reset">Reset</button><button id="replay">Replay</button></div></div>`
    }
 ${gaitControl(!live)}
 <div class="section">
 <label class="actions">Speed<input id="speed" type="range" min="5" max="100" step="5" value="${this.speed * 100}"><output id="pct">${Math.round(this.speed * 100)}%</output></label>
 <div class="motion">
 ${Object.entries(labels)
   .map(
     ([id, label]) =>
       `<button id="move-${id}" class="${id}" aria-label="${label}" title="Hold to move ${label.toLowerCase()}">${({ n: "▲", s: "▼", w: "◀", e: "▶" } as Record<string, string>)[id]}<span>${label}</span></button>`,
   )
   .join("")}
 <button class="stop" id="stop">Stop</button></div>
 ${live ? "" : `<button id="auto">Continuous forward</button>`}
 <p class="muted desktop">Hold WASD or arrow keys to move. Space to stop.</p></div>
 ${
   live
     ? `<h3 id="feedback-title" class="fw-heading">Servo feedback</h3><div class="section"><table><thead><tr><th>Drive</th><th>°</th><th>Set °</th><th>V</th><th>°C</th></tr></thead><tbody id="feedback"></tbody></table><p id="readings">Awaiting connection</p><p id="limit"></p><p id="sensors"></p><details><summary>Onboard gaits</summary><p id="stored"></p></details></div>`
     : `<h3 class="fw-heading">Simulation</h3><div class="section"><div id="meters"></div><section id="support-strip"></section><button data-page="environment">Edit environment…</button></div>`
 }`;
    bindGait(app);
    this.updateDisabled();
    if (live) {
      show("scene-status", true);
      input("host").oninput = () => this.updateBoard();
      this.updateBoard();
      $("invite").onclick = () => this.command({ action: "invite" });
      $("pair").onsubmit = (e) => {
        e.preventDefault();
        this.connect();
      };
      $("disconnect").onclick = () => this.disconnect();
      $("store").onclick = () =>
        nameDialog(
          this.state?.virtual ? "Store on virtual board" : "Store on robot",
          app.gait.name + " copy",
          async (name) => {
            if (!this.state || this.state.armed || this.socket?.readyState !== WebSocket.OPEN)
              throw Error("Connect and disarm to transfer a gait.");
            if (this.state.gaits?.includes(name))
              throw Error("Choose a new name. This gait is already on the robot.");
            this.saving = name;
            set("transfer", "");
            this.command({ action: "save_gait", gait: { ...app.gait, name } });
          },
        );
      $("arm").onclick = () => {
        if (this.state?.armed) {
          this.stop(true);
          return;
        }
        if (this.requestedArm) return;
        this.requestedArm = true;
        button("arm").disabled = button("invite").disabled = input("gait").disabled = true;
        this.updateDisabled();
        this.command({ action: "arm", gait: app.gait });
      };
      input("gait").addEventListener("change", () => {
        if (this.state) button("arm").disabled = !this.state.calibrated || app.gait.kind === "jump";
      });
    } else {
      $("run").onclick = () => app.action(app.paused ? "run" : "pause");
      $("step").onclick = () => app.action("step");
      $("reset").onclick = () => app.action("reset");
      $("auto").onclick = () => {
        this.latch = !this.latch;
        if (this.latch && app.paused) app.action("run");
        this.pulse();
      };
      $("replay").onclick = () => app.startReplay([...app.recording], app.world);
      button("replay").disabled = true;
    }
    input("speed").oninput = () => {
      const value = +input("speed").value / 100;
      if (live) this.boardSpeed = value;
      else this.simulationSpeed = value;
      set("pct", input("speed").value + "%");
    };
    for (const dir of Object.keys(labels)) {
      const b = button("move-" + dir);
      b.onpointerdown = (e) => {
        if (e.button !== 0 || !this.canDrive()) return;
        e.preventDefault();
        b.setPointerCapture(e.pointerId);
        this.push(String(e.pointerId), dir);
      };
      b.onpointerup =
        b.onpointercancel =
        b.onlostpointercapture =
          (e) => {
            if (this.keys.has(String(e.pointerId))) this.release(String(e.pointerId));
          };
      b.onkeydown = (e) => {
        if (e.key === "Enter" && !e.repeat && this.canDrive()) this.push("enter", dir);
      };
      b.onkeyup = b.onblur = () => this.release("enter");
      b.oncontextmenu = (e) => e.preventDefault();
    }
    $("stop").onclick = () => {
      if (this.state?.armed && this.state.mine === false) this.command({ action: "stop" });
      else this.stop();
    };
  }
  frame(f: Frame) {
    const m = f.metrics;
    const replay = !!this.app.replay;
    if (!replay && m.fallen && (this.latch || this.keys.size)) this.stop();
    set("run", this.app.paused ? "Run" : "Pause");
    button("step").disabled = !this.app.paused;
    button("replay").disabled = this.app.recording.length < 2 || replay;
    show("scene-status", true);
    set(
      "scene-status",
      `${replay ? "Replay" : m.fallen ? "Fallen" : this.app.paused ? "Paused" : "Simulating"} · ${num(f.time, 2)} s`,
    );
    if (performance.now() - this.last < 80 && !this.app.paused && !replay) return;
    this.last = performance.now();
    const values = [
      ["Travel", num(m.distance * 100) + " cm"],
      ["Speed", num(m.speed * 100) + " cm/s"],
      ["Lateral", num(m.lateral * 100) + " cm"],
      ["Heading", num(m.yaw * deg) + "°"],
      ["Roll", num(m.roll * deg) + "°"],
      ["Pitch", num(m.pitch * deg) + "°"],
      ["Slip", num(m.slip * 100) + " cm"],
      ["Work", num(m.energy, 2) + " J"],
      ["Contact events", String(m.steps)],
      ["Flight max", num(m.flight * 1000, 0) + " ms"],
      ["Pivot error", num(m.closure * 1000, 3) + " mm"],
      [
        "On ground",
        m.contacts
          .map((c, i) => (c ? capsSide(this.app.profile, i) : ""))
          .filter(Boolean)
          .join(" + ") || "—",
      ],
    ];
    $("meters").innerHTML = values
      .map(([label, v]) => `<div>${label}<strong>${html(v)}</strong></div>`)
      .join("");
    const history = $("support-strip");
    const frames = this.app.replay ? this.app.replay.frames : this.app.recording;
    const recent = frames
      .slice(
        Math.max(0, (this.app.replay?.at ?? frames.length - 1) - 55),
        (this.app.replay?.at ?? frames.length - 1) + 1,
      )
      .filter((frame) => frame.time > 0 && frame.time >= f.time - 2);
    if (recent.length) {
      const single = recent.filter(
        (sample) => sample.metrics.contacts.filter(Boolean).length === 1,
      ).length;
      const width = 232 / recent.length;
      const tracks = [0, 1].map((i) => {
        const y = i * 15;
        return (
          '<text x="0" y="' +
          (y + 10) +
          '" fill="currentColor">' +
          capsSide(this.app.profile, i) +
          '</text><rect x="17" y="' +
          y +
          '" width="232" height="11" fill="currentColor" opacity=".10"/>' +
          recent
            .map((frame, j) =>
              frame.metrics.contacts[i]
                ? '<rect x="' +
                  (17 + j * width) +
                  '" y="' +
                  y +
                  '" width="' +
                  width +
                  '" height="11" fill="' +
                  (capsSide(this.app.profile, i) === "L" ? "#36818a" : "#ae5e22") +
                  '"/>'
                : "",
            )
            .join("")
        );
      });
      history.innerHTML =
        "<div>Single support · " +
        num((single * 100) / recent.length, 0) +
        "% · last " +
        num(Math.min(2, f.time), 1) +
        ' s</div><svg style="width:100%;margin-top:5px" role="img" aria-label="Foot contact history. Filled marks indicate ground contact." viewBox="0 0 250 28" shape-rendering="crispEdges">' +
        tracks.join("") +
        "</svg>";
    } else history.replaceChildren();
  }
}
function capsSide(p: App["profile"], i: number) {
  return p.bodies.find((b) => b.name === p.soles[i])?.side === "left" ? "L" : "R";
}
