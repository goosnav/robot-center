import {
  $,
  input,
  button,
  html,
  num,
  caps,
  download,
  set,
  request,
  versions,
  type Robot,
} from "./model";
import { inventoryButton } from "./materials";
import type { App } from "./main";
import { dialog, closeDialog } from "./shell";
import qrcode from "qrcode-generator";

const bytes = (s: string) => new TextEncoder().encode(s);
const hex = (b: ArrayBuffer) =>
  [...new Uint8Array(b)].map((n) => n.toString(16).padStart(2, "0")).join("");
const random = (count: number) => hex(crypto.getRandomValues(new Uint8Array(count)).buffer);
function qr(data: string) {
  const code = qrcode(0, "M");
  code.addData(data);
  code.make();
  return `<img src="${code.createDataURL(4, 12)}" alt="" width="130" height="130">`;
}
function provision(robot: Robot, revision: string) {
  dialog(
    "Prepare card · " + revision.toUpperCase(),
    `<form id="provision" autocomplete="off"><p>Flash the Robot Center image first. These settings create a private file for its boot volume.</p>
 <label class="row">Device name<input id="name" value="${robot}" required minlength="2" maxlength="26"></label>
 <label class="row">Country code<input id="country" value="US" minlength="2" maxlength="2" required></label>
 <label class="row">Home Wi-Fi<input id="ssid" autocomplete="off" maxlength="32" placeholder="Optional · WPA2"></label>
 <label class="row">Passphrase<input type="password" id="passphrase" autocomplete="new-password"></label>
 <label class="row">SSH public key<input id="publickey" placeholder="Optional · ssh-ed25519"></label>
 <p>Leave Wi-Fi blank to use the robot’s own network. Your passphrase stays in this browser.</p>
 <p class="warning" id="problem" role="alert"></p><button class="primary" id="generate">Generate configuration</button></form>`,
  );
  $("provision").onsubmit = async (e) => {
    e.preventDefault();
    button("generate").disabled = true;
    try {
      if (!crypto.subtle) throw Error("Open Robot Center on localhost or HTTPS to provision a card.");
      const name = input("name").value.trim().toLowerCase(),
        country = input("country").value.toUpperCase();
      if (!/^[a-z0-9][a-z0-9-]{0,24}[a-z0-9]$/.test(name))
        throw Error("Use 2–26 letters, digits or interior hyphens.");
      if (!/^[A-Z]{2}$/.test(country)) throw Error("Use your two-letter country code.");
      const ssid = input("ssid").value,
        pass = input("passphrase").value,
        pub = input("publickey").value.trim();
      const code = random(6),
        ap_key = random(12);
      const seed: Record<string, string> = {
        robot,
        revision,
        name,
        country,
        ap_key,
        pair_digest: hex(await crypto.subtle.digest("SHA-256", bytes(code))),
      };
      if (ssid || pass) {
        if (!ssid || bytes(ssid).length > 32 || /\p{C}/u.test(ssid))
          throw Error("Enter a Wi-Fi name of 1–32 bytes.");
        if (bytes(pass).length < 8 || bytes(pass).length > 63)
          throw Error("Enter a WPA2 passphrase of 8–63 bytes.");
        const key = await crypto.subtle.importKey("raw", bytes(pass), "PBKDF2", false, [
          "deriveBits",
        ]);
        seed.ssid = ssid;
        seed.wifi_psk = hex(
          await crypto.subtle.deriveBits(
            { name: "PBKDF2", salt: bytes(ssid), iterations: 4096, hash: "SHA-1" },
            key,
            256,
          ),
        );
      }
      if (pub) {
        const [type, key] = pub.split(/\s+/);
        if (type !== "ssh-ed25519" || !/^AAAAC3NzaC1lZDI1NTE5AAAAI[A-Za-z0-9+/]{43}$/.test(key))
          throw Error("Paste an OpenSSH Ed25519 public key.");
        seed.ssh = type + " " + key;
      }
      if (!document.getElementById("generate")) return;
      const address = `http://${name}.local:8080/`;
      $("sheet").innerHTML =
        `<p>Copy <strong>robot.json</strong> alongside <strong>ROBOT.TXT</strong> on the card. Eject it and boot the robot. Keep this file private and remove the local copy after setup.</p><button class="primary" id="download">Download robot.json</button>
 <p>Keep these codes until paired. ${ssid ? "Try home Wi-Fi first. " : ""}Use the left code to join the robot hotspot and the right code to pair a phone.</p>
 <div class="codes"><div>${qr(`WIFI:T:WPA;S:Robot-${name};P:${ap_key};;`)}<strong>Robot-${name}</strong><div>${ap_key}</div></div>
 <div>${qr(address + "#pair=" + code)}<strong>Pair once</strong><div>${code}</div></div></div>
 <p>Open <a href="${address}" target="_blank" rel="noreferrer">${address}</a> or <a target="_blank" rel="noreferrer" href="http://10.42.0.1:8080/">10.42.0.1:8080</a> on the hotspot. Invite more devices from a paired browser.</p>
 <div class="actions end"><button id="done">Done</button></div>`;
      $("download").onclick = () => download(seed, "robot.json");
      $("done").onclick = closeDialog;
    } catch (err) {
      set("problem", String(err));
      if ($("generate")) button("generate").disabled = false;
    }
  };
}
export function originalHardware(app: App, page: "control" | "build") {
  const revision = versions[app.robot].build.toUpperCase();
  const active = app.profile.revision.toUpperCase();
  const node = document.createElement("div");
  node.className = "section";
  node.innerHTML = `<p><strong>${active} · Original CAD</strong></p>
 <p>This model is for simulation. ${page === "control" ? "Le Potato control and physical calibration are available for" : "The print kit, wiring guide and board image are for"} ${revision}.</p>
 <button id="switch-build" class="primary">Switch to ${revision} · Print revision</button>
 ${page === "control" ? `<button data-page="simulate">Simulate ${active}</button>` : ""}`;
  $("panel").prepend(node);
  $("switch-build").onclick = () => app.open(app.robot, "build", page);
}
export function build(app: App) {
  const { profile: p, view, robot, key } = app;
  const original = app.edition === "original";
  $("panel").innerHTML =
    `<div id="inventory" hidden class="section"></div><div class="section"><label class="actions">Explode<input id="explode" type="range" min="0" max="1.8" step=".02" value="0"><output id="spread">0%</output></label>
 <div id="parts">${p.bodies.map((b) => `<button class="item" data-body="${html(b.name)}" aria-pressed="false"><span>${b.side === "center" ? "" : caps(b.side) + " "} ${html(b.label)}</span><span>${num(b.mass * 1000)} g</span></button>`).join("")}</div>
 <p id="partinfo" class="muted">Select a body to identify it. Mass estimates include attached components.</p></div>
 <div id="components"></div>
<h3 class="fw-heading">Files</h3>
 <div class="section"><a href="/api/model/${key}" download>Model bundle · ZIP with meshes</a><div class="actions"><a href="/robots/${key}/robot.urdf" download>URDF</a><a href="/robots/${key}/scene.xml" download>MuJoCo XML</a><a href="/robots/${key}/profile.json" download>Profile</a></div>
 ${
   original
     ? "</div>"
     : `<div id="buildfiles">Checking for the engineering kit…</div></div>
 <h3 class="fw-heading">Le Potato</h3>
 <div class="section"><p>Flash Robot Center 0.1.1 for Le Potato to a microSD card. Mount the volume containing ROBOT.TXT.</p>
 <div class="actions"><a href="https://github.com/goosnav/robot-center/releases/tag/brain-v0.1.1" rel="noreferrer" target="_blank">Download image ↗</a><button id="configure">Prepare card…</button></div>
 <p>Use the LX-16A BusLinker V2.5. Follow the kit wiring diagram for separate motor and board power. Check cold fit and pivot travel with power off. Support the chassis before calibrating each drive on the board.</p>
 <a target="_blank" rel="noreferrer" href="http://${robot}.local:8080/">${robot}.local:8080 ↗</a></div>`
 }`;
  void inventoryButton($("inventory"), key, p.revision, original);
  input("explode").oninput = () => {
    view.exploded = +input("explode").value;
    set("spread", num(view.exploded * 100, 0) + "%");
    view.rest();
    view.fit();
  };
  const items = $("parts").querySelectorAll<HTMLButtonElement>("button");
  view.onPick = (key) => {
    view.highlight = view.highlight === key ? "" : key;
    view.display();
    items.forEach((b) => {
      b.setAttribute("aria-pressed", String(view.highlight === b.dataset.body));
      if (view.highlight === b.dataset.body) b.scrollIntoView({ block: "nearest" });
    });
    const body = p.bodies.find((b) => b.name === view.highlight);
    $("components").innerHTML = body?.materials?.length
      ? '<h3 class="fw-heading">Attached parts</h3><div class="inventory">' +
        body.materials
          .map((m) => `<div><span style="color:${html(m.color)}">■</span> ${html(m.label)}</div>`)
          .join("") +
        "</div>"
      : "";
    set(
      "partinfo",
      body
        ? body.name +
            " · " +
            (body.joint ? (body.joint.driven ? "Driven" : "Passive") + " pivot" : "Base") +
            " · " +
            body.mesh
        : "Mass estimates include attached components.",
    );
  };
  items.forEach((b) => (b.onclick = () => view.onPick(b.dataset.body!)));
  if (original) {
    originalHardware(app, "build");
    return;
  }
  $("configure").onclick = () => provision(robot, p.revision);
  request<{ available: boolean; files: { label: string; url: string }[] }>("/api/build/" + key)
    .then((info) => {
      if (app.page !== "build" || key !== app.key) return;
      const files = info.files.filter(
        (f) => new URL(f.url, location.href).origin === location.origin,
      );
      $("buildfiles").innerHTML =
        info.available && files.length
          ? files.map((f) => `<a href="${html(f.url)}" download>${html(f.label)}</a>`).join("<br>")
          : "Print files and assembly instructions are in the private Engineering checkout.";
    })
    .catch((e) => {
      if (app.page === "build" && app.key === key) set("buildfiles", String(e));
    });
}
