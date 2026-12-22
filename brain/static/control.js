"use strict";
const $ = (id) => document.getElementById(id),
  buttons = [...document.querySelectorAll("[data-drive]")],
  rad = Math.PI / 180;
let unit,
  setup,
  token = "",
  socket,
  active = null,
  owned = false,
  attempt = false,
  fault = null,
  offline = true;
const displayError = (message) => {
  $("error").hidden = !message;
  $("error").textContent = message || "";
};
const coords = (v) => (v == null ? "—" : (v / rad).toFixed(1) + "°");
function ready(armed, calibrated) {
  $("status").textContent = offline
    ? "Disconnected"
    : armed
      ? owned
        ? "Armed"
        : "In use"
      : calibrated
        ? "Stopped"
        : "Setup needed";
  $("arm").disabled = offline || armed || !calibrated || attempt;
  $("gait").disabled = armed;
  $("poweroff").disabled = armed || offline || unit.virtual;
  $("direct").disabled = armed || offline || !unit.radio;
  $("home").disabled = armed || offline || !setup?.home;
  $("upload").querySelector("button").disabled = armed || offline;
  for (let b of buttons) b.disabled = offline || !owned || !armed;
  for (let b of $("setup").querySelectorAll("button"))
    b.disabled = offline || armed;
}
async function call(route, data, auth = true) {
  const headers = {};
  if (auth) headers.Authorization = "Bearer " + token;
  if (data) headers["Content-Type"] = "application/json";
  const result = await fetch("/api/" + route, {
    method: data ? "POST" : "GET",
    headers,
    body: data ? JSON.stringify(data) : undefined,
  });
  if (result.status === 401) forget();
  if (!result.ok)
    throw Error((await result.json()).detail || result.statusText);
  return route === "camera.jpg" ? result.blob() : result.json();
}
function execute(task) {
  return async (event) => {
    event.preventDefault();
    displayError("");
    try {
      await task();
    } catch (error) {
      displayError(error.message);
    }
  };
}
function options(names) {
  const select = $("gait");
  if (
    names.length === select.length &&
    names.every((n, i) => select.options[i].value === n)
  )
    return;
  const selected = select.value;
  select.replaceChildren(...names.map((n) => new Option(n, n)));
  if (names.includes(selected)) select.value = selected;
}
function render(state) {
  if (!state.mine) {
    owned = false;
    if (active) cancel();
  }
  if (attempt && state.mine) {
    owned = true;
    attempt = false;
    drive();
  }
  options(state.gaits);
  ready(state.armed, state.calibrated);
  if (state.fault !== fault) displayError(state.fault);
  fault = state.fault;
  $("rate").textContent =
    "Joint speed limit · " + state.rate_limit.toFixed(2) + " rad/s";
  $("age").textContent =
    state.age_ms == null
      ? "Read centers to get feedback."
      : "Oldest measurement · " + (state.age_ms / 1000).toFixed(1) + " s ago";
  $("joints").replaceChildren(
    ...setup.drives.map((d, i) => {
      const row = document.createElement("tr");
      for (let value of [
        d.name,
        coords(state.positions[i]),
        coords(state.target[i]),
        state.volts[i]?.toFixed(2) ?? "—",
        state.temperatures[i] ?? "—",
      ])
        row.insertCell().textContent = value;
      return row;
    }),
  );
  $("imu").textContent = Object.values(state.sensors.imu)
    .map((m) => m.xyz.map((x) => x.toFixed(2)).join("  ") + " " + m.unit)
    .join(" · ");
  $("photo").hidden = !state.sensors.camera;
}
function send(body) {
  if (socket?.readyState === WebSocket.OPEN) socket.send(JSON.stringify(body));
}
function drive() {
  if (!owned || document.hidden || socket?.bufferedAmount > 0) return;
  const [forward, turn] = (active?.dataset.drive || "0,0")
    .split(",")
    .map((x) => (Number(x) * $("scale").value) / 100);
  send({ action: "drive", command: { forward, turn } });
}
function cancel() {
  if (active) active.ariaPressed = "false";
  active = null;
  drive();
}
function stop(force = false) {
  if (owned || attempt || force) send({ action: "stop" });
  owned = attempt = false;
  cancel();
}
function forget() {
  stop();
  token = "";
  socket?.close();
  try {
    localStorage.removeItem("brain-token");
  } catch {}
  $("paired").hidden = true;
  $("pair").hidden = false;
}
function connect() {
  if (!token) return;
  const peer = new WebSocket(
    (location.protocol === "https:" ? "wss://" : "ws://") +
      location.host +
      "/api/ws",
  );
  socket = peer;
  peer.onopen = () => peer.send(JSON.stringify({ token }));
  peer.onmessage = (event) => {
    if (peer !== socket) return;
    const data = JSON.parse(event.data);
    offline = false;
    if (data.type === "error") {
      attempt = owned = false;
      displayError(data.error);
    } else render(data);
  };
  peer.onclose = (event) => {
    if (peer !== socket) return;
    owned = attempt = false;
    cancel();
    offline = true;
    ready(false, false);
    if (event.code === 4401) forget();
    else if (token) setTimeout(connect, 1500);
  };
}
async function enter() {
  setup = await call("setup");
  $("connection").textContent =
    "Switching disconnects this page. Rejoin Robot-" +
    unit.name +
    " or your saved network, then open http://" +
    unit.name +
    ".local:8080/." +
    (setup.home
      ? ""
      : " Add home Wi-Fi by preparing a new card configuration.");
  $("pair").hidden = true;
  $("paired").hidden = false;
  $("setup").open = !setup.calibration.length;
  options(setup.gaits.map((g) => g.name));
  $("qualified").checked = setup.rate_limit > 2;
  $("servo").replaceChildren(
    ...setup.drives.map((d, i) => new Option(i + 1 + " · " + d.name, i + 1)),
  );
  $("limits").replaceChildren(
    ...setup.drives.map((d, i) => {
      const row = document.createElement("tr"),
        saved = setup.calibration[i];
      row.insertCell().textContent = d.name;
      for (let key of ["zero", "sign", "min", "max"]) {
        const field = document.createElement(
          key === "sign" ? "select" : "input",
        );
        field.id = key + i;
        field.setAttribute("aria-label", d.name + " " + key);
        if (key === "sign")
          field.append(
            new Option("±", ""),
            new Option("+", "1"),
            new Option("−", "-1"),
          );
        else {
          field.type = "number";
          field.step = key === "zero" ? "1" : "any";
          field.min = key === "zero" ? 1 : key === "min" ? d.min / rad : 0.24;
          field.max =
            key === "zero" ? 999 : key === "max" ? d.max / rad : -0.24;
        }
        field.required = true;
        if (saved)
          field.value = ["min", "max"].includes(key)
            ? saved[key] / rad
            : saved[key];
        row.insertCell().appendChild(field);
      }
      return row;
    }),
  );
  ready(false, !!setup.calibration.length);
  connect();
}
$("pair").onsubmit = execute(async () => {
  token = (await call("pair", { code: $("code").value }, false)).token;
  $("code").value = "";
  try {
    localStorage.setItem("brain-token", token);
  } catch {
    displayError(
      "Storage unavailable. Pair another device before closing this tab.",
    );
  }
  await enter();
});
$("invite").onclick = execute(async () => {
  const invite = await call("invite", {});
  $("ticket").textContent = invite.code + " · 3 min";
  setTimeout(() => ($("ticket").textContent = ""), 180000);
});
$("forget").onclick = () => {
  if (confirm("Remove this device? You will need a fresh code to reconnect."))
    forget();
};
$("scale").oninput = () => {
  $("speed").value = $("scale").value + "%";
  drive();
};
$("stop").onclick = () => stop(true);
for (const mode of ["direct", "home"]) {
  $(mode).onclick = execute(async () => {
    if (!confirm("Switch Wi-Fi and disconnect the current session?")) return;
    await call("network", { mode });
    $("network").textContent =
      mode === "home"
        ? "Joining saved Wi-Fi. The hotspot returns if this fails."
        : "Starting Robot-" +
          unit.name +
          ". Join it and open http://10.42.0.1:8080/.";
  });
}
$("poweroff").onclick = execute(async () => {
  if (
    confirm(
      "Chassis supported and motor switch OFF? Shut down this robot computer?",
    )
  ) {
    await call("poweroff", { motors_off: true });
    displayError(
      "Shutdown requested. Wait for the board to halt before disconnecting.",
    );
  }
});
$("arm").onclick = () => {
  displayError("");
  attempt = true;
  $("arm").disabled = true;
  send({ action: "arm", gait: $("gait").value });
};
$("assign").onclick = execute(async () => {
  const id = Number($("servo").value);
  if (
    confirm(
      "Only one servo connected? Write ID " + id + " and clear calibration?",
    )
  ) {
    await call("command", { action: "assign", id, isolated: true });
    $("assigned").textContent = "ID " + id + " verified";
    $("verified").checked = false;
    $("qualified").checked = false;
  }
});
$("release").onclick = execute(async () => {
  if (confirm("Chassis supported? Releasing torque can cause a fall."))
    await call("command", { action: "release" });
});
$("scan").onclick = execute(async () => {
  const result = await call("command", { action: "scan" });
  result.raw.forEach((v, i) => ($("zero" + i).value = v));
});
$("calibrate").onsubmit = execute(async () => {
  const drives = setup.drives.map((d, i) => ({
    name: d.name,
    zero: Number($("zero" + i).value),
    sign: Number($("sign" + i).value),
    min: Number($("min" + i).value) * rad,
    max: Number($("max" + i).value) * rad,
  }));
  await call("command", {
    action: "calibrate",
    verified: $("verified").checked,
    qualified: $("qualified").checked,
    drives,
  });
  $("setup").open = false;
});
$("upload").onsubmit = execute(async () => {
  const file = $("file").files[0];
  if (file.size > 126000)
    throw Error("Choose a gait JSON smaller than 126 KB.");
  const gait = JSON.parse(await file.text());
  const result = await call("command", { action: "save_gait", gait });
  options(result.gaits);
  $("gait").value = gait.name.trim();
  $("saved").textContent = "Saved · " + $("gait").value;
});
$("photo").onclick = execute(async () => {
  const frame = await call("camera.jpg");
  URL.revokeObjectURL($("view").src);
  $("view").src = URL.createObjectURL(frame);
  $("view").hidden = false;
});
for (const b of buttons) {
  function start() {
    if (!active && owned) {
      active = b;
      b.ariaPressed = "true";
      drive();
    }
  }
  b.onpointerdown = (event) => {
    b.setPointerCapture(event.pointerId);
    start();
  };
  b.onmousedown = (event) => event.preventDefault();
  b.onkeydown = (event) => {
    if (["Enter", " "].includes(event.key)) {
      event.preventDefault();
      if (!event.repeat) start();
    }
  };
  b.onlostpointercapture =
    b.onpointerup =
    b.onpointercancel =
    b.onkeyup =
    b.onblur =
      () => {
        if (b === active) cancel();
      };
  b.oncontextmenu = (event) => event.preventDefault();
}
window.addEventListener("keydown", (e) => {
  if (e.key === "Escape") stop(true);
});
window.addEventListener("blur", () => stop());
window.addEventListener("pagehide", () => stop());
document.addEventListener("visibilitychange", () => {
  if (document.hidden) stop();
});
setInterval(drive, 100);
(async () => {
  const code = new URLSearchParams(location.hash.slice(1)).get("pair");
  if (code) history.replaceState(null, "", "/");
  unit = await call("status", null, false);
  $("direct").closest("details").hidden = !unit.radio;
  $("poweroff").hidden = unit.virtual;
  $("control-heading").textContent = unit.virtual
    ? "Virtual servo bus · no physical motion"
    : "Physical control";
  $("direction").textContent =
    (unit.forwardSign === -1 ? "Forward · −X" : "Forward · +X") +
    (unit.robot === "fb" ? " · toward the roll mounts" : "");
  $("revision").textContent = unit.revision;
  try {
    token = localStorage.getItem("brain-token") || "";
  } catch {}
  if (token) await enter();
  else {
    $("pair").hidden = false;
    if (code) {
      $("code").value = code;
      $("pair").requestSubmit();
    }
  }
})().catch((e) => displayError(e.message));
