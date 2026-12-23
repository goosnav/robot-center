// Browser smoke tests use the real MuJoCo service with disposable jobs and a synthetic board.
// Run npm run test:ui after setting up the project's Python environment and installing Chrome.
import assert from "node:assert/strict";
import { spawn, execFileSync } from "node:child_process";
import { existsSync } from "node:fs";
import { mkdtemp, rm } from "node:fs/promises";
import { createInterface } from "node:readline";
import { once } from "node:events";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { fileURLToPath } from "node:url";
import { setTimeout as wait } from "node:timers/promises";
import { chromium } from "playwright-core";
import { designJourney } from "./design.mjs";

const root = fileURLToPath(new URL("../../", import.meta.url));
const venv = join(root, ".venv", process.platform === "win32" ? "Scripts/python.exe" : "bin/python");
const python = process.env.PYTHON || (existsSync(venv) ? venv : "python3");
const data = await mkdtemp(join(tmpdir(), "robot-center-test-"));
const server = spawn(
  python,
  [
    "-u",
    "-c",
    `
import socket,uvicorn
s=socket.socket()
s.bind(("127.0.0.1",0))
print(s.getsockname()[1])
uvicorn.Server(uvicorn.Config("center.api:app",log_level="error")).run(sockets=[s])
`,
  ],
  {
    cwd: root,
    env: { ...process.env, ROBOT_CENTER_DATA: data, ROBOT_ENGINEERING: data },
    stdio: ["ignore", "pipe", "inherit"],
  },
);
const closed = once(server, "exit");
let browser;
const issues = [];
try {
  const stream = createInterface({ input: server.stdout });
  const port = await Promise.race([
    once(stream, "line").then(([v]) => Number(v)),
    closed.then(() => 0),
  ]);
  assert(port, "Could not start the Python service");
  const url = "http://127.0.0.1:" + port;
  for (let i = 0; i < 100; i++) {
    if (
      await fetch(url + "/health/ready")
        .then((r) => r.ok)
        .catch(() => false)
    )
      break;
    assert(i < 99 && server.exitCode === null, "Simulator did not start");
    await wait(150);
  }
  browser = await chromium.launch({
    channel: process.env.CHROMIUM_CHANNEL || "chrome",
    args: ["--enable-unsafe-swiftshader"],
  });
  const desktop = await browser.newPage({
    viewport: { width: 1180, height: 760 },
    reducedMotion: "reduce",
  });
  const mobile = await browser.newPage({
    viewport: { width: 390, height: 844 },
    hasTouch: true,
    isMobile: true,
    reducedMotion: "reduce",
  });
  for (const p of [desktop, mobile]) {
    p.setDefaultTimeout(10000);
    p.on("pageerror", (e) => issues.push(e.message));
    p.on("response", (r) => {
      if (r.status() >= 400) issues.push(r.url() + " " + r.status());
    });
  }
  const nav = async (page) =>
    desktop
      .locator('button[data-page="' + page + '"]:visible')
      .first()
      .click();
  const click = (s) => desktop.click(s);
  const load = async (page, robot) => {
    await page.goto(url + "/?robot=" + robot);
    await page.waitForFunction(() =>
      document.getElementById("connection").textContent.includes("online"),
    );
    await page.waitForSelector("#loader", { state: "hidden" });
  };
  const checkVersion = async (page, edition, revision) => {
    await page.waitForFunction(
      (rev) =>
        document.getElementById("subtitle").textContent.includes(rev) &&
        document.getElementById("connection").textContent.includes("online"),
      revision,
      { timeout: 30000 },
    );
    assert.equal(await page.inputValue("#edition"), edition);
    assert(await page.locator("#heading").isVisible());
  };
  await load(desktop, "hm");
  await checkVersion(desktop, "original", "HM-V1");
  assert.equal(await desktop.locator("#density, #menulist, .mainmenu details").count(), 0);
  assert.deepEqual(
    await desktop.locator("#edition option").evaluateAll((opts) => opts.map((o) => o.value)),
    ["original", "build"],
  );
  await click("#appearance");
  assert.doesNotMatch(await desktop.innerText("#sheet"), /Density/);
  await click("#finish");
  await click("#utilities");
  const [setup] = await Promise.all([desktop.waitForEvent("download"), click("#export-setup")]);
  assert.match(setup.suggestedFilename(), /-setup\.json$/);
  await click("#utilities");
  await click("#export-gait");
  const [single] = await Promise.all([desktop.waitForEvent("download"), click("#submit-name")]);
  assert.match(single.suggestedFilename(), /-gait\.json$/);
  const [chooser] = await Promise.all([
    desktop.waitForEvent("filechooser"),
    desktop.keyboard.press("Control+o"),
  ]);
  await chooser.setFiles([]);
  const [saved] = await Promise.all([
    desktop.waitForEvent("download"),
    desktop.keyboard.press("Control+s"),
  ]);
  assert.equal(saved.suggestedFilename(), setup.suggestedFilename());
  console.log("Tools · setup, gait, appearance and shortcuts passed");
  await nav("control");
  assert.equal(await desktop.locator("#connect, #arm").count(), 0);
  assert(await desktop.locator("#switch-build").isVisible());
  await nav("build");
  assert.equal(await desktop.locator("#configure, #buildfiles").count(), 0);
  const [original] = await Promise.all([
    desktop.waitForEvent("download"),
    click("a[href='/api/model/hm-original']"),
  ]);
  assert.equal(original.suggestedFilename(), "hm-v1-model.zip");
  await nav("mechanics");
  await click("#side-left");
  assert.equal(await desktop.locator(".drive-row:visible").count(), 1);
  await desktop.selectOption("#metric", "feet");
  await click("#animate");
  await desktop.waitForSelector("#traces polyline");
  await click("#animate");
  await nav("simulate");
  assert.equal(await desktop.inputValue("#speed"), "100");
  await desktop.selectOption("#gait", "1");
  await nav("environment");
  await click("#ramp");
  const rampX = await desktop.inputValue("#env-x");
  const canvas = await desktop.locator("#viewport canvas").boundingBox();
  const x = canvas.x + canvas.width * 0.59,
    y = canvas.y + canvas.height * 0.5;
  await desktop.mouse.move(x, y);
  await desktop.mouse.down();
  await desktop.mouse.move(x + 100, y - 40, { steps: 4 });
  await desktop.mouse.up();
  assert.notEqual(await desktop.inputValue("#env-x"), rampX);
  await click("#undo");
  assert.equal(await desktop.inputValue("#env-x"), rampX);
  await nav("simulate");
  assert.equal(await desktop.inputValue("#gait"), "1");
  await desktop.hover("#move-n");
  await desktop.mouse.down();
  await desktop.waitForFunction(
    () =>
      document.getElementById("run").textContent === "Pause" &&
      !document.getElementById("replay").disabled,
  );
  await desktop.mouse.up();
  await desktop.waitForSelector("#support-strip svg");
  assert.equal(await desktop.getAttribute("#move-n", "aria-pressed"), "false");
  await click("#run");
  await click("#replay");
  await desktop.waitForSelector("#timeline");
  await click("#exitReplay");
  console.log(
    "HM · foot trajectories, obstacle drag/undo, gait persistence, mouse drive and replay passed",
  );

  await nav("train");
  await desktop.fill("#epochs", "1");
  await click("#train");
  await desktop.waitForFunction(
    () => document.getElementById("run-label").textContent.includes("Complete"),
    undefined,
    { timeout: 90000 },
  );
  const originalRuns = await (await fetch(url + "/api/library/hm-original")).json();
  assert.equal(originalRuns.runs[0].revision, "hm-v1");
  await nav("build");
  await click("#switch-build");
  await checkVersion(desktop, "build", "HM-V3");
  assert.equal(await desktop.inputValue("#workspaces"), "build");
  await nav("simulate");
  assert.equal(await desktop.inputValue("#gait"), "0");
  await nav("train");
  assert.equal(await desktop.locator("#runview").isVisible(), false);
  console.log("Original CAD · model, hardware restrictions, training and revision isolation passed");
  await desktop.waitForSelector("#validation table");
  assert.match(await desktop.innerText("#validation"), /Trail gait/);
  console.log((await desktop.innerText("#validation")).replaceAll("\n", " "));
  await desktop.fill("#epochs", "1");
  await click("#train");
  await desktop.waitForFunction(
    () => document.getElementById("run-label").textContent.includes("Complete"),
    undefined,
    { timeout: 90000 },
  );
  await click("#replay-run");
  await desktop.waitForSelector("#timeline");
  console.log("Local training and replay passed");

  await nav("build");
  assert(await desktop.locator("a[href$='releases/tag/brain-v0.1.1']").isVisible());
  const [bundle] = await Promise.all([
    desktop.waitForEvent("download"),
    click("a[href='/api/model/hm']"),
  ]);
  assert.equal(bundle.suggestedFilename(), "hm-v3-model.zip");
  const bundlePath = join(data, "hm.zip");
  await bundle.saveAs(bundlePath);
  execFileSync(python, [
    "-c",
    `
import json,sys,zipfile
with zipfile.ZipFile(sys.argv[1]) as z:
    p=json.loads(z.read("profile.json"))
    assert {"robot.urdf","scene.xml","controllers.json",*(b["mesh"] for b in p["bodies"])}<=set(z.namelist())
`,
    bundlePath,
  ]);
  await click("#configure");
  await desktop.fill("#ssid", "CardTest");
  await desktop.fill("#passphrase", "TestNetwork123");
  await click("#generate");
  const [download] = await Promise.all([desktop.waitForEvent("download"), click("#download")]);
  assert.equal(download.suggestedFilename(), "robot.json");
  const path = join(data, "robot.json");
  await download.saveAs(path);
  execFileSync(
    python,
    [
      "-c",
      `
import hashlib,json,sys
from brain.provision import validate
with open(sys.argv[1]) as f: config=validate(json.load(f))
assert config["wifi_psk"]==hashlib.pbkdf2_hmac("sha1",b"TestNetwork123",b"CardTest",4096,32).hex()
`,
      path,
    ],
    { cwd: root },
  );
  await click("#done");
  console.log("Browser provisioning passed device-side validation");

  // Intercept the board transport before pairing so this test cannot move a physical robot.
  const actions = [];
  await desktop.routeWebSocket(/\/control\?robot=hm/, (ws) => {
    const state = {
      type: "state",
      robot: "hm",
      mine: false,
      armed: false,
      calibrated: true,
      virtual: false,
      positions: [0, 0],
      target: [0, 0],
      volts: [7.5, 7.6],
      temperatures: [25, 26],
      gaits: [],
      rate_limit: 1.57,
      sensors: {},
      age_ms: 15,
    };
    let connected = false;
    const emit = () => {
      if (connected) ws.send(JSON.stringify(state));
    };
    const tick = setInterval(emit, 100).unref();
    ws.onClose(() => clearInterval(tick));
    ws.onMessage((msg) => {
      const data = JSON.parse(msg);
      actions.push(data);
      if (data.action === "connect") {
        state.virtual = data.host === "127.0.0.1:8871";
        connected = true;
      }
      if (data.action === "invite")
        ws.send(JSON.stringify({ type: "invitation", code: "aabbccddeeff" }));
      if (data.action === "arm") state.mine = state.armed = true;
      if (data.action === "stop" || data.action === "disarm") state.mine = state.armed = false;
      if (data.action === "save_gait") state.gaits.push(data.gait.name);
      emit();
    });
  });
  await nav("control");
  await desktop.fill("#host", "test-board.local");
  assert.equal(await desktop.inputValue("#speed"), "25");
  assert.equal(
    await desktop.getAttribute("#pair a.board-url", "href"),
    "http://test-board.local:8080/",
  );
  await click("#connect");
  await click("#invite");
  await desktop.waitForFunction(() =>
    document.getElementById("invitation").textContent.includes("aabbccddeeff"),
  );
  await click("#store");
  await click("#submit-name");
  await desktop.waitForFunction(() =>
    document.getElementById("transfer").textContent.includes("Stored"),
  );
  await click("#arm");
  await desktop.waitForSelector("#move-n:enabled");
  await desktop.keyboard.down("w");
  await wait(330);
  await desktop.keyboard.up("w");
  await click("#stop");
  await desktop.waitForSelector("#move-n:disabled");
  assert(actions.some((a) => a.action === "arm" && a.gait.robot === "hm"));
  assert(actions.filter((a) => a.action === "drive" && a.command.forward > 0).length >= 2);
  assert(actions.some((a) => a.action === "stop"));
  await desktop.waitForSelector("#stop:disabled");
  const n = actions.length;
  await desktop.evaluate(() => {
    document.getElementById("arm").click();
    window.dispatchEvent(new Event("blur"));
  });
  await wait(350);
  const afterBlur = actions.slice(n).map((a) => a.action);
  assert(afterBlur.includes("arm") && afterBlur.includes("disarm") && !afterBlur.includes("drive"));
  await click("#disconnect");
  await desktop.fill("#host", "http://127.0.0.1:8871/");
  assert.equal(await desktop.getAttribute("#pair a.board-url", "href"), "http://127.0.0.1:8871/");
  await click("#connect");
  await desktop.waitForFunction(() =>
    document.getElementById("scene-status").textContent.includes("Virtual · Disarmed"),
  );
  assert.match(await desktop.innerText("#feedback-title"), /Simulated feedback/i);
  await desktop.waitForFunction(() =>
    document.getElementById("readings").textContent.includes("Virtual angles"),
  );
  await click("#disconnect");
  console.log("Synthetic board · pairing, gait transfer, arm, drive heartbeats and stop passed");

  const restored = join(data, "transfer.json");
  await setup.saveAs(restored);
  await desktop.setInputFiles("#import", restored);
  await checkVersion(desktop, "original", "HM-V1");
  await desktop.waitForSelector("#move-n:enabled");
  assert.equal(await desktop.inputValue("#gait"), "0");
  await load(mobile, "fb");
  await checkVersion(mobile, "original", "FB-V12");
  await mobile.tap("#utilities");
  assert(await mobile.locator("#open-setup").isVisible());
  await mobile.tap("#tool-help");
  await mobile.tap("#done");
  assert(await mobile.locator("#edition").isVisible());
  assert(await mobile.evaluate(() => document.querySelector(".mainmenu").scrollWidth <= innerWidth));
  await mobile.tap("button[data-page=simulate]:visible");
  const f = await mobile.locator("#move-n").boundingBox();
  assert(f.y + f.height < 844);
  const session = await mobile.context().newCDPSession(mobile);
  await session.send("Input.dispatchTouchEvent", {
    type: "touchStart",
    touchPoints: [{ x: f.x + f.width / 2, y: f.y + f.height / 2 }],
  });
  await mobile.waitForFunction(
    () =>
      document.getElementById("run").textContent === "Pause" &&
      !document.getElementById("replay").disabled,
  );
  await session.send("Input.dispatchTouchEvent", { type: "touchEnd", touchPoints: [] });
  assert.equal(await mobile.getAttribute("#move-n", "aria-pressed"), "false");
  await mobile.selectOption("#workspaces", "mechanics");
  await mobile.tap("#side-right");
  assert.equal(await mobile.locator(".drive-row:visible").count(), 3);
  assert(await mobile.locator("#drive-row-3").isVisible());
  assert.equal(await mobile.locator("#drive-row-0").isVisible(), false);
  await mobile.selectOption("#edition", "build");
  await checkVersion(mobile, "build", "FB-V13");
  assert.equal(await mobile.inputValue("#workspaces"), "mechanics");
  await mobile.tap("#side-left");
  assert(await mobile.locator("#drive-row-0").isVisible());
  assert.match(await mobile.innerText("#drive-row-0"), /Left/i);
  assert.match(await mobile.innerText("#drives"), /8\.5°/);
  assert(await mobile.evaluate(() => document.body.scrollWidth <= innerWidth));
  console.log("FB · touch input, mobile workspace switch and drive limits passed");
  await mobile.selectOption("#workspaces", "train");
  await mobile.waitForSelector("#validation table");
  console.log((await mobile.innerText("#validation")).replaceAll("\n", " "));
  await designJourney(desktop, mobile);
  assert.deepEqual(issues, []);
} finally {
  await browser?.close();
  if (server.exitCode === null) server.kill();
  await closed;
  await rm(data, { recursive: true, force: true });
}
