import { $, input, set, show, storage } from "./model";
import { Viewport } from "./viewport";
import { empty, validWorld } from "./environment";
import { appearance, bindView, dialog } from "./shell";
import { Designer } from "./design";
import "./design-shell.css";

function lastWorld() {
  try {
    const world = JSON.parse(storage("design-world") ?? "null");
    if (world && validWorld(world)) return world;
  } catch {
    /* Ignore invalid local drafts. */
  }
  return empty();
}

function start() {
  $("design-appearance").onclick = appearance;
  const view = new Viewport();
  view.page = "design";
  view.camera.position.set(0.8, -1.3, 0.65);
  view.onCamera = () => (input("camera").value = "orbit");
  bindView({ view });
  const app = new Designer({
    view,
    world: lastWorld(),
    status: (msg) => set("status", msg),
    error: (e) => {
      $("message").querySelector("span")!.textContent = e instanceof Error ? e.message : String(e);
      show("message", true);
    },
  });
  $("dismiss").onclick = () => show("message", false);
  $("design-help").onclick = () =>
    dialog(
      "Robot Designer",
      `
  <h3>Start with a mechanism</h3>
  <p>Choose a type or enter a short description such as “serial 5 motor arm”, “parallel 6 motor arm” or “6 legged spider with 3 motors per leg”. Auto fits available motors. Exact counts constrain the entire robot. Undo restores your previous settings. Open and Save manage named local concepts. Draft edits stay in this browser.</p>
  <h3>Test the motion</h3>
  <p>Choose a walk or run, then select Simulate. The Gait view compares planned stance with measured ground contact. Select a moment on the contact chart to inspect the pose. Analysis solves a single limb without ground loads.</p>
  <h3>Refine the design</h3>
  <p>Drag handles in Geometry. Evolve varies unlocked settings across repeated trials. Choose Auto for the arm type or leg mechanism to compare compatible alternatives. Compare replays two designs under the same conditions. Use a finalist to edit it or download its BOM. Export includes the physics model and estimates.</p>
  <p>Drag to orbit, right-drag to pan, scroll to zoom. Press F to fit. Use ⌘/Ctrl + S or O to save or open.</p>`,
    );
  window.addEventListener("keydown", (e) => {
    if (e.altKey || e.repeat || document.querySelector("dialog[open]")) return;
    const key = e.key.toLowerCase();
    if ((e.ctrlKey || e.metaKey) && !e.shiftKey && ["s", "o"].includes(key)) {
      e.preventDefault();
      if (key === "s") app.save();
      else void app.open();
    } else if (!(e.target as Element)?.matches("input,select,textarea") && key === "f") view.fit();
  });
  void app.start();
  // Advance the chart, foot labels and model together in the viewport frame.
  view.beforeRender = (time) => app.tick(time);
}
try {
  start();
} catch (e) {
  set("loader", "Unable to start the 3D view. Check WebGL 2 support.");
  show("loader", true);
  set("status", String(e));
}
