import { $, button, html, input, num, request, set, storage } from "./model";
import { dialog } from "./shell";
import type { Design, Library, Spec } from "./design-model";
import { makePresets } from "./design-panels";
import { attach, measure, drives, type Preview } from "./effector-model";

export function draft(): Spec | null {
  try {
    return JSON.parse(storage("design-draft") ?? "null");
  } catch {
    return null;
  }
}

export async function mount({ spec: e, report: r }: Preview) {
  const robot = draft();
  const lib = await request<Library>("/api/designs");
  const presets = makePresets(lib.starts);
  const compatible =
    robot &&
    robot.arms &&
    (robot.armMotors !== 3 || robot.armType === "morph") &&
    robot.armType !== "scara" &&
    !["pick", "carry"].includes(robot.task);
  dialog(
    "Mount in Robot Designer",
    `<p><strong>${html(e.name)}</strong> · ${num(r.kg * 1000, 1)} g · ${measure(e, r.tcp)} tool offset</p>
  <p>Matching Ø ${measure(e, e.flange)} wrist plate · ${num(r.wristMoment, 3)} N·m static horizontal load with the part. Check the bolt pattern and thread engagement.</p>
  <label class="row">Robot<select id="e-target">
  ${compatible ? `<option value="current">${html(robot.name)} · current</option>` : ""}
  <option value="serial">New 5-axis serial arm</option>
  <option value="parallel">New 6-axis parallel arm</option></select></label>
  ${robot && !compatible ? "<p>This draft needs a generated, 4–6 axis serial or 6-axis parallel positioning arm to accept a tool.</p>" : ""}
  <div id="e-budget" aria-live="polite"></div>
  <label class="actions" id="e-load-row"><input type="checkbox" id="e-load" checked>Use ${num(e.mass * 1000, 1)} g per arm for the reach test</label>
  <p>The robot positions the tool ${drives(e) ? "with open jaws" : "with vacuum off"}. Test the grasp separately here.</p>
  <p class="warning" id="e-problem" role="alert"></p>
  <div class="actions end"><button class="primary" id="e-attach">Mount and open Designer</button></div>`,
  );
  let proposed: Spec | undefined;
  let revision = 0;
  const preview = async () => {
    const id = ++revision;
    const choice = input("e-target").value;
    const current = choice === "current";
    const name = choice === "parallel" ? "Parallel arm" : "Serial arm";
    const base = current ? robot! : { ...lib.defaults, ...presets[name], name, units: e.units };
    button("e-attach").disabled = true;
    $("e-load-row").hidden = base.task !== "reach";
    set("e-budget", "Checking wrist and motor allocation…");
    set("e-problem", "");
    try {
      const original = await request<Design>("/api/designs/preview", base);
      const parallel = original.spec.armType === "parallel";
      const next = attach(base, e, parallel);
      if (id !== revision || !$("e-target")) return;
      if (base.task === "reach" && input("e-load").checked) next.payload = e.mass * base.arms;
      const result = await request<Design>("/api/designs/preview", next);
      if (id !== revision || !$("e-budget")) return;
      proposed = next;
      const change = next.distance - base.distance;
      $("e-budget").innerHTML =
        `<p>${base.arms} × ${result.spec.armMotors} positioning axes · ${base.arms * drives(e)} tool drives · ${result.report.motors} motors total</p>
      ${change ? `<p>Tool distance shifts by ${measure(e, change)} to preserve the parallel platform position.</p>` : ""}
      ${current && base.effector ? `<p>Replaces ${html(base.effector.name)} on all arms.</p>` : ""}
      ${!current && robot ? "<p>The current robot will be saved in Designer before opening this arm.</p>" : ""}
      <p>${num(result.report.mass, 3)} kg assembled · $${num(result.report.cost, 2)} estimated</p>`;
      set("e-problem", result.report.violations.join(" "));
      button("e-attach").disabled = false;
    } catch (err) {
      if (id === revision && $("e-budget")) {
        set("e-budget", "Choose a compatible arm or adjust the motor budget in Designer.");
        set("e-problem", String(err));
      }
    }
  };
  $("e-target").onchange = $("e-load").onchange = preview;
  $("e-attach").onclick = async () => {
    if (!proposed) return;
    button("e-attach").disabled = true;
    try {
      if (JSON.stringify(draft()) !== JSON.stringify(robot))
        throw Error("Robot draft changed. Reopen Mount to review the updated robot.");
      if (input("e-target").value !== "current" && robot) await request("/api/designs/save", robot);
      if (!$("e-target")) return;
      sessionStorage.setItem("rc.mount", JSON.stringify(proposed));
      location.assign("/designer?mount");
    } catch (err) {
      set("e-problem", String(err));
      if ($("e-attach")) button("e-attach").disabled = false;
    }
  };
  await preview();
}
