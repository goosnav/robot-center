import {
  $,
  button,
  download,
  caps,
  html,
  icon,
  input,
  show,
  set,
  storage,
  type Page,
  type Robot,
} from "./model";
import type { App } from "./main";

let focus: HTMLElement | null = null;
export function closeDialog() {
  ($("dialog") as HTMLDialogElement).close();
}
export function dialog(title: string, content: string) {
  const el = $("dialog") as HTMLDialogElement;
  if (!el.open) {
    focus = document.activeElement as HTMLElement;
    el.showModal();
  }
  set("dialogLabel", title);
  $("sheet").innerHTML = content;
  ($("sheet").querySelector("input,select,button") as HTMLElement | null)?.focus();
  el.onclose = () => {
    if (!el.open) $("sheet").replaceChildren();
    if (focus?.isConnected) focus.focus();
  };
  $("close").onclick = closeDialog;
  el.onclick = (e) => {
    if (e.target === el) closeDialog();
  };
}
export function nameDialog(title: string, name: string, save: (name: string) => Promise<void>) {
  dialog(
    title,
    `<form id="naming"><label>Name <input required id="name" maxlength="60" value="${html(name)}"></label><p class="warning" id="response"></p><div class="actions end"><button id="submit-name" class="primary">Save</button></div></form>`,
  );
  input("name").select();
  $("naming").onsubmit = async (e) => {
    e.preventDefault();
    const value = input("name").value.trim();
    if (!value) return;
    button("submit-name").disabled = true;
    try {
      await save(value);
      closeDialog();
    } catch (error) {
      set("response", String(error));
    } finally {
      if ($("submit-name")) button("submit-name").disabled = false;
    }
  };
}
function appearance() {
  const fw = (
    window as unknown as {
      FieldworkAppearance: Record<string, string | boolean | ((v: string | boolean) => void)>;
    }
  ).FieldworkAppearance;
  const fields = [
    ["Workspace", "workspace", "web=Web app", "computer=Computer application"],
    ["Device", "device", "auto=Automatic", "desktop", "mobile"],
    ["Background", "palette", "gray", "white", "vellum=Vellum yellow"],
    ["Texture", "texture", "plain", "dots", "crosses=Dithered Xs"],
    ["Top accent", "tone", "phthalo", "spruce", "pine", "ink=Ink blue", "oxblood"],
    ["Title strip", "strip", "auto=Automatic", "on", "off"],
    ["Popup header", "popup", "gray", "accent"],
    ["Cursor", "cursor", "red-arrow=Red triangle", "fieldwork=Register", "system"],
    ["Command pointer", "pointerMark", "x=X", "half-x=Half X", "ring"],
  ];
  dialog(
    "Appearance",
    `<div class="actions edition-tabs" aria-label="Edition"><button data-edition-choice="standard">Fieldwork</button><button data-edition-choice="heraldic">Heraldry</button></div>
 ${fields
   .map(
     ([label, key, ...opts]) =>
       `<label class="row">${label}<select id="a-${key}">${opts
         .map((v) => {
           const [value, text] = v.split("=");
           return `<option value="${value}">${text || caps(value)}</option>`;
         })
         .join("")}</select></label>`,
   )
   .join("")}
 <label class="actions"><input type="checkbox" id="a-wallpaper">Desktop wallpaper</label><div class="actions end"><button class="primary" id="finish">Done</button></div>`,
  );
  const sync = () => {
    for (const [, key] of fields)
      input("a-" + key).value = String(fw[key === "strip" ? "stripPreference" : key]);
    input("a-wallpaper").checked = !!fw.wallpaper;
    input("a-wallpaper").disabled = fw.workspace !== "computer";
    input("a-pointerMark").disabled = fw.cursor !== "red-arrow";
  };
  for (const key of [...fields.map(([, k]) => k), "wallpaper"]) {
    const el = input("a-" + key);
    el.onchange = () => {
      (fw["set" + caps(key)] as (v: string | boolean) => void)(
        el.type === "checkbox" ? el.checked : el.value,
      );
      sync();
    };
  }
  (fw.apply as () => void)();
  sync();
  $("finish").onclick = closeDialog;
}
function help() {
  dialog(
    "Robot Center · Guide",
    `<p>Choose HM or FB and select a model version. Original CAD shows the earlier design. Print revision shows the updated assembly.</p>
 <h3>Model</h3><p>Drag to orbit. Right-drag or use two fingers to pan. Scroll or pinch to zoom. Press F to fit. The arrow tracks forward, along +X at zero heading. A dot faces you and a cross points away. Choose a leg in Mechanics and move a drive to see which links follow. Orange axes are driven. Blue axes are passive.</p>
 <h3>Drive</h3><p>In Simulate or Control, hold W/S to move and A/D to steer, or use the arrow keys. Release to stop. Space stops the robot and pauses simulation. Physical motion requires pairing, calibration and arming. To exercise the controls without hardware, paste the address from a running virtual board.</p>
 <h3>Experiments</h3><p>Arrange blocks and ramps in Environment. Train on the active world, inspect the scores and replay a run before choosing its gait. Use Tools to export your setup or a single gait. Press ⌘O or Ctrl+O to open a setup and ⌘S or Ctrl+S to save it.</p>
 <h3>Design</h3><p>Enter requirements for a new robot. Adjust its geometry in Design, run a local search in Explore and compare the results. Drag a dimension handle to change a length. Save snapshots with ⌘S or Ctrl+S. Export the concept and its engineering estimates for further testing.</p>
 <h3>Hardware</h3><p>Choose Print revision, then Build for the print kit, boot image and setup sequence. Simulated results are predictions. Measure the assembled robot before operating under load.</p>
 <div class="actions end"><a href="https://github.com/goosnav/robot-center" rel="noreferrer" target="_blank">Documentation ↗</a><button id="done">Done</button></div>`,
  );
  $("done").onclick = closeDialog;
}
function transferTools(app: App) {
  dialog(
    "Tools",
    `<h3>Setup</h3>
 <p>Move the selected gait and its environment between computers.</p>
 <div class="actions"><button id="open-setup">${icon("folder-open")} Open setup…</button><button id="export-setup">${icon("save")} Export setup</button></div>
 <h3>Walking pattern</h3>
 <p>Save a separate gait file for the current robot and revision.</p>
 <div class="actions"><button id="export-gait">${icon("download")} Export gait…</button></div>
 <div id="other-tools" class="actions">
 <button id="tool-appearance">${icon("palette")} Appearance…</button>
 <button id="tool-help">${icon("help")} Help</button>
 </div>`,
  );
  $("open-setup").onclick = () => {
    closeDialog();
    $("import").click();
  };
  $("export-setup").onclick = () => {
    app.export();
    closeDialog();
  };
  $("export-gait").onclick = () => {
    const gait = structuredClone(app.gait);
    const revision = app.profile.revision;
    const builtIn = app.profile.gaits.some((item) => item.name === gait.name);
    nameDialog("Export gait", builtIn ? gait.name + " copy" : gait.name, async (name) => {
      download({ ...gait, name }, revision + "-gait.json");
    });
  };
  $("tool-appearance").onclick = appearance;
  $("tool-help").onclick = help;
}
export function initShell(app: App) {
  const narrow = matchMedia("(max-width: 374px)");
  const labelEditions = () => {
    const edition = $("edition") as HTMLSelectElement;
    edition.options[0].text = narrow.matches ? "Original" : "Original CAD";
    edition.options[1].text = narrow.matches ? "Build" : "Print revision";
  };
  labelEditions();
  narrow.addEventListener("change", labelEditions);
  $("utilities").onclick = () => {
    if (app.page === "design") {
      app.designer.tools(appearance, help);
      return;
    }
    if (!app.loading) transferTools(app);
  };
  $("appearance").onclick = appearance;
  $("help").onclick = help;
  $("brand").onclick = $("return").onclick = () => app.go("home");
  $("dismiss").onclick = () => show("message", false);
  document
    .querySelectorAll<HTMLButtonElement>("[data-robot]")
    .forEach((b) => (b.onclick = () => app.open(b.dataset.robot as Robot)));
  input("camera").onchange = () => {
    app.view.rotate(false);
    app.view.fit(input("camera").value);
  };
  $("center").onclick = () => app.view.fit();
  $("spin").onclick = () => app.view.rotate(!app.view.spin);
  const pref = (name: string, initial: boolean, update: (v: boolean) => void) => {
    const toggle = (on: boolean) => {
      update(on);
      $(name).setAttribute("aria-pressed", String(on));
      app.view.display();
    };
    toggle(storage(name) == null ? initial : storage(name) === "true");
    $(name).onclick = () => {
      const on = $(name).getAttribute("aria-pressed") !== "true";
      storage(name, String(on));
      toggle(on);
    };
  };
  pref("grid", true, (on) => (app.view.floor.visible = on));
  pref("wire", false, (on) => (app.view.wire = on));
  pref("follow", true, (on) => (app.view.follow = on));
  $("capture").onclick = () => app.view.snapshot();
  screen.orientation?.addEventListener?.("change", () => app.drive.stop());
  window.addEventListener("keydown", (e) => {
    if (e.altKey || document.querySelector("dialog[open]")) return;
    if (e.ctrlKey || e.metaKey) {
      const key = e.key.toLowerCase();
      if (app.loading || e.shiftKey || !["s", "o"].includes(key)) return;
      e.preventDefault();
      if (e.repeat) return;
      if (app.page === "design") key === "s" ? app.designer.save() : app.designer.open();
      else if (key === "s") app.export();
      else $("import").click();
      return;
    }
    if ((e.target as Element)?.matches("input,select,textarea")) return;
    if (e.key.toLowerCase() === "f") app.view.fit();
    if (e.key === " " && ["control", "simulate"].includes(app.page)) {
      e.preventDefault();
      app.drive.stop(true);
      if (app.page === "simulate") app.action("pause");
    }
  });
}
const descriptions: Record<Page, string> = {
  home: "",
  control: "Connect a robot or virtual board",
  simulate: "Drive the simulated robot",
  mechanics: "Study leg motion and joint limits",
  train: "Optimize and compare gaits",
  environment: "Arrange obstacles and surfaces",
  build: "Assembly, files and setup",
  design: "Generate and test new robots",
};
export function navButton(page: Page, home = false) {
  return `<button data-page="${page}">${icon(page, home ? 32 : 16)}<span>${caps(page)}${home ? `<small>${html(descriptions[page])}</small>` : ""}</span></button>`;
}
export function bindNav(app: App) {
  document.querySelectorAll<HTMLButtonElement>("button[data-page]").forEach((b) => {
    b.onclick = () => app.go(b.dataset.page as Page);
    b.setAttribute("aria-current", app.page === b.dataset.page ? "page" : "false");
  });
}
