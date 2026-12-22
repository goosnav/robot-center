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
    ["Density", "size", "compact", "large"],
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
    `<p>Choose a robot with HM or FB. Each retains its own world, gait library and training runs.</p>
 <h3>Model</h3><p>Drag to orbit. Right-drag or use two fingers to pan. Scroll or pinch to zoom. Press F to fit. Choose a leg in Mechanics and move a drive to see which links follow. Orange axes are driven. Blue axes are passive.</p>
 <h3>Drive</h3><p>In Simulate or Control, hold W/S to move and A/D to steer, or use the arrow keys. Release to stop. Space stops the robot and pauses simulation. Physical motion requires pairing, calibration and arming.</p>
 <h3>Experiments</h3><p>Arrange blocks and ramps in Environment. Train on the active world, inspect the scores and replay a run before choosing its gait. File exports your current setup for use on another computer.</p>
 <h3>Hardware</h3><p>See Build for the print kit, boot image and setup sequence. Simulated results are predictions. Measure the assembled robot before operating under load.</p>
 <div class="actions end"><a href="https://github.com/goosnav/robot-center" rel="noreferrer" target="_blank">Documentation ↗</a><button id="done">Done</button></div>`,
  );
  $("done").onclick = closeDialog;
}
export function initShell(app: App) {
  const menus: Record<string, Record<string, () => void>> = {
    File: {
      "Open setup…": () => $("import").click(),
      "Export setup": () => app.export(),
      "Export gait…": () => {
        if (app.loading) return;
        const gait = structuredClone(app.gait);
        const revision = app.profile.revision;
        const builtIn = app.profile.gaits.some((item) => item.name === gait.name);
        nameDialog("Export gait", builtIn ? gait.name + " copy" : gait.name, async (name) => {
          download({ ...gait, name }, revision + "-gait.json");
        });
      },
      "Save snapshot": () => app.view.snapshot(),
      "Robot files": () => app.go("build"),
    },
    Edit: {
      "Edit gait": () => {
        app.go("mechanics");
        ($("tune") as HTMLDetailsElement).open = true;
        $("tune").scrollIntoView();
      },
      "Edit world": () => app.go("environment"),
      "Reset simulation": () => {
        app.go("simulate");
        app.action("reset");
      },
    },
    View: {
      "Center robot": () => app.view.fit(),
      "Toggle grid": () => $("grid").click(),
      "Toggle wireframe": () => $("wire").click(),
      "Appearance…": appearance,
    },
    Help: {
      "Controls and shortcuts": help,
      "Connection setup": () => app.go("control"),
      "Build instructions": () => app.go("build"),
    },
  };
  $("menulist").innerHTML =
    Object.entries(menus)
      .map(
        ([label, items]) =>
          `<details><summary>${label}</summary><div class="commands">${Object.keys(items)
            .map((k) => `<button>${k}</button>`)
            .join("")}</div></details>`,
      )
      .join("") + `<button id="mobileMenu">Menu</button>`;
  const groups = Array.from(document.querySelectorAll<HTMLDetailsElement>("#menulist details"));
  groups.forEach((group, i) => {
    const items = Object.values(Object.values(menus)[i]);
    const buttons = group.querySelectorAll("button");
    buttons.forEach(
      (b, j) =>
        (b.onclick = () => {
          group.open = false;
          group.querySelector("summary")!.focus();
          items[j]();
        }),
    );
    group.ontoggle = () => {
      if (group.open) for (const g of groups) if (g !== group) g.open = false;
    };
    group.onkeydown = (e) => {
      if (e.key === "Escape") {
        group.open = false;
        group.querySelector("summary")!.focus();
      }
      if (["ArrowUp", "ArrowDown"].includes(e.key)) {
        e.preventDefault();
        group.open = true;
        const step = e.key === "ArrowUp" ? -1 : 1;
        const j = Array.from(buttons).indexOf(document.activeElement as HTMLButtonElement);
        buttons[
          j === -1 && step === -1 ? buttons.length - 1 : (j + step + buttons.length) % buttons.length
        ].focus();
      }
    };
  });
  document.addEventListener("pointerdown", (e) => {
    for (const group of groups) if (!group.contains(e.target as Node)) group.open = false;
  });
  $("mobileMenu").onclick = () => {
    dialog(
      "Menu",
      Object.entries(menus)
        .map(
          ([label, items]) =>
            `<h3>${label}</h3><div class="actions">${Object.keys(items)
              .map((k) => `<button>${k}</button>`)
              .join("")}</div>`,
        )
        .join(""),
    );
    const actions = Object.values(menus).flatMap((m) => Object.values(m));
    $("sheet")
      .querySelectorAll("button")
      .forEach(
        (b, i) =>
          (b.onclick = () => {
            closeDialog();
            actions[i]();
          }),
      );
  };
  $("appearance").onclick = appearance;
  const sync = () => {
    input("density").value = document.documentElement.dataset.size ?? "compact";
  };
  sync();
  window.addEventListener("fieldworkappearance", sync);
  input("density").onchange = () => {
    (
      window as unknown as { FieldworkAppearance: { setSize(v: string): void } }
    ).FieldworkAppearance.setSize(input("density").value);
  };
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
    if (
      document.querySelector("dialog[open]") ||
      e.ctrlKey ||
      e.altKey ||
      e.metaKey ||
      (e.target as Element)?.matches("input,select,textarea")
    )
      return;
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
  control: "Connect a physical robot",
  simulate: "Drive the simulated robot",
  mechanics: "Study leg motion and joint limits",
  train: "Optimize and compare gaits",
  environment: "Arrange obstacles and surfaces",
  build: "Assembly, files and setup",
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
