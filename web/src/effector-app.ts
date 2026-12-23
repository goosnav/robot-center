import { $, button, html, input, set, show, storage, request, num, icon } from "./model";
import { appearance, dialog, closeDialog, nameDialog } from "./shell";
import { csvDownload } from "./design-bom";
import {
  fields,
  readings,
  unit,
  measure,
  family,
  title,
  type Tool,
  type Kind,
  type Field,
  type Library,
  type Preview,
  type Test,
  type Option,
  type Tab,
} from "./effector-model";
import { draft, mount } from "./effector-mount";
import { Bench } from "./effector-scene";
import "./design.css";
import "./design-shell.css";
import "./effector.css";

const api = "/api/effectors";
function fail(err: unknown) {
  const msg = err instanceof Error ? err.message : String(err);
  $("message").querySelector("span")!.textContent = msg;
  show("message", true);
  set("status", msg);
}
function sketch(k: Kind) {
  const drawings = {
    parallel:
      '<path d="M15 3h14v8H15zM3 11h38v6H3zM5 17h6v19H5zm28 0h6v19h-6z"/><path fill="#e89c50" d="M11 26h3v10h-3zm19 0h3v10h-3z"/><path fill="#38928b" d="M14 23h16v16H14z"/>',
    radial:
      '<circle cx="22" cy="22" r="8" fill="#38928b"/>' +
      [0, 120, 240]
        .map(
          (a) =>
            `<g transform="rotate(${a} 22 22)"><path d="M18 2h8v11h-8z"/><path fill="#e89c50" d="M16 10h12v4H16z"/></g>`,
        )
        .join(""),
    vacuum:
      '<path d="M10 3h24v5H10zM16 8h12v11H16zm12 2h9v5h-9z"/><path fill="#e89c50" d="M16 19h12l6 4-6 3 9 3-7 3 11 5H3l11-5-7-3 9-3-6-3z"/><path d="M3 38h38"/>',
  };
  return `<svg viewBox="0 0 44 43" width="40" aria-hidden="true" stroke="#243f42" stroke-width="1.4" stroke-linejoin="round" fill="#d1dcdf">${drawings[k]}</svg>`;
}
function describe(e: Tool) {
  return `${family[e.kind]} · ${measure(e, e.width)} ${e.object === "box" ? "block" : "cylinder"} · ${num(e.mass * 1000, 1)} g`;
}
function saved(lib: Library) {
  return lib.saved
    .map(
      ({ spec: e, id }, i) =>
        `<button data-saved="${i}" title="${html(e.name)} · ${id}"><span>${html(e.name)}<small>${describe(e)} · ${id.slice(0, 5)}</small></span></button>`,
    )
    .join("");
}
function sizing(
  result: { tried: number; feasible: number; options: Option[] },
  choose: (e: Tool) => void,
) {
  const { options, tried, feasible } = result;
  dialog(
    "Size to part",
    `<p>${feasible} of ${tried} geometries meet estimated limits. The search keeps material, workpiece, mount and drive or vacuum supply fixed.</p>
  ${!options.length ? '<p class="warning">No fit. Check the workpiece shape, flange pattern and available force in Analysis.</p>' : ""}
  <div class="e-choices">${options
    .map(({ spec: e, report: r, label, runs, passed }, i) => {
      const dim = (x: number) => measure(e, x);
      return `<button data-option="${i}"><strong>${label}${runs ? ` · ${passed}/${runs.length} transfers` : ""}</strong><small>${e.kind === "vacuum" ? `Ø ${dim(e.cup)} · ${dim(r.land)} sealing land` : `${dim(e.opening)} opening · ${dim(e.stroke)} travel<br>${dim(e.finger)} fingers · ${dim(e.thickness)} thick · ${dim(e.pinion)} pinion`}</small>
    <span>${num(r.kg * 1000)} g · ${num(r.ratio, 2)}× hold · $${num(r.cost, 2)}${runs?.[0].jawWork != null ? ` · ${num(runs[0].jawWork * 1000, 2)} mJ` : ""}</span>
    ${
      runs
        ?.filter((x) => !x.success)
        .map((x) => `<small class="warning">${html(x.label)} · ${html(x.reason)}</small>`)
        .join("") ?? ""
    }</button>`;
    })
    .join(
      "",
    )}</div><p>${options[0]?.runs ? `MuJoCo checks · ${options[0].runs.map((x) => x.label).join(", ")}. Ranked by successful transfers, positive jaw work, mass and cost. Work shown for the nominal cycle.` : "Choose a geometry to apply it. Undo restores the previous dimensions."}</p>`,
  );
  $("sheet")
    .querySelectorAll<HTMLButtonElement>("[data-option]")
    .forEach(
      (b) =>
        (b.onclick = () => {
          closeDialog();
          choose(options[+b.dataset.option!].spec);
        }),
    );
}

async function start() {
  const bench = new Bench();
  const lib = await request<Library>(api);
  const undo: Tool[] = [];
  let e: Tool = lib.presets.parallel,
    valid: Preview | undefined,
    trial: Test | undefined;
  let tab: Tab = "Part",
    revision = 0,
    pending = Promise.resolve();
  const draftKey = "effector-draft";
  const remember = () => storage(draftKey, JSON.stringify(e)) !== null;
  const update = () => {
    const results = $("e-results");
    if (!valid) {
      results.replaceChildren();
      return;
    }
    results.innerHTML = readings(e, valid.report, tab, trial);
    if (trial && $("e-chart")) bench.bindChart(trial);

    if ($("e-csv"))
      $("e-csv").onclick = () => {
        const r = valid!.report;
        csvDownload(
          [
            ["Part", "Qty", "Total kg", "Total USD", "Notes"],
            ...r.bom.map((p) => [p.name, p.qty, p.kg, p.cost, p.note]),
            ["Total", "", r.kg, r.cost, "Excludes workpiece"],
          ],
          "tool-bom.csv",
        );
      };
  };
  const panel = () => {
    $("e-tabs")
      .querySelectorAll<HTMLButtonElement>("button")
      .forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.tab === tab)));
    $("panel").innerHTML =
      (["Part", "Tool"].includes(tab) ? fields(e, lib, tab) : "") + '<div id="e-results"></div>';
    update();
    $("panel").scrollTop = 0;
  };
  const catalog = () => {
    const choices = {
      parallel: "2 opposing slides",
      radial: "3 slides · round parts",
      vacuum: "Flat sealing face",
    };
    $("catalog").innerHTML =
      title("Tool type") +
      (Object.keys(family) as Kind[])
        .map(
          (k) =>
            `<button data-kind="${k}" aria-pressed="${e.kind === k}">${sketch(k)}<span>${family[k]}<small>${choices[k]}</small></span></button>`,
        )
        .join("") +
      title("Saved tools") +
      `<div class="e-saved">${saved(lib) || "<p>Save a tool to reuse it on another arm.</p>"}</div>` +
      title("Tool library") +
      `<button id="e-default">${icon("back")}Reset to preset</button><button id="e-import">${icon("folder-open")}Import JSON…</button>`;
    $("e-default").onclick = () => apply({ ...lib.presets[e.kind], units: e.units });
    $("e-import").onclick = open;
  };
  function draw(clear: boolean) {
    valid = undefined;
    trial = undefined;
    const id = ++revision;
    show("message", false);
    set("d-name", e.name);
    set("status", "Checking tool…");
    set("e-test", e.kind === "vacuum" ? "Estimate lift" : "Test grip");
    button("e-undo").disabled = !undo.length;
    input("e-units").value = e.units;
    if (clear) {
      catalog();
      panel();
    } else update();
    pending = request<Preview>(api + "/preview", e)
      .then((p) => {
        if (id !== revision) return;
        e = p.spec;
        valid = p;
        $("viewport").classList.remove("d-stale");
        $("e-motion").inert = false;
        bench.load(p);
        update();
        set(
          "status",
          remember()
            ? describe(e) +
                (p.report.violations.length ? " · Check design limits" : " · Draft saved in browser")
            : "Browser draft unavailable · Save to keep edits",
        );
      })
      .catch((err) => {
        if (id !== revision) return;
        $("viewport").classList.add("d-stale");
        $("e-motion").inert = true;
        set("d-readout", "Correct the inputs to preview this tool");
        fail(err);
      });
  }
  function apply(next: Tool, clear = true) {
    if (undo.length >= 64) undo.shift();
    undo.push(e);
    e = next;
    draw(clear);
  }
  async function load(raw: unknown) {
    if (!raw || typeof raw !== "object" || !("version" in raw) || !("kind" in raw))
      throw Error("Choose an effector.json design.");
    const p = await request<Preview>(api + "/preview", raw);
    tab = "Part";
    apply(p.spec);
  }
  function choose(index: number) {
    tab = "Part";
    apply(lib.saved[index].spec);
  }
  function open() {
    dialog(
      "Open tool",
      `<div class="e-choices">${saved(lib) || "<p>No tools saved yet.</p>"}</div><label class="section">Import effector.json<input type="file" id="e-file" accept=".json,application/json"></label><p id="e-error" class="warning" role="alert"></p>`,
    );
    $("sheet")
      .querySelectorAll<HTMLButtonElement>("[data-saved]")
      .forEach(
        (b) =>
          (b.onclick = () => {
            closeDialog();
            choose(+b.dataset.saved!);
          }),
      );
    input("e-file").onchange = async () => {
      const file = input("e-file").files?.[0];
      if (!file) return;
      try {
        if (file.size > 100000) throw Error("Choose an effector.json file smaller than 100 kB.");
        await load(JSON.parse(await file.text()));
        closeDialog();
      } catch (err) {
        set("e-error", String(err));
      }
    };
  }
  function save() {
    nameDialog("Save tool", e.name, async (name) => {
      const item = await request<Library["saved"][number]>(api + "/save", { ...e, name });
      lib.saved = [item, ...lib.saved.filter((x) => x.id !== item.id)];
      e = item.spec;
      if (valid) valid.spec = e;
      remember();
      catalog();
      set("d-name", e.name);
      set("status", "Saved to the tool library · " + e.name);
    });
  }
  $("catalog").onclick = (event) => {
    const b = (event.target as Element).closest("button");
    if (!b) return;
    if (b.dataset.saved !== undefined) choose(+b.dataset.saved);
    const k = b.dataset.kind as Kind;
    if (k && k !== e.kind) {
      tab = "Part";
      apply({ ...e, kind: k, name: lib.presets[k].name });
    }
  };
  $("e-tabs").onclick = (event) => {
    const k = (event.target as Element).closest("button")?.dataset.tab;
    if (k) {
      tab = k as Tab;
      panel();
    }
  };
  $("panel").onchange = (event) => {
    const el = event.target as HTMLInputElement,
      k = el.dataset.param as Field | "material" | "object";
    if (!k) return;
    if (k === "material" || k === "object") apply({ ...e, [k]: el.value }, k === "object");
    else {
      const [mult] = unit(e, k);
      const x = el.valueAsNumber * mult;
      const [a, b] = lib.limits[k];
      if (!Number.isFinite(x) || x < a - 0.000001 * mult || x > b + 0.000001 * mult) {
        el.value = String(+num(e[k] / mult, 6));
        fail(Error("Value unchanged. Enter " + el.title + " for " + el.ariaLabel + "."));
        return;
      }
      apply({ ...e, [k]: Math.min(b, Math.max(a, x)) }, false);
    }
  };
  $("e-units").onchange = () => apply({ ...e, units: input("e-units").value === "in" ? "in" : "mm" });
  $("e-undo").onclick = () => {
    if (undo.length) {
      e = undo.pop()!;
      draw(true);
    }
  };
  $("e-open").onclick = open;
  $("e-appearance").onclick = appearance;
  $("dismiss").onclick = () => show("message", false);
  function action(id: string, run: (p: Preview) => Promise<void> | void) {
    const b = button(id);
    b.onclick = async () => {
      const ver = revision;
      try {
        b.disabled = true;
        await pending;
        if (ver !== revision) return;
        if (!valid) throw Error("Correct the current tool dimensions or use Undo.");
        show("message", false);
        await run(valid);
      } catch (err) {
        if (ver === revision) fail(err);
      } finally {
        b.disabled = false;
      }
    };
  }
  action("e-save", save);
  action("e-size", async (p) => {
    set("e-size", "Sizing…");
    set("status", "Screening geometry and testing the shortlist…");
    try {
      const result = await request<{ tried: number; feasible: number; options: Option[] }>(
        api + "/size",
        p.spec,
      );
      if (valid === p)
        sizing(result, (next) => {
          tab = "Tool";
          apply(next);
        });
    } finally {
      $("e-size").innerHTML = icon("search", 15) + "Size to part";
      if (valid === p) set("status", describe(e));
    }
  });
  action("e-test", async (p) => {
    tab = "Analysis";
    panel();
    if (e.kind === "vacuum") {
      set("status", "Estimated axial hold only · No simulated vacuum adhesion");
      return;
    }
    set("status", "Testing transfer in MuJoCo…");
    const t = await request<Test>(api + "/test", p.spec);
    if (valid !== p) return;
    trial = t;
    bench.load(p, t);
    panel();
    set("status", t.reason);
  });
  action("e-mount", mount);
  action("e-export", async (p) => {
    set("status", "Building tool package…");
    const res = await fetch(api + "/export", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(p.spec),
    });
    if (!res.ok) throw Error("Tool export failed. Check geometry and retry.");
    const a = document.createElement("a");
    a.href = URL.createObjectURL(await res.blob());
    a.download = (p.spec.name.replace(/[^A-Za-z0-9_-]+/g, "-") || "tool") + ".zip";
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 10000);
    set("status", "Tool package ready · STEP, URDF, MJCF, dimensions, estimate and editable JSON");
  });
  window.addEventListener("keydown", (ev) => {
    if (
      !(ev.metaKey || ev.ctrlKey) ||
      ev.altKey ||
      ev.repeat ||
      document.querySelector("dialog[open]")
    )
      return;
    const k = ev.key.toLowerCase();
    if (k === "s" || k === "o") {
      ev.preventDefault();
      if (ev.target instanceof HTMLInputElement) ev.target.blur();
      (k === "s" ? $("e-save") : $("e-open")).click();
    }
    if (k === "z" && !(ev.target as Element).matches("input,textarea")) {
      ev.preventDefault();
      $("e-undo").click();
    }
  });
  const mounted = new URLSearchParams(location.search).has("mounted") && draft()?.effector;
  const prior = storage(draftKey);
  let error = "";
  if (prior)
    try {
      e = (await request<Preview>(api + "/preview", JSON.parse(prior))).spec;
    } catch {
      error = "Could not restore the browser draft. Open a saved tool to recover.";
    }
  if (mounted) {
    history.replaceState(null, "", "/effectors");
    undo.push(e);
    e = mounted;
  }
  draw(true);
  await pending;
  if (error) fail(error);
}
start().catch(fail);
