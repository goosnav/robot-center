import {
  $,
  input,
  button,
  html,
  options,
  show,
  clamp,
  num,
  caps,
  deg,
  request,
  type World,
  type Obstacle,
} from "./model";
import type { App } from "./main";
import { nameDialog } from "./shell";

const limits = {
  x: [-10, 10],
  y: [-10, 10],
  w: [0.01, 4],
  d: [0.01, 4],
  h: [0.001, 2],
  yaw: [-100, 100],
};
const fieldLabels = {
  x: "X · m",
  y: "Y · m",
  w: "Length · m",
  d: "Width · m",
  h: "Height · m",
  yaw: "Yaw · °",
};
function bound(x: number, min: number, max: number) {
  return Number.isFinite(x) && x >= min && x <= max;
}
export function validWorld(world: World) {
  return (
    bound(world?.gravity, 0.5, 25) &&
    bound(world.friction, 0.05, 2) &&
    Array.isArray(world.obstacles) &&
    world.obstacles.length <= 64 &&
    world.obstacles.every(
      (o) =>
        ["box", "ramp"].includes(o?.kind) &&
        Object.entries(limits).every(([k, [min, max]]) =>
          bound(o[k as keyof typeof limits], min, max),
        ),
    )
  );
}
export const empty = (): World => ({ gravity: 9.81, friction: 0.85, obstacles: [] });
const obstacle = (
  kind: Obstacle["kind"],
  x: number,
  y: number,
  w: number,
  d: number,
  h: number,
  yaw = 0,
) => ({ kind, x, y, w, d, h, yaw });
const presets = [
  { name: "Flat floor", world: empty() },
  { name: "Low grip", world: { ...empty(), friction: 0.42 } },
  { name: "High grip", world: { ...empty(), friction: 1.12 } },
  {
    name: "3 mm threshold",
    world: { ...empty(), obstacles: [obstacle("box", 0.215, 0, 0.03, 1, 0.003)] },
  },
  {
    name: "Gentle ramp",
    world: {
      ...empty(),
      obstacles: [
        obstacle("ramp", 0.42, 0, 0.36, 0.45, 0.035),
        obstacle("box", 0.83, 0, 0.46, 0.45, 0.035),
        obstacle("ramp", 1.24, 0, 0.36, 0.45, 0.035, Math.PI),
      ],
    },
  },
  {
    name: "Steps",
    world: {
      ...empty(),
      obstacles: [1, 2, 3].map((i) => obstacle("box", 0.1 + i * 0.28, 0, 0.28, 0.48, 0.008 * i)),
    },
  },
  {
    name: "Slalom",
    world: {
      ...empty(),
      obstacles: [0, 1, 2, 3].map((i) =>
        obstacle("box", 0.5 + i * 0.5, 0.15 * (-1) ** i, 0.1, 0.36, 0.1),
      ),
    },
  },
];
export class Environment {
  app: App;
  selected = -1;
  undo: World[] = [];
  drag = false;
  constructor(app: App) {
    this.app = app;
    app.view.onObstacle = (i, x, y, last) => {
      if (this.app.page !== "environment" || !this.items[i]) return;
      if (!this.drag) {
        this.drag = true;
        this.remember();
      }
      this.items[i].x = clamp(+x.toFixed(3), -10, 10);
      this.items[i].y = clamp(+y.toFixed(3), -10, 10);
      this.selected = i;
      if (last) {
        this.drag = false;
        this.changed();
        return;
      }
      const obj = app.view.obstacles.children[i];
      obj.position.x = this.items[i].x;
      obj.position.y = this.items[i].y;
      app.view.renderer.shadowMap.needsUpdate = true;
      app.view.renderPending = true;
      if (input("env-x")) {
        input("env-x").value = num(this.items[i].x, 3);
        input("env-y").value = num(this.items[i].y, 3);
      }
    };
  }
  get items() {
    return this.app.world.obstacles;
  }
  remember() {
    this.undo.push(structuredClone(this.app.world));
    if (this.undo.length > 32) this.undo.shift();
  }
  changed(fit = false, keepEditor = false) {
    this.app.view.world(this.app.world, this.selected);
    if (fit) this.app.view.fit();
    this.app.worldChanged();
    this.list(keepEditor);
  }
  start() {
    $("panel").innerHTML =
      `<div class="section"><div class="actions"><select id="world" aria-label="World"></select><button id="load-world">Load</button></div>
 <div class="actions"><button id="save-world">Save as…</button><button id="undo">Undo</button></div></div>
 <h3 class="fw-heading">Surface</h3>
 <div class="section"><label class="row">Gravity · m/s²<input type="number" id="gravity" step="any" min=".5" max="25"></label><label class="row">Friction<input type="number" id="friction" step="any" min=".05" max="2"></label></div>
 <h3 class="fw-heading">Obstacles</h3>
 <div class="section"><div class="actions"><button id="box">+ Block</button><button id="ramp">+ Ramp</button></div>
 <p class="muted">Drag to position. Ramps rise along +X before rotation.</p><div id="objects"></div>
 <div id="selected"></div>
 </div>
 <div class="section actions"><button data-page="simulate" class="primary">Simulate</button><button data-page="train">Train</button></div>`;
    const worlds = () => [...presets, ...this.app.library.worlds];
    const load = (world: World) => {
      this.remember();
      this.app.world = structuredClone(world);
      this.selected = -1;
      this.changed(true);
    };
    input("world").innerHTML = options(
      worlds().map((w) => w.name),
      0,
    );
    $("load-world").onclick = () => load(worlds()[+input("world").value].world);
    $("save-world").onclick = () =>
      nameDialog("Save environment", "My course", async (name) => {
        await request("/api/worlds/" + this.app.key, { name, world: this.app.world });
        await this.app.refresh();
        const names = worlds().map((w) => w.name);
        input("world").innerHTML = options(names, names.lastIndexOf(name));
        this.app.status("Environment saved");
      });
    $("undo").onclick = () => {
      const world = this.undo.pop();
      if (!world) return;
      this.app.world = world;
      this.selected = this.items.length ? clamp(this.selected, 0, this.items.length - 1) : -1;
      this.changed(true);
    };
    for (const k of ["gravity", "friction"] as const) {
      const el = input(k);
      el.onchange = () => {
        if (!el.value || !el.checkValidity()) {
          this.app.error(`Choose ${k} from ${el.min} to ${el.max}.`);
          el.value = String(this.app.world[k]);
          return;
        }
        this.remember();
        this.app.world[k] = +el.value;
        this.changed();
      };
    }
    for (const kind of ["box", "ramp"] as const)
      $(kind).onclick = () => {
        this.remember();
        const x = 0.3 + (this.items.length % 16) * 0.22,
          y = Math.floor(this.items.length / 16) * 0.32;
        this.items.push(obstacle(kind, x, y, 0.19, 0.26, 0.035));
        this.selected = this.items.length - 1;
        this.changed(true);
      };
    this.selected = this.items.length ? 0 : -1;
    this.app.view.world(this.app.world, this.selected);
    this.app.view.fit("top");
    this.list();
  }
  list(keepEditor = false) {
    const { world } = this.app;
    button("undo").disabled = !this.undo.length;
    for (const k of ["gravity", "friction"] as const) input(k).value = String(world[k]);
    for (const id of ["box", "ramp"]) button(id).disabled = this.items.length >= 64;
    const list = $("objects");
    list.innerHTML = this.items
      .map(
        (o, i) =>
          `<button class="item" aria-pressed="${i === this.selected}"><span>${i + 1} · ${o.kind === "box" ? "Block" : "Ramp"}</span><span>${num(o.x, 2)}, ${num(o.y, 2)} m</span></button>`,
      )
      .join("");
    list.querySelectorAll("button").forEach(
      (b, i) =>
        (b.onclick = () => {
          this.selected = i;
          this.app.view.world(world, i);
          this.list();
        }),
    );
    const obj = this.items[this.selected];
    show("selected", !!obj);
    show("objects", !!this.items.length);
    if (!obj) {
      $("selected").replaceChildren();
      return;
    }
    if (keepEditor) return;
    const fields = Object.keys(limits) as (keyof typeof limits)[];
    $("selected").innerHTML = `<strong>${caps(obj.kind)} ${this.selected + 1}</strong>${fields
      .map((k) => {
        const [min, max] = limits[k];
        const fac = k === "yaw" ? deg : 1;
        return `<label class="row">${html(fieldLabels[k])}<input id="env-${k}" type="number" step="any" min="${min * fac}" max="${max * fac}" value="${num(obj[k] * fac, k === "yaw" ? 1 : 3)}"></label>`;
      })
      .join(
        "",
      )}<div class="actions"><button id="remove">Remove</button><button id="copy">Duplicate</button></div>`;
    for (const k of fields) {
      const el = input("env-" + k);
      el.onchange = () => {
        if (!el.value || !el.checkValidity()) {
          this.app.error(`${fieldLabels[k]} must be between ${el.min} and ${el.max}.`);
          this.list();
          return;
        }
        this.remember();
        obj[k] = +el.value / (k === "yaw" ? deg : 1);
        this.changed(false, true);
      };
    }
    $("remove").onclick = () => {
      this.remember();
      this.items.splice(this.selected, 1);
      this.selected = Math.min(this.selected, this.items.length - 1);
      this.changed();
    };
    button("copy").disabled = this.items.length >= 64;
    $("copy").onclick = () => {
      this.remember();
      this.items.push({ ...obj, y: clamp(obj.y + obj.d + 0.05, -10, 10) });
      this.selected = this.items.length - 1;
      this.changed(true);
    };
  }
}
