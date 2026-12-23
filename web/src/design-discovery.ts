import { html, num } from "./model";
import { dim, lengthUnit, readable, type Candidate, type Limb, type Spec } from "./design-model";

export function testsFor(s: Spec) {
  if (s.task === "reach") return ["reach", "far", "high"];
  if (["pick", "carry"].includes(s.task)) return [s.task];
  if (s.base === "walker" || ["walk", "run", "jump"].includes(s.task))
    return ["walk", "turn", "run", "jump", ...(s.task === "travel" ? ["travel"] : [])];
  return ["travel", "turn"];
}
export const taskName = (k: string) =>
  (({ far: "Farther", high: "Higher", reach: "Target" }) as Record<string, string>)[k] ?? readable(k);
export function taskPanel(s: Spec, selected: string[], jump: number) {
  const tests = testsFor(s);
  return `<fieldset class="d-challenges"><legend>Task tests</legend><div>${tests.map((t) => `<label><input type="checkbox" data-trial="${t}" ${selected.includes(t) ? "checked" : ""}>${html(taskName(t))}</label>`).join("")}</div>
 ${tests.includes("jump") ? `<label class="d-field" id="d-jump-row" ${selected.includes("jump") ? "" : "hidden"}>Jump · ${s.units}<input type="number" id="d-jump" min="${0.005 / lengthUnit(s)}" step="any" value="${+(jump / lengthUnit(s)).toFixed(5)}"></label>` : ""}
 ${s.task === "reach" ? `<small>Farther and higher move the target by ${dim(0.01, s)} ${s.units} along one axis at a time.</small>` : ""}</fieldset>`;
}
export const profile = (c: Candidate, key: string) => c.profiles?.find((p) => p.task === key);
export function mechanism(limbs: Limb[] | undefined, s: Spec, prefix = "") {
  return (limbs ?? [])
    .map(
      (l) => `<details class="d-structure" open>
 <summary>${html(prefix + l.kind)} × ${l.count} · ${l.joints.length} joints each</summary>
 <table class="d-bom"><thead><tr><th>Joint</th><th>Drive</th><th>Link · ${s.units}</th></tr></thead>
 <tbody>${l.joints.map((j) => `<tr><td>${html(j.name)}<br><small>${html(j.axis)}</small></td><td>${html(j.drive)}${j.spring > 0 ? `<br><small>${num(j.spring, 3)} ${/slide/i.test(j.axis) ? "N/m" : "N·m/rad"}</small>` : ""}</td><td>${j.length ? dim(j.length, s) : "—"}</td></tr>`).join("")}</tbody></table>
 <p class="muted">${l.joints.filter((j) => j.passive).length} passive · ${l.joints.filter((j) => j.remote).length} remote · ${l.joints.filter((j) => j.spring > 0).length} sprung per ${html(l.kind.toLowerCase())}</p><p>${num(1000 * l.distalKg, 1)} g of motor mass beyond the ${html(l.kind.toLowerCase())} roots, all ${l.count} combined.</p></details>`,
    )
    .join("");
}

export function breakdown(c: Candidate) {
  return c.profiles?.length
    ? `<div class="d-counts">${c.profiles.map((p) => `<span title="${html(p.reason)}" class="${p.passed === p.trials ? "" : "muted"}">${html(taskName(p.task))} <b>${p.passed}/${p.trials}</b>${p.nominal === false ? " · nominal failed" : ""}</span>`).join("")}</div>`
    : "";
}
