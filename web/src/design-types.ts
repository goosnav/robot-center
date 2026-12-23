import type { Spec, Starts } from "./design-model";
import { html } from "./model";

export const legTypes: Record<string, string> = {
  morph: "Generated legs",
  rrr: "Direct R–R–R",
  fivebar: "Parallel five-bar",
  spider: "Radial spider",
  jansen: "Wind walker",
  parallel: "Parallel crank",
  crank: "Simple crank",
  fourbar: "Four-bar",
  serial: "Telescopic",
  klann: "Klann-inspired",
  novel: "Synthesized",
  auto: "Automatic",
};
export const articulated = (s: Spec) =>
  s.base === "walker" && ["rrr", "spider", "fivebar", "morph"].includes(s.linkage);
export function tuned(starts: Starts, linkage: string, task: string, legs: number): Partial<Spec> {
  return {
    base: "walker",
    linkage,
    legs,
    motors: 0,
    task,
    ...starts[linkage === "morph" ? "rrr" : linkage][task][legs === 2 ? "2" : "4"],
  };
}
export const firstConcept = "Direct quadruped";
export function chooseTask(s: Spec, task: string, starts: Starts) {
  if (task === s.task) return;
  if (task === "jump" && s.distance === 0.12) s.distance = 0.01;
  if (s.task === "jump" && s.distance === 0.01) s.distance = 0.12;
  s.task = task;
  if (s.linkage === "morph") return;
  if (!articulated(s) || !["walk", "run"].includes(task)) return;
  const tuning = tuned(starts, s.linkage, task, s.legs);
  for (const k of ["frequency", "duty", "stride", "lift", "amplitude", "ratio"] as const) {
    if (!s.locks.includes(k) && !s.ranges[k]) s[k] = tuning[k]!;
  }
}
export const labelFor = (s: Spec) =>
  s.base === "fixed"
    ? s.armType === "morph"
      ? "Generated arm"
      : s.armType === "parallel" && s.armMotors === 6
        ? "Stewart platform"
        : s.armType === "serial" && s.armMotors > 3
          ? "Serial arm"
          : s.arms === 2
            ? "Dual arms"
            : "Stationary arm"
    : s.base === "walker"
      ? (legTypes[s.linkage] ?? "Walker")
      : s.base === "tracks"
        ? "Tracked drive"
        : s.base === "wheels"
          ? "Differential drive"
          : "Open search";

type TypeChoice = [
  key: string,
  preset: string,
  title: string,
  description: string,
  links: string,
  drives: number[][],
  pins?: number[][],
  detail?: string,
];
// Side-view mechanism diagrams. Solid rings are driven pivots, open circles are followers.
const walkers: TypeChoice[] = [
  [
    "rrr",
    firstConcept,
    legTypes.rrr,
    "3 DOF per leg",
    "M12 10H32L47 28 23 49H30",
    [
      [12, 10],
      [32, 10],
      [47, 28],
    ],
    [],
    "M8 17h8M6 5v10M18 5v10",
  ],
  [
    "spider",
    "Radial spider",
    legTypes.spider,
    "6 legs × 3 motors",
    "M24 12H40V44H24ZM24 16L14 6 4 14M24 28L11 23 3 32M24 40L14 50 4 42M40 16L50 6 60 14M40 28L53 23 61 32M40 40L50 50 60 42",
    [
      [24, 16],
      [24, 28],
      [24, 40],
      [40, 16],
      [40, 28],
      [40, 40],
    ],
    [
      [14, 6],
      [11, 23],
      [14, 50],
      [50, 6],
      [53, 23],
      [50, 50],
    ],
  ],
  [
    "fivebar",
    "Five-bar quadruped",
    legTypes.fivebar,
    "2 DOF per leg",
    "M22 10H42L55 28 32 49 9 28 22 10M27 49H37",
    [
      [22, 10],
      [42, 10],
    ],
    [
      [9, 28],
      [55, 28],
      [32, 49],
    ],
  ],
  [
    "jansen",
    "Wind walker",
    legTypes.jansen,
    "Jansen-inspired",
    "M12 22L35 6 43 20 12 22 29 39 43 20 53 34 29 39 39 51 53 34M35 6L25 20",
    [[25, 20]],
    [
      [12, 22],
      [35, 6],
      [43, 20],
      [29, 39],
      [53, 34],
      [39, 51],
    ],
  ],
  [
    "parallel",
    "Parallel crank",
    legTypes.parallel,
    "Coupled links",
    "M14 14H40L50 24H24L14 14M24 24L20 49H28M50 24L46 49H38M20 49H46",
    [[14, 14]],
    [
      [24, 24],
      [50, 24],
      [40, 14],
    ],
    "M4 14a10 10 0 1 0 20 0a10 10 0 1 0-20 0",
  ],
  [
    "serial",
    "Telescopic legs",
    legTypes.serial,
    "Pivot + slide",
    "M23 10L33 28M36 33L43 49H50M26 20L35 16 43 33 34 37Z",
    [
      [23, 10],
      [35, 27],
    ],
  ],
];
const positioning: TypeChoice[] = [
  [
    "serial-arm",
    "Serial arm",
    "Serial arm",
    "5 motors",
    "M5 51H35L27 43H13ZM20 43V35L11 13 36 6 50 20 50 30V39M44 39H56",
    [
      [20, 43],
      [20, 35],
      [11, 13],
      [36, 6],
      [50, 20],
    ],
    [],
    "M46 30H54M46 26H54",
  ],
  [
    "parallel-arm",
    "Parallel arm",
    "Parallel arm",
    "6 motors · Stewart",
    "M5 43H59L49 50H15ZM16 10H48L43 16H21ZM7 43L21 16 26 50 32 10 38 50 43 16 57 43M16 43L16 10M48 43V10",
    [
      [7, 43],
      [16, 43],
      [26, 50],
      [38, 50],
      [48, 43],
      [57, 43],
    ],
    [
      [16, 10],
      [21, 16],
      [32, 10],
      [43, 16],
      [48, 10],
    ],
  ],
];
const other: TypeChoice[] = [
  [
    "wheels",
    "Differential wheels",
    "Wheeled",
    "Differential drive",
    "M9 20H55V34H9ZM17 20V13H40V20",
    [
      [16, 37],
      [48, 37],
    ],
    [],
    "M4 37a12 12 0 1 0 24 0a12 12 0 1 0-24 0M36 37a12 12 0 1 0 24 0a12 12 0 1 0-24 0",
  ],
  [
    "tracks",
    "Tracked drive",
    "Tracked",
    "Skid steering",
    "M16 24H48A12 12 0 0 1 48 48H16A12 12 0 0 1 16 24ZM13 24V14H47V24M21 14V9H37V14",
    [[16, 36]],
    [
      [32, 36],
      [48, 36],
    ],
    "M16 28H48A8 8 0 0 1 48 44H16A8 8 0 0 1 16 28Z",
  ],
  [
    "fixed",
    "Stationary arm",
    "Robot arm",
    "Fixed base",
    "M5 49H34L25 40H13L5 49M19 40L29 10 52 23M46 28L52 34 48 40M55 24L61 30 57 36",
    [
      [19, 40],
      [29, 10],
      [52, 23],
    ],
  ],
  [
    "carry",
    "Two-arm carry",
    "Mobile arms",
    "Two-arm carry",
    "M10 40H54V48H10ZM15 40L8 16 24 9V20M49 40L56 16 40 9V20",
    [
      [15, 40],
      [8, 16],
      [24, 9],
      [49, 40],
      [56, 16],
      [40, 9],
    ],
    [],
    "M27 14H37V25H27Z",
  ],
  [
    "auto",
    "Open search",
    "Open search",
    "Choose by limits",
    "M8 20V9H21M43 9H56V20M56 35V46H43M21 46H8V35M16 36L32 16 48 36Z",
    [[32, 16]],
    [
      [16, 36],
      [48, 36],
    ],
  ],
];
function row(
  [key, preset, title, desc, links, drives, pins = [], detail = ""]: TypeChoice,
  active: string,
) {
  const pivots = (pts: number[][], r: number) =>
    pts.map(([x, y]) => `<circle cx="${x}" cy="${y}" r="${r}"/>`).join("");
  return `<button data-type="${key}" data-preset="${preset}" aria-pressed="${active === key}">
 <svg aria-hidden="true" viewBox="0 0 64 56" fill="none" stroke-linecap="round" stroke-linejoin="round" stroke="currentColor" stroke-width="2.6">
 <path d="${detail}" stroke-width="1.5"/><path d="${links}"/><g fill="white" stroke-width="1.8">${pivots(pins, 2.8)}</g>
 <g fill="var(--accent)" stroke="white" stroke-width="1">${pivots(drives, 5)}</g><g fill="white" stroke="none">${pivots(drives, 1.4)}</g></svg>
 <span>${html(title)}<small>${html(desc)}</small></span></button>`;
}
export function catalog(s: Spec) {
  const active =
    s.base === "fixed" && s.armType === "auto"
      ? "auto"
      : s.base === "fixed" && (s.armMotors || s.motors / s.arms) > 3
        ? s.armType + "-arm"
        : s.base === "walker"
          ? s.linkage
          : s.base === "wheels" && s.arms === 2
            ? "carry"
            : s.base;
  const group = (title: string, items: TypeChoice[]) =>
    `<h2 class="fw-heading">${title}</h2>${items.map((r) => row(r, active)).join("")}`;
  return (
    group("Leg mechanisms", walkers) +
    group("Manipulators", [...positioning, ...other.slice(2, 4)]) +
    group("Mobile bases", other.slice(0, 2)) +
    group("Discovery", other.slice(4))
  );
}
