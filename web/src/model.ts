export type Robot = "hm" | "fb";
export type Edition = "original" | "build";
export type ModelKey = Robot | `${Robot}-original`;
export const versions = {
  hm: { original: "hm-v1", build: "hm-v3" },
  fb: { original: "fb-v12", build: "fb-v13" },
} as const;
export function modelKey(robot: Robot, edition: Edition): ModelKey {
  return edition === "build" ? robot : `${robot}-original`;
}
export function editionFor(robot: Robot, revision: string): Edition {
  if (revision === versions[robot].original) return "original";
  if (revision === versions[robot].build) return "build";
  throw Error("Unrecognized model revision. Choose an exported Robot Center setup.");
}
export type Page =
  "home" | "simulate" | "mechanics" | "train" | "control" | "environment" | "build" | "design";
export const modes: Page[] = [
  "control",
  "simulate",
  "mechanics",
  "train",
  "environment",
  "build",
  "design",
];
export type Pose = [number, number, number, number, number, number, number];
export type Side = "left" | "right" | "center";
export interface Body {
  name: string;
  label: string;
  side: Side;
  mesh: string;
  sole?: { center: [number, number, number]; size: [number, number] };
  color: string;
  materials?: { start: number; count: number; color: string; label: string }[];
  pose: Pose;
  mass: number;
  parent?: string;
  joint?: { anchor: [number, number, number]; axis: [number, number, number]; driven: boolean };
}
export interface Gait {
  name: string;
  kind: string;
  robot: Robot;
  revision: string;
  policy?: number[][];
  params: Record<string, number>;
}
export interface Profile {
  parameters?: Record<
    string,
    { label: string; min: number; max: number; step: number; unit: string }
  >;
  id: Robot;
  soles: string[];
  closures: { a: string; b: string; pointA: [number, number, number]; id: string }[];
  source: string;
  name: string;
  revision: string;
  bodies: Body[];
  drives: { name: string; label: string; body: string; min: number; max: number }[];
  gaits: Gait[];
}
export interface Obstacle {
  kind: "box" | "ramp";
  x: number;
  y: number;
  w: number;
  d: number;
  h: number;
  yaw: number;
}
export interface World {
  gravity: number;
  friction: number;
  obstacles: Obstacle[];
}
export type Scene = { name: string; world: World };
export type Epoch = {
  epoch: number;
  score: number;
  distance: number;
  speed: number;
  energy: number;
  falls: number;
};
export type Run = {
  id: string;
  name: string;
  method: "cma" | "ppo";
  epoch: number;
  epochs: number;
  seed: number;
  remote: boolean;
  status: "queued" | "running" | "paused" | "cancelled" | "complete" | "failed";
  history: Epoch[];
  best: Gait | null;
  bestScore?: number;
  world: World;
  initial: Gait;
  error?: string;
};
export type Library = { runs: Run[]; gaits: Gait[]; worlds: Scene[] };
export interface Frame {
  type: "frame";
  mode: string;
  phase?: number | null;
  paused?: boolean;
  time: number;
  poses: Record<string, Pose>;
  joints: number[];
  metrics: {
    flight: number;
    steps: number;
    lateral: number;
    rise: number;
    distance: number;
    speed: number;
    energy: number;
    roll: number;
    pitch: number;
    yaw: number;
    height: number;
    slip: number;
    fallen: boolean;
    contacts: boolean[];
    closure: number;
  };
}
export interface State {
  type: "state";
  mine?: boolean;
  virtual?: boolean;
  gaits?: string[];
  rate_limit?: number;
  robot: Robot;
  armed: boolean;
  calibrated: boolean;
  positions: (number | null)[];
  target: (number | null)[];
  volts: (number | null)[];
  temperatures: (number | null)[];
  age_ms: number | null;
  sensors: Record<string, unknown>;
  fault?: string;
}
export const deg = 180 / Math.PI;
export const clamp = (x: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, x));
export const num = (x?: number | null, places = 1) =>
  x == null || !Number.isFinite(x) ? "—" : x.toFixed(places);
export function html(value: unknown) {
  return String(value)
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");
}
export function $(id: string) {
  return document.getElementById(id)!;
}
export function input(id: string) {
  return $(id) as HTMLInputElement;
}
export function button(id: string) {
  return $(id) as HTMLButtonElement;
}
export function show(id: string, visible: boolean) {
  $(id).hidden = !visible;
}
export function icon(name: string, size = 16) {
  return `<img src="/icons/${name}.svg" alt="" width="${size}" height="${size}" />`;
}
export const caps = (s: string) => s[0].toUpperCase() + s.slice(1);
export function set(id: string, text: string) {
  const el = document.getElementById(id);
  if (el && el.textContent !== text) el.textContent = text;
}
export function options(items: string[], current: number) {
  return items
    .map(
      (name, i) => `<option value="${i}" ${i === current ? "selected" : ""}>${html(name)}</option>`,
    )
    .join("");
}
export function download(obj: unknown, name: string) {
  const link = document.createElement("a");
  link.href = URL.createObjectURL(
    new Blob([JSON.stringify(obj, null, 2)], { type: "application/json" }),
  );
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}
export function pressed(id: string, on: boolean) {
  $(id)?.setAttribute("aria-pressed", String(on));
}
export async function request<T>(path: string, body?: unknown): Promise<T> {
  const response = await fetch(
    path,
    body === undefined
      ? { cache: "no-store" }
      : {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(body),
        },
  );
  if (!response.ok) {
    const reason = await response.json().catch(() => null);
    const detail = reason?.detail ?? reason?.error;
    throw new Error(
      typeof detail === "string"
        ? detail
        : Array.isArray(detail)
          ? detail.map((e: { msg: string }) => e.msg).join(". ")
          : "Request failed (" + response.status + ")",
    );
  }
  return response.json();
}
export function storage(key: string, value?: string) {
  try {
    if (value !== undefined) localStorage.setItem("rc." + key, value);
    return localStorage.getItem("rc." + key);
  } catch {
    return null;
  }
}
