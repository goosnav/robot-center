import { num, type Pose, type World } from "./model";

export const tabs = [
  "Requirements",
  "Design",
  "Gait",
  "Analysis",
  "Explore",
  "Compare",
  "BOM",
  "Export",
] as const;
export type Tab = (typeof tabs)[number];
export const components = {
  material: "Structure",
  motor: "Motor",
  sbc: "Computer",
  power: "Power",
  kit: "Drive hardware",
};
export type Category = keyof typeof components;
export type Item = { name: string; source: string } & Record<string, number | string | number[]>;
export type Catalog = Record<Category, Record<string, Item>>;
export interface Spec extends Record<Category, string> {
  effector: import("./effector-model").Tool | null;
  version: number;
  name: string;
  units: "in" | "mm";
  base: "auto" | "walker" | "wheels" | "tracks" | "fixed";
  legs: number;
  arms: number;
  motors: number;
  legMotors: number;
  armGenome: {
    axis: string;
    weight: number;
    source: number;
    home: number;
    gain: number;
    spring: number;
    remote: boolean;
  }[];
  legGenome: Record<string, string | number>;
  armMotors: number;
  armShape: number;
  reachZ: number;
  targetSpread: number;
  linkage: string;
  armType: string;
  task: string;
  payload: number;
  distance: number;
  duration: number;
  friction: number;
  slope: number;
  obstacle: number;
  maxLength: number;
  maxWidth: number;
  maxHeight: number;
  maxMass: number;
  maxCost: number;
  minRuntime: number;
  minSpeed: number;
  minMargin: number;
  maxError: number;
  minClearance: number;
  length: number;
  width: number;
  height: number;
  upper: number;
  lower: number;
  crank: number;
  radius: number;
  reach: number;
  frequency: number;
  duty: number;
  stride: number;
  lift: number;
  gait: string;
  amplitude: number;
  phase: number;
  ratio: number;
  cable: number;
  policy: number[];
  belt: boolean;
  genes: number[];
  locks: string[];
  ranges: Record<string, [number, number]>;
  overrides: Partial<Record<Category, Record<string, number>>>;
  world: World | null;
}
export type Parameter = Exclude<
  { [K in keyof Spec]: Spec[K] extends number ? K : never }[keyof Spec],
  "version"
>;
export type Geom = {
  name: string;
  body: string;
  type: "box" | "sphere" | "capsule" | "cylinder" | "ellipsoid";
  size: [number, number, number];
  color: number[];
};
export type Frame = {
  time: number;
  poses: Pose[];
  com: number[];
  contacts: number[][];
  support?: number[][];
  torques: number[];
  watts: number;
  joints: number[][];
  angles: number[];
};
export type Joint = {
  name: string;
  body: string;
  xyz: number[];
  axis: number[];
  powered: boolean;
  actuator: number;
  type: "slide" | "hinge";
  limits: number[] | null;
};
export type Limb = {
  kind: string;
  count: number;
  distalKg: number;
  joints: {
    name: string;
    axis: string;
    drive: string;
    length: number;
    spring: number;
    remote: boolean;
    passive: boolean;
  }[];
};
export type Report = {
  limbs?: Limb[];
  layout?: {
    fits: boolean;
    clearance: number;
    gap: number;
    split: string;
    required: number[];
    boxes: { name: string; size: number[]; center: number[] }[];
    alternatives: { split: string; required: number[] }[];
  };
  temperatureRise: number;
  deflection: number;
  mass: number;
  cost: number;
  watts: number;
  runtime: number | null;
  section: number;
  stress: number;
  margin: number;
  peakA: number;
  dimensions: number[];
  bom: { assembly: string; name: string; qty: number; kg: number; cost: number; note: string }[];
  fabrication: { name: string; qty: number; shape: string; dimensions: number[] }[];
  warnings: string[];
  violations: string[];
  ranges: Record<string, number[]>;
  motors: number;
  com: number[];
  peakTorque: number;
  buckling: number;
};
export type Design = {
  phases?: number[];
  spec: Spec;
  geoms: Geom[];
  frames: Frame[];
  joints: Joint[];
  report: Report;
  result?: {
    success: boolean;
    reason: string;
    distance: number;
    wh: number;
    heading: number;
    jump: number;
    speed: number;
    clearance: number;
    airborne: number;
    steps?: number;
    stepsByLeg?: number[];
    flights?: number;
    flightLandings?: number;
    dutyByLeg?: number[];
    gaitPass?: boolean;
    gaitReason?: string;
    footfalls?: {
      dt: number;
      masks: number[];
      landings: number[][];
      flights: [number, number][];
      blocked: number[];
    };
    lift?: number;
    error?: number;
    shared?: number;
    moving?: number;
    gripPeak?: number;
    placed?: boolean;
    released?: boolean;
  };
};
export type Snapshot = { id: string; name: string; spec: Spec };
export type Candidate = {
  limbs?: Limb[];
  profiles?: {
    task: string;
    settings: Partial<Spec>;
    passed: number;
    nominal?: boolean;
    nominalReason?: string;
    trials: number;
    reason: string;
  }[];
  mate?: string;
  lineage?: string[];
  outcomes?: {
    task?: string;
    jump?: number;
    heading: number;
    tilt: number;
    steps?: number;
    flights?: number;
    seed: number;
    error?: number;
    conditions?: { targetOffset?: number[] };
    reason: string;
    wh: number;
    distance: number;
    success: boolean;
  }[];
  id: string;
  spec: Spec;
  parent: string;
  topology: string;
  success: number;
  trials: number;
  wh: number | null;
  mass: number;
  cost: number;
  reason: string;
  violations: string[];
  score: number;
};
export type Study = {
  tasks?: string[];
  engineVersion?: string;
  compatible?: boolean;
  spec: Spec;
  id: string;
  name: string;
  status: "running" | "paused" | "complete" | "cancelled" | "failed";
  elapsed: number;
  seconds: number;
  seed: number;
  workers: number;
  generation: number;
  tested: number;
  generated?: number;
  retainedGraphs?: number;
  message: string;
  history: number[];
  energyHistory?: (number | null)[];
  candidates: Candidate[];
};
export type Starts = Record<string, Record<string, Record<string, Partial<Spec>>>>;
export type Library = {
  examples?: { spec: Spec; profiles: NonNullable<Candidate["profiles"]> }[];
  starts: Starts;
  defaults: Spec;
  catalog: Catalog;
  designs: Snapshot[];
  studies: Pick<Study, "id" | "name" | "status">[];
};
export type Budget = {
  seconds: number;
  seed: number;
  workers: number;
  discovery: string;
  learning: boolean;
};
export const dim = (v: number, s: Spec) => num(v / lengthUnit(s), s.units === "in" ? 2 : 1);
export const lengthUnit = (s: Spec) => (s.units === "in" ? 0.0254 : 0.001);
export const degrees = Math.PI / 180;
export const lengths: Parameter[] = [
  "stride",
  "lift",
  "distance",
  "obstacle",
  "maxLength",
  "maxWidth",
  "maxHeight",
  "length",
  "width",
  "height",
  "upper",
  "lower",
  "crank",
  "radius",
  "reach",
  "reachZ",
  "targetSpread",
  "cable",
  "minClearance",
  "minSpeed",
  "maxError",
];
export const scale = (k: Parameter, s: Spec) =>
  lengths.includes(k) ? lengthUnit(s) : k === "phase" ? degrees : 1;
export const readable = (id: string) =>
  id
    .replace(/^arm(\d+)_/, (_, i) => "arm " + (Number(i) + 1) + "_")
    .replace(/^leg(\d+)_/, "leg $1_")
    .replaceAll("_", " ")
    .replace(/([a-z])([A-Z])/g, "$1 $2")
    .replace(/^./, (c) => c.toUpperCase());
export const money = (v: number) => "$" + num(v, 2);
export const pct = (v: number) => num(v * 100, 0) + "%";
export const elapsed = (s: number) =>
  [Math.floor(s / 3600), Math.floor(s / 60) % 60, Math.floor(s) % 60]
    .map((n) => String(n).padStart(2, "0"))
    .join(":");

export type PoseQuery = { part?: string; inputs?: number[]; target?: number[]; time?: number };
export type Solution = {
  frame: Frame;
  part: string;
  parts: Record<string, string>;
  endpoint: string;
  controls: {
    label: string;
    symbol: string;
    unit: "rad" | "m" | "rad/s";
    min: number;
    max: number;
    value: number;
  }[];
  point: number[];
  axes: [number, number];
  trace: number[][];
  chain: number[][];
  target: number[] | null;
  error?: number[];
  distance?: number;
  reached?: boolean;
  time: number | null;
  equations: { title: string; formula: string; values: string; note: string }[];
  singular: boolean;
  jacobian: number[][];
  notes: string[];
  worksheet: string;
};
