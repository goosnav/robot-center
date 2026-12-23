import type { Spec } from "./design-model";

// Accept only entire, unambiguous briefs. Never drop a count or a trailing constraint.
export function parseBrief(text: string, presets: Record<string, Partial<Spec>>): Partial<Spec> {
  const words = ["zero", "one", "two", "three", "four", "five", "six", "seven", "eight"];
  const q = text
    .toLowerCase()
    .replace(/[-‐‑–]/g, " ")
    .replace(/\b(one|two|three|four|five|six|seven|eight)\b/g, (w) => String(words.indexOf(w)))
    .replace(/\s+/g, " ")
    .trim()
    .replace(/^(?:a |an )/, "")
    .replace(/[.?!]$/, "")
    .replace(/\b(?:robotic|robot) /g, "")
    .replace(/\b(?:motor[s]?|motos|servos?)\b/g, "motor");
  const automatic = /^(?:(\d+) motor arms?|arms? with (\d+) motor)$/.exec(q);
  const reversed = /^(\d+) motor (serial|parallel|stewart) arms?$/.exec(q);
  const arm =
    /^(?:(\d+) )?(serial|parallel|stewart) (?:(\d+) motor arms?|arms? with (\d+) motor)(?: per arm| each)?$/.exec(
      q,
    ) ||
    (reversed && ["", "1", reversed[2], reversed[1]]) ||
    (automatic && ["", "1", "auto", automatic[1] || automatic[2]]);
  if (arm) {
    const arms = Number(arm[1] || 1),
      n = Number(arm[3] || arm[4]),
      kind = arm[2] === "auto" ? "auto" : arm[2] === "serial" ? "serial" : "parallel";
    if (!(arms === 1 || arms === 2) || !(kind !== "parallel" ? [3, 4, 5, 6] : [3, 6]).includes(n))
      throw Error("Choose one or two arms. Serial takes 3–6 motors per arm, parallel takes 3 or 6.");
    return {
      ...presets[kind === "serial" ? "Serial arm" : "Parallel arm"],
      arms,
      armMotors: 0,
      armType: kind,
      ...(n === 3 ? { targetSpread: 0 } : {}),
      motors: n * arms,
      length: arms === 2 ? 0.28 : 0.19,
      name: `${arms === 2 ? "Dual " : ""}${kind} · ${n} motors per arm`,
    };
  }
  const leg =
    /^(?:(\d+) (?:legged|leg) )?(spider|walker|quadruped|hexapod|octopod|biped)(?: robot)?(?: with (\d+) motor(?: (per leg|each))?)?$/.exec(
      q,
    );
  const simple = /^(\d+) motor (walker|walking robot)$/.exec(q);
  if (leg || simple) {
    const spider = leg?.[2] === "spider",
      count = Number(leg?.[3] || simple?.[1] || 0);
    const legs = Number(
      leg?.[1] ||
        ({ spider: 6, biped: 2, quadruped: 4, hexapod: 6, octopod: 8 } as Record<string, number>)[
          leg?.[2] || ""
        ] ||
        0,
    );
    const per = leg?.[4] ? count : spider ? 3 : 0;
    const motors = leg?.[4] ? 0 : count;
    if (
      (leg?.[1] && !legs) ||
      ![0, 2, 4, 6, 8].includes(legs) ||
      per > 3 ||
      motors > 36 ||
      (spider && (legs < 4 || per !== 3 || (motors && motors !== legs * 3))) ||
      ((leg?.[3] || simple) && !count)
    )
      throw Error(
        "Use 2, 4, 6 or 8 legs. A radial spider needs at least four legs and three motors per leg.",
      );
    const preset = spider
      ? "Radial spider"
      : per === 3
        ? "Direct quadruped"
        : per === 2
          ? "Five-bar quadruped"
          : "Two-motor walker";
    return { ...presets[preset], name: text.trim(), task: "walk", legs, legMotors: per, motors };
  }
  throw Error(
    "Try “serial 5 motor arm”, “parallel 6 motor arm”, “6 legged spider with 3 motors per leg” or “2 motor walker”.",
  );
}
