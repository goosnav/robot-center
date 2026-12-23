"""MAP-Elites over mechanism graphs with continuous CMA-ES refinements."""

import copy
import math
import time

import mujoco as mj
import numpy as np
from cmaes import CMA

from . import challenges, discovery
from .allocation import JOINT_DRIVES, MAX_MOTORS, allocations
from .engine import compile_design, simulate
from .engineering import report
from .graph import fingerprint, graph, original
from .scene import Scene
from .spec import BOUNDS, CATALOG, public
from .starts import ALL_STARTS


def confidence(n, k):
    if k == 0:
        return 0.0
    # Lower endpoint of a 95% Wilson interval.
    z = 1.96
    return (k + z * z / 2 - z * math.sqrt(k * (n - k) / n + z * z / 4)) / (n + z * z)


def rank(c):
    return (
        bool(c["violations"]),
        -c["score"],
        c["wh"] if c["wh"] is not None else math.inf,
        c["mass"],
        c["cost"],
        c["id"],
    )


def progress(s, result):
    """Partial credit for search only. A pass still requires every task gate."""
    if s["task"] == "reach" and "error" in result:
        return 1 / (1 + result["error"] / max(0.005, s["distance"]))
    if "shared" in result:
        return result["shared"]
    key = "jump" if s["task"] == "jump" else "distance"
    fraction = min(1.0, result[key] / s["distance"])
    if s["task"] not in ("walk", "run"):
        return fraction
    # Saturation per leg prevents a single chattering limb or a long slide
    # from substituting for regular forward placements by the other legs.
    steps = sum(min(2, k) for k in result.get("stepsByLeg", []))
    goals = [max(0.0, fraction), steps / (2 * s["legs"]), result.get("gaitPass", False)]
    if s["task"] == "run":
        goals.append(min(1.0, result.get("flightLandings", 0) / 2))
    return sum(goals) / len(goals)


def assess(job):
    candidate, seeds = job
    c = copy.deepcopy(candidate)
    c.update(
        violations=[],
        success=0.0,
        score=0.0,
        wh=None,
        trials=0,
        mass=0.0,
        cost=0.0,
        reason="",
        topology="Rejected",
        progress=0.0,
        outcomes=[],
    )
    if c.get("tasks"):
        return challenges.evaluate(c, seeds, assess, confidence)
    try:
        spec = c["spec"]
        s, _, m = compile_design(spec)
        c["spec"] = public(s)
        c["topology"] = fingerprint(graph(m))
        if (
            s["base"] == "walker"
            and s["linkage"] == "novel"
            and not original(tuple(s["genes"]))
        ):
            raise ValueError("Graph duplicates an established linkage")
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        scene = Scene(m)
        scene.sample(d)
        r = report(s, m, scene, d.subtree_com[scene.base].tolist())
        c.update(
            limbs=r.get("limbs", []),
            mass=r["mass"],
            cost=r["cost"],
            violations=r["violations"],
        )
        if r["violations"]:
            c["reason"] = r["violations"][0]
            return c
        results = []
        for index, seed in enumerate(seeds):
            if index or seed:
                s, _, m = compile_design(spec, seed)
            q = simulate(s, m)
            results.append(q)
        n = len(results)
        k = sum(q["success"] for q in results)
        violations = sorted({v for q in results for v in q["report"]["violations"]})
        reason = next((q["reason"] for q in results if not q["success"]), "Completed")
        work = sum(q["wh"] for q in results)
        c.update(
            success=k / n,
            trials=n,
            score=confidence(n, k),
            wh=work / k if k else None,
            progress=float(np.mean([progress(s, q) for q in results])),
            violations=violations,
            reason=violations[0] if violations else reason,
            outcomes=[
                {
                    key: r[key]
                    for key in [
                        "success",
                        "distance",
                        "error",
                        "reason",
                        "wh",
                        "jump",
                        "heading",
                        "tilt",
                        "conditions",
                        "steps",
                        "stepsByLeg",
                        "dutyByLeg",
                        "flights",
                        "flightLandings",
                        "airborne",
                        "gaitPass",
                        "gaitReason",
                    ]
                    if key in r
                }
                | {"seed": seed}
                | (
                    {"limits": r["report"]["violations"]}
                    if candidate.get("_suite")
                    else {}
                )
                for r, seed in zip(results, seeds)
            ],
        )
    except (ValueError, ArithmeticError, mj.FatalError, np.linalg.LinAlgError) as e:
        c.update(violations=[str(e)[:150]], reason=str(e)[:150])
    return c


def architectures(s, mode):
    """Group feasible count triples by family before sampling candidates.

    Sample families first so a linkage with many transmission choices does not
    drown out exact-drive families. A motor budget includes all arm drives.
    """

    def allowed(key, values):
        if key in s["ranges"] and key not in s["locks"]:
            lo, hi = s["ranges"][key]
            if not hi and key != "arms":
                return values
            return [v for v in values if lo <= v <= hi]
        return [s[key]] if s[key] or key == "arms" else values

    arms = allowed("arms", range(3))
    legs = allowed("legs", (2, 4, 6, 8))
    motors = allowed("motors", range(MAX_MOTORS + 1))
    walker_only = s["task"] in ("walk", "run", "jump") or mode == "novel"
    arm_task = s["task"] in ("reach", "pick", "carry")
    bases = ["walker"] if walker_only else ["walker", "wheels", "tracks"]
    if not walker_only and s["task"] in ("reach", "pick"):
        bases.insert(0, "fixed")
    if s["base"] != "auto":
        bases = [s["base"]] if not walker_only or s["base"] == "walker" else []
    families = ["parallel", "crank", "fourbar", "klann", "jansen", "serial"]
    if s["task"] in ("walk", "run"):
        families = [*JOINT_DRIVES, *families]
    else:
        families.extend(JOINT_DRIVES)
    if mode == "both":
        families.append("novel")
    if mode == "novel":
        families = ["novel"]
    elif s["linkage"] != "auto":
        families = [s["linkage"]]

    options = {}
    for base in bases:
        for family in families if base == "walker" else [s["linkage"]]:
            for a in arms:
                if (arm_task and not a) or (
                    base == "fixed" and (not a or s["task"] == "carry")
                ):
                    continue
                for n in legs:
                    for _, _, _, total in allocations(s, base, family, n, a):
                        triple = (n, a, total)
                        if total in motors:
                            group = options.setdefault((base, family), [])
                            if triple not in group:
                                group.append(triple)
    if not options:
        raise ValueError(
            "No compatible base, leg, arm and motor counts. Check ranges or use automatic motors."
        )
    return options


def layouts(s, mode):
    """Enumerate the actual discrete search space, before geometric checks."""
    if mode in discovery.MODES:
        by_family = discovery.space(s, mode, architectures)
    else:
        by_family = _catalog(s, mode)
    return [
        {
            "base": base,
            "linkage": family,
            "armType": kind,
            "count": len(items),
            "motors": sorted({row[-1] for row in items}),
        }
        for (base, family, kind), items in by_family.items()
    ]


def _catalog(s, mode):
    by_family = {}
    for (base, family), triples in architectures(s, mode).items():
        for legs, arms, total in triples:
            for kind, per, drive, _ in allocations(s, base, family, legs, arms, total):
                key = (base, family if base == "walker" else "", kind if arms else "")
                by_family.setdefault(key, set()).add(
                    (legs if base == "walker" else 0, arms, per, drive, total)
                )
    return by_family


def design_key(c):
    # A graph of three hinges alone cannot distinguish a radial yaw hip
    # from a sagittal leg. Keep different axis layouts in separate niches.
    s = c["spec"]
    return ":".join(
        [
            c["topology"],
            s["base"],
            s["linkage"] if s["base"] == "walker" else "",
            s["armType"] if s["arms"] else "",
        ]
    )


def starter(p):
    if p["linkage"] == "morph":
        if p["motors"] == 2 and p["legs"] == 4:
            return dict(ALL_STARTS["rrr"]["walk"]["4"], frequency=2.484, stride=0.02976)
        p = dict(p, linkage="rrr", task="run" if p["task"] == "run" else "walk")
    if (
        p["base"] == "walker"
        and p["linkage"] in ALL_STARTS
        and p["task"] in ("walk", "run")
    ):
        return ALL_STARTS[p["linkage"]][p["task"]]["2" if p["legs"] == 2 else "4"]
    return {}


def discrete(s, rng, index, mode, options=None, seed_family=None):
    p = copy.deepcopy(s)

    def choose(items):
        return (
            items[0]
            if not index or seed_family
            else items[int(rng.integers(len(items)))]
        )

    options = options or architectures(s, mode)
    bases = list(dict.fromkeys(base for base, _ in options))
    base = "walker" if seed_family else choose(bases)
    families = [family for b, family in options if b == base]
    if mode == "both" and "novel" in families:
        families.extend(["novel", "novel"])
    family = seed_family or choose(families)
    p["base"], p["linkage"] = base, family
    p["legs"], p["arms"], p["motors"] = choose(options[base, family])
    if base == "walker" and family == "novel" and index:
        p["genes"] = rng.integers(0, 8, size=8).tolist()
    if base == "walker" and (family in JOINT_DRIVES or family == "morph"):
        if seed_family:
            for key, value in starter(p).items():
                if key not in s["locks"] and key != "gait":
                    p[key] = value
        if s["gait"] == "auto":
            # Trot, pace and ripple coincide with one pair of legs.
            p["gait"] = (
                "trot"
                if p["legs"] == 2
                else choose(["trot", "pace", "bound", "ripple"])
            )
    configs = list(allocations(s, base, family, p["legs"], p["arms"], p["motors"]))
    p["armType"], p["armMotors"], _, _ = configs[index % len(configs)]
    for group, items in CATALOG.items():
        if p[group] == "auto":
            p[group] = choose(list(items))
    return p


def bounds(s, p):
    keys = ["length", "width", "height", "ratio"]
    if p["base"] == "walker":
        keys += ["upper", "lower", "frequency", "phase", "amplitude"]
        if p["linkage"] not in ("rrr", "morph"):
            keys += ["crank"]
        if p["linkage"] in JOINT_DRIVES or p["linkage"] == "morph":
            keys += ["stride", "lift", "duty"]
    if p["base"] in ("wheels", "tracks"):
        keys += ["radius"]
    if p["arms"]:
        keys += ["reach"]
        if p["armMotors"] > 3 and p["armType"] != "morph":
            keys += ["armShape"]
    initial = starter(p)
    limits = {}
    for key in keys:
        if key in s["locks"]:
            continue
        v = s[key]
        lo, hi = BOUNDS[key]
        ref = initial.get(key, v)
        a, b = s["ranges"].get(
            key,
            (max(lo, min(ref, v) * 0.62), min(hi, max(ref, v) * 1.38))
            if key != "phase"
            else (max(lo, min(ref, v) - 0.55), min(hi, max(ref, v) + 0.55)),
        )
        if key in ("length", "width", "height"):
            cap = s["max" + key.title()]
            if cap and cap < b and key not in s["ranges"]:
                b = max(lo, cap)
                a = min(a, max(lo, b * 0.72))
        if a == b:
            p[key] = a
        else:
            limits[key] = (a, b)
    return limits


def fill(p, limits, x):
    for (key, (a, b)), v in zip(limits.items(), x):
        p[key] = float(np.clip(a + v * (b - a), a, b))
    return p


def population(r):
    gen = r["generation"]
    state = r["state"]
    rng = np.random.default_rng([r["seed"], gen])
    spec = r["spec"]
    elites = list(
        {
            c["id"]: c for c in sorted(state.get("archive", {}).values(), key=score)
        }.values()
    )
    healthy = [e for e in elites if not e["violations"]]
    parent = (
        (healthy or elites)[int(rng.integers(min(6, len(healthy or elites))))]
        if elites
        else None
    )
    if gen % 3 and len(healthy) > 1:
        # Allocate refinement rounds across mechanism layouts. A low idle draw
        # on one mechanism should not starve the alternatives of refinements.
        champions = {}
        for elite in healthy:
            champions.setdefault(design_key(elite), elite)
        if len(champions) > 1:
            slot = (gen // 3) * 2 + gen % 3 - 1
            parent = list(champions.values())[slot % len(champions)]
    pop = []

    def add(p, prior=""):
        lineage = (parent.get("lineage", []) + [prior])[-64:] if prior else []
        pop.append(
            {
                "id": f"{gen + 1}.{len(pop) + 1}",
                "spec": p,
                "tuning": parent.get("tuning", {}) if prior else {},
                "parent": prior,
                "lineage": lineage,
            }
        )

    if (
        r["discovery"] in discovery.MODES
        and (not parent or gen % 3 != 1)
        and not (parent and r["learning"] and gen % 5 == 2 and gen % 3)
    ):
        space = discovery.space(spec, r["discovery"], architectures)
        return discovery.breed(
            r, elites, rng, space, bounds, discrete, fill, starter
        ), None
    if parent and gen % 3:
        p = copy.deepcopy(parent["spec"])
        limits = bounds(spec, p)
        if r["learning"] and gen % 5 == 2:
            # Episodic Gaussian policy gradient, paired perturbations.
            mean = np.array(p["policy"] or [0.0] * 6)
            noise = rng.standard_normal((4, 6))
            for delta in np.vstack([noise, -noise]):
                add(
                    dict(p, policy=np.clip(mean + 0.12 * delta, -2, 2).tolist()),
                    parent["id"],
                )
            return pop, ("policy", parent, noise)
        if len(limits) == 1:
            # CMA needs at least two variables. Mutate the sole free dimension
            # around the selected elite, retaining exact user locks.
            k, (lo, hi) = next(iter(limits.items()))
            for delta in rng.normal(0, 0.12, 8):
                add(
                    dict(p, **{k: float(np.clip(p[k] + delta * (hi - lo), lo, hi))}),
                    parent["id"],
                )
            return pop, None
        if len(limits) >= 2:
            x = np.array(
                [np.clip((p[k] - a) / (b - a), 0, 1) for k, (a, b) in limits.items()]
            )
            opt = CMA(
                x,
                0.17,
                bounds=np.array([[0.0, 1.0]] * len(x)),
                population_size=8,
                seed=int(rng.integers(2**31)),
            )
            key = design_key(parent)
            ck = state.get("cma", {}).get(key)
            if ck and len(ck["_mean"]) == len(x) and ck["_g"] < 30:
                # Only the six changing numerical fields from the pinned optimizer.
                for k, v in ck.items():
                    setattr(opt, k, np.array(v) if isinstance(v, list) else v)
            samples = [opt.ask() for _ in range(8)]
            for point in samples:
                add(fill(copy.deepcopy(p), limits, point), parent["id"])
            return pop, ("cma", key, opt, samples)
    if r["discovery"] in discovery.MODES:
        space = discovery.space(spec, r["discovery"], architectures)
        return discovery.breed(
            r, elites, rng, space, bounds, discrete, fill, starter
        ), None
    options = architectures(spec, r["discovery"])
    # Preserve the first proposal and offer one tested timing/geometry seed
    # per compatible articulated mechanism. All pass through the same bounds.
    seeds = [
        k
        for k in ALL_STARTS
        if ("walker", k) in options and spec["task"] in ("walk", "run")
    ]
    # Give each feasible fixed arm layout a nominal trial before perturbations.
    layouts = []
    if spec["base"] == "fixed":
        for legs, arms, total in options["fixed", spec["linkage"]]:
            for kind, per, _, _ in allocations(
                spec, "fixed", spec["linkage"], legs, arms, total
            ):
                layout = (arms, total, kind, per)
                if layout not in layouts:
                    layouts.append(layout)
    for i in range(8):
        index = gen * 8 + i
        seed_family = seeds[index - 1] if 0 < index <= len(seeds) else None
        p = discrete(spec, rng, index, r["discovery"], options, seed_family)
        if layouts:
            p["arms"], p["motors"], p["armType"], p["armMotors"] = layouts[
                ((gen // 3) * 8 + i) % len(layouts)
            ]
        prior = ""
        if (
            parent
            and parent["spec"]["linkage"] == "novel"
            and i % 2
            and p["base"] == "walker"
            and ("walker", "novel") in options
            and any(
                allocations(p, "walker", "novel", p["legs"], p["arms"], p["motors"])
            )
        ):
            p["linkage"] = "novel"
            prior = parent["id"]
            split = int(rng.integers(1, 8))
            p["genes"][:split] = parent["spec"]["genes"][:split]
            p["genes"][int(rng.integers(8))] = int(rng.integers(8))
        limits = bounds(spec, p)
        if not index or seed_family or (gen // 3) * 8 + i < len(layouts):
            for key, (lo, hi) in limits.items():
                p[key] = min(hi, max(lo, p[key]))
            if not index or p != pop[0]["spec"]:
                add(p, prior)
                continue
        x = [(p[k] - a) / (b - a) for k, (a, b) in limits.items()]
        x = np.array(x) + rng.normal(0, 0.14, len(x))
        add(fill(p, limits, x), prior)
    return pop, None


def score(c):
    if c.get("tasks"):
        return (
            bool(c["violations"]),
            -c.get("combinedWorst", c.get("worst", 0)),
            -c.get("combinedSuccess", c["success"]),
            -c.get("nominalPasses", 0),
            -c["score"],
            -c["progress"] if c["success"] < 1 else 0.0,
            *rank(c)[2:],
        )
    # Progress only breaks ties between failures during search.
    return (
        bool(c["violations"]),
        -c["score"],
        -c["progress"] if not c["success"] else 0.0,
        *rank(c)[2:],
    )


def archive(state, c):
    table = state.setdefault("archive", {})
    # One elite per graph and progress band. Keep a second axis for cost and mass.
    group = design_key(c) + ":" + str(round(3 * max(0, c["progress"])))
    # Keep distinct link proportions even when two solutions share the same graph.
    s = c["spec"]
    if s.get("armGenome"):
        span = sum(g["weight"] for g in s["armGenome"])
        group += f":arm{round(12 * s['armGenome'][0]['weight'] / span)}"
    elif s.get("armMotors", 0) > 3:
        group += f":arm{round(12 * s['armShape'])}"
    elif s.get("linkage") in JOINT_DRIVES or s.get("legGenome"):
        group += f":leg{round(8 * s['upper'] / s['lower'])}"
    for metric in ("quality", "mass", "cost"):
        key = group + ":" + metric

        def order(v, metric=metric):
            if metric == "quality":
                return score(v)
            return score(v)[:3] + (v[metric],) + score(v)[3:]

        if key not in table or order(c) < order(table[key]):
            table[key] = c
    if len(table) > 96:
        for k in sorted(table, key=lambda k: score(table[k]))[96:]:
            del table[k]


def shortlist(state):
    items = sorted({c["id"]: c for c in state["archive"].values()}.values(), key=score)
    seen = set()
    heads = []
    for c in items:
        if design_key(c) not in seen:
            seen.add(design_key(c))
            heads.append(c)
    return heads + [c for c in items if c not in heads]


def feedback(r, algo, results):
    if not algo:
        return
    state = r["state"]
    if algo[0] == "cma":
        _, key, opt, samples = algo
        idx = sorted(range(len(results)), key=lambda i: score(results[i]))
        opt.tell([(p, idx.index(i)) for i, p in enumerate(samples)])
        cma = state.setdefault("cma", {})
        if len(cma) > 48:
            cma.pop(next(iter(cma)))
        cma[key] = {
            k: np.asarray(getattr(opt, k)).tolist()
            for k in ("_mean", "_C", "_p_sigma", "_pc", "_sigma", "_g")
        }
    elif algo[0] == "policy":
        _, parent, noise = algo

        def reward(c):
            return (
                -2.0
                if c["violations"]
                else c["success"] + 0.1 * c["progress"] - 0.1 * (c["wh"] or 0.0)
            )

        returns = np.array([reward(c) for c in results])
        update = np.mean((returns[:4] - returns[4:])[:, None] * noise, axis=0)
        new = np.array(parent["spec"]["policy"] or [0.0] * 6) + 0.15 * update
        # Test the updated mean independently before it can enter the archive.
        return {
            "id": f"{r['generation'] + 1}.9",
            "spec": dict(parent["spec"], policy=np.clip(new, -2, 2).tolist()),
            "parent": parent["id"],
            "tuning": parent.get("tuning", {}),
            "lineage": (parent.get("lineage", []) + [parent["id"]])[-64:],
        }


def batch(pool, pop, seeds, stop):
    results = []
    for start in range(0, len(pop), pool._max_workers):
        if stop.is_set():
            break
        jobs = [(c, seeds) for c in pop[start : start + pool._max_workers]]
        results.extend(pool.map(assess, jobs))
    return results


def advance(r, pool, stop):
    pop, algorithm = population(r)
    # Keep training conditions in the lower half of the simulation seed space.
    seeds = [0, 1 + (r["seed"] + 100) % (2**31 - 1)]
    tests = {k: r[k] for k in ("tasks", "jumpHeight") if k in r}
    for item in pop:
        item.update(tests)
    results = batch(pool, pop, seeds, stop)
    if stop.is_set():
        return
    extra = feedback(r, algorithm, results)
    if extra:
        extra.update(tests)
        results.extend(batch(pool, [extra], seeds, stop))
    for c in results:
        archive(r["state"], c)
    r["generation"] += 1
    r["tested"] += len(results)
    r["generated"] = r.get("generated", 0) + sum(bool(c.get("limbs")) for c in results)
    r["retainedGraphs"] = len(
        {
            c["topology"]
            for c in r["state"]["archive"].values()
            if c["topology"] != "Rejected"
        }
    )
    r["candidates"] = sorted(shortlist(r["state"])[:12], key=score)
    best = r["candidates"][0]
    r["history"] = (
        r["history"] + [best["success"] if not best["violations"] else 0.0]
    )[-1000:]
    energy = best["wh"] if not best["violations"] else None
    r["energyHistory"] = (r.get("energyHistory", []) + [energy])[-1000:]
    r["message"] = "Screening · nominal and perturbed conditions"
    if best["violations"]:
        r["message"] = "No feasible candidate yet. " + best["reason"]


def finalize(r, pool, stop, deadline):
    if not r["candidates"]:
        r["message"] = "Budget exhausted before a generation completed"
        return
    pool_candidates = shortlist(r["state"])
    choices = copy.deepcopy(
        ([c for c in pool_candidates if not c["violations"]] or pool_candidates)[:8]
    )
    # Validation is separate from the archive to prevent training on holdouts.
    seeds = [2**31 + (5 * r["seed"] + i) % 2**31 for i in range(5)]
    for c in choices:
        if c.get("tasks"):
            c["holdout"] = True
        if c["spec"]["base"] == "tracks":
            c["spec"] = dict(c["spec"], belt=True)
    tested = []
    for i in range(0, len(choices), r["workers"]):
        if stop.is_set() or (tested and time.monotonic() >= deadline):
            break
        tested.extend(batch(pool, choices[i : i + r["workers"]], seeds, stop))
    r["candidates"] = sorted(tested, key=score)
    if not tested:
        return
    top = r["candidates"][0]
    if top.get("profiles"):
        passed = sum(p["passed"] for p in top["profiles"])
        r["message"] = (
            f"{len(tested)} designs · 5 unseen conditions per task. Best {passed}/{top['trials']} passes."
        )
        r["message"] += f" Nominal {top['nominalPasses']}/{len(top['profiles'])}."
        if passed < top["trials"]:
            r["message"] += " " + top["reason"]
    elif top["violations"] or top["score"] == 0:
        r["message"] = "No successful, feasible design. " + top["reason"]
    else:
        r["message"] = (
            f"{sum(c['trials'] == 5 for c in tested)} designs tested in five unseen conditions"
        )
