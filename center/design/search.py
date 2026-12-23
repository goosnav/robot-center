"""MAP-Elites over mechanism graphs with continuous CMA-ES refinements."""

import copy
import math
import time

import mujoco as mj
import numpy as np
from cmaes import CMA

from .engine import compile_design, simulate
from .engineering import report
from .graph import fingerprint, graph, original
from .scene import Scene
from .spec import BOUNDS, CATALOG, public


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
        c.update(mass=r["mass"], cost=r["cost"], violations=r["violations"])
        if r["violations"]:
            c["reason"] = r["violations"][0]
            return c
        results = []
        for seed in seeds:
            if seed:
                s, _, m = compile_design(spec, seed)
            q = simulate(s, m)
            results.append(q)
        n = len(results)
        k = sum(q["success"] for q in results)
        violations = sorted({v for q in results for v in q["report"]["violations"]})
        reason = next((q["reason"] for q in results if not q["success"]), "Completed")
        work = sum(q["wh"] for q in results)
        progress = np.mean(
            [
                q.get(
                    "shared",
                    min(
                        1.0,
                        q.get("jump" if s["task"] == "jump" else "distance", 0)
                        / s["distance"],
                    ),
                )
                for q in results
            ]
        )
        c.update(
            success=k / n,
            trials=n,
            score=confidence(n, k),
            wh=work / k if k else None,
            progress=float(progress),
            violations=violations,
            reason=violations[0] if violations else reason,
            outcomes=[
                {
                    key: r[key]
                    for key in [
                        "success",
                        "distance",
                        "reason",
                        "wh",
                        "heading",
                        "tilt",
                        "conditions",
                    ]
                }
                | {"seed": seed}
                for r, seed in zip(results, seeds)
            ],
        )
    except (ValueError, ArithmeticError, mj.FatalError, np.linalg.LinAlgError) as e:
        c.update(violations=[str(e)[:150]], reason=str(e)[:150])
    return c


def discrete(s, rng, index, mode):
    p = copy.deepcopy(s)

    def choose(items):
        return items[0] if index == 0 else items[int(rng.integers(len(items)))]

    def count(k, allowed):
        if k in s["ranges"] and k not in s["locks"]:
            a, b = s["ranges"][k]
            opts = [n for n in allowed if a <= n <= b]
            if not opts:
                raise ValueError(f"No compatible {k} count in range")
            return choose(opts)
        return s[k]

    p["arms"] = count("arms", range(3))
    p["legs"] = count("legs", (2, 4, 6, 8)) or choose((2, 4, 6, 8))
    p["motors"] = count("motors", range(1, 23))
    if s["base"] == "auto":
        opts = ["walker", "wheels", "tracks"]
        if p["task"] in ("reach", "pick"):
            opts.insert(0, "fixed")
        if mode == "novel" or s["task"] == "jump":
            opts = ["walker"]
        p["base"] = choose(opts)
    if p["base"] == "walker":
        if mode == "novel":
            p["linkage"] = "novel"
        elif s["linkage"] == "auto":
            opts = ["parallel", "crank", "fourbar", "klann", "jansen", "serial"]
            if mode == "both":
                opts += ["novel", "novel", "novel"]
            p["linkage"] = choose(opts)
        if p["motors"] == 0:
            n = p["legs"] * (2 if p["linkage"] == "serial" else 1)
            p["motors"] = p["arms"] * 3 + choose([2, *range(1, n + 1)])
        if p["linkage"] == "novel" and index:
            p["genes"] = rng.integers(0, 8, size=8).tolist()
    if p["armType"] == "auto":
        p["armType"] = choose(["serial", "parallel", "scara"])
    for group, items in CATALOG.items():
        if p[group] == "auto":
            p[group] = choose(list(items))
    return p


def bounds(s, p):
    keys = ["length", "width", "height", "ratio"]
    if p["base"] == "walker":
        keys += ["upper", "lower", "crank", "frequency", "phase", "amplitude"]
    if p["base"] in ("wheels", "tracks"):
        keys += ["radius"]
    if p["arms"]:
        keys += ["reach"]
    limits = {}
    for key in keys:
        if key in s["locks"]:
            continue
        v = s[key]
        lo, hi = BOUNDS[key]
        a, b = s["ranges"].get(
            key,
            (max(lo, v * 0.62), min(hi, v * 1.38)) if key != "phase" else (-0.55, 0.55),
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
            c["id"]: c for c in sorted(state.get("archive", {}).values(), key=rank)
        }.values()
    )
    healthy = [e for e in elites if not e["violations"]]
    parent = (
        (healthy or elites)[int(rng.integers(min(6, len(healthy or elites))))]
        if elites
        else None
    )
    pop = []

    def add(p, prior=""):
        lineage = (parent.get("lineage", []) + [prior])[-64:] if prior else []
        pop.append(
            {
                "id": f"{gen + 1}.{len(pop) + 1}",
                "spec": p,
                "parent": prior,
                "lineage": lineage,
            }
        )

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
            key = parent["topology"]
            ck = state.get("cma", {}).get(key)
            if ck and len(ck["_mean"]) == len(x) and ck["_g"] < 30:
                # Only the six changing numerical fields from the pinned optimizer.
                for k, v in ck.items():
                    setattr(opt, k, np.array(v) if isinstance(v, list) else v)
            samples = [opt.ask() for _ in range(8)]
            for point in samples:
                add(fill(copy.deepcopy(p), limits, point), parent["id"])
            return pop, ("cma", key, opt, samples)
    for i in range(8):
        index = gen * 8 + i
        p = discrete(spec, rng, index, r["discovery"])
        prior = ""
        if (
            parent
            and parent["spec"]["linkage"] == "novel"
            and i % 2
            and p["base"] == "walker"
        ):
            p["linkage"] = "novel"
            prior = parent["id"]
            split = int(rng.integers(1, 8))
            p["genes"][:split] = parent["spec"]["genes"][:split]
            p["genes"][int(rng.integers(8))] = int(rng.integers(8))
        limits = bounds(spec, p)
        x = [(p[k] - a) / (b - a) for k, (a, b) in limits.items()]
        if index:
            x = np.array(x) + rng.normal(0, 0.14, len(x))
        add(fill(p, limits, x), prior)
    return pop, None


def score(c):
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
    group = c["topology"] + ":" + str(round(3 * max(0, c["progress"])))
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
    items = sorted({c["id"]: c for c in state["archive"].values()}.values(), key=rank)
    seen = set()
    heads = []
    for c in items:
        if c["topology"] not in seen:
            seen.add(c["topology"])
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
    seeds = [0, r["seed"] + 101]
    results = batch(pool, pop, seeds, stop)
    if stop.is_set():
        return
    extra = feedback(r, algorithm, results)
    if extra:
        results.extend(batch(pool, [extra], seeds, stop))
    for c in results:
        archive(r["state"], c)
    r["generation"] += 1
    r["tested"] += len(results)
    r["candidates"] = sorted(shortlist(r["state"])[:12], key=rank)
    best = r["candidates"][0]
    r["history"] = (
        r["history"] + [best["success"] if not best["violations"] else 0.0]
    )[-1000:]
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
    seeds = [r["seed"] + 100003 + i for i in range(5)]
    for c in choices:
        if c["spec"]["base"] == "tracks":
            c["spec"] = dict(c["spec"], belt=True)
    tested = []
    for i in range(0, len(choices), r["workers"]):
        if stop.is_set() or (tested and time.monotonic() >= deadline):
            break
        tested.extend(batch(pool, choices[i : i + r["workers"]], seeds, stop))
    r["candidates"] = sorted(tested, key=rank)
    if not tested:
        return
    top = r["candidates"][0]
    if top["violations"] or top["score"] == 0:
        r["message"] = "No successful, feasible design. " + top["reason"]
    else:
        r["message"] = (
            f"{sum(c['trials'] == 5 for c in tested)} designs tested in five unseen conditions"
        )
