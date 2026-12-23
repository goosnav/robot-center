"""Repeat each task on identical hardware and common random conditions."""

from .effector import motors as tool_drives
from .spec import BOUNDS
from .starts import ALL_STARTS

LOCOMOTION = ("walk", "turn", "run", "jump")
TARGETS = ("reach", "far", "high")


def menu(s):
    if s["task"] == "reach":
        return TARGETS
    if s["task"] in (*LOCOMOTION, "travel"):
        if s["base"] == "walker" or s["task"] in ("walk", "run", "jump"):
            return (*LOCOMOTION, "travel")
        return ("travel", "turn")
    return (s["task"],)


def plan(s, body):
    options = menu(s)
    default = [
        key
        for key in options
        if key != "travel" or len(options) == 2 or s["task"] == "travel"
    ]
    tasks = body.get("tasks", default)
    if (
        not isinstance(tasks, list)
        or not 1 <= len(tasks) <= len(options)
        or any(t not in options for t in tasks)
        or len(set(tasks)) != len(tasks)
    ):
        raise ValueError("Choose one or more compatible, distinct task tests")
    jump = body.get("jumpHeight", s["distance"] if s["task"] == "jump" else 0.00635)
    if type(jump) not in (int, float) or not 0.005 <= jump <= 20:
        raise ValueError("Set a jump target between 0.005 and 20 m")
    if ("far" in tasks and s["distance"] > 19.99) or (
        "high" in tasks and s["reachZ"] > 1.49
    ):
        raise ValueError("Leave room for 10 mm offsets in the reach tests")
    return {"tasks": tasks, "jumpHeight": jump}


def settings(s, key, jump):
    """Offset the evolved gait relative to its timing seed, never change gearing."""
    if key in TARGETS:
        return {
            "task": "reach",
            "distance": s["distance"] + 0.01 * (key == "far"),
            "reachZ": s["reachZ"] + 0.01 * (key == "high"),
        }
    if key == "jump":
        return {"task": key, "distance": jump}
    out = {"task": key, "distance": 0.12 if s["task"] == "jump" else s["distance"]}
    if key not in ("walk", "run", "turn") or s["base"] != "walker":
        return out
    family = "rrr" if s["linkage"] == "morph" else s["linkage"]
    if family not in ALL_STARTS:
        return out
    if (
        s["linkage"] == "morph"
        and s["legs"] == 4
        and s["motors"] == 2
        and s["task"] != "run"
    ):
        # Each side shares a shaft. Scale hip input around a walking
        # cadence, while honoring explicit bounds on all control variables.
        if key in ("turn", "run"):
            cadence, stride, phase = (
                (4.74, 0.0208, -0.025) if key == "turn" else (3.0, 0.0377, -0.013)
            )
            for k, value in (
                ("frequency", s["frequency"] * cadence / 2.484),
                ("stride", s["stride"] * stride / 0.02976),
                ("phase", s["phase"] + phase),
            ):
                if k not in s["locks"]:
                    lo, hi = s["ranges"].get(k, BOUNDS[k])
                    out[k] = min(hi, max(lo, value))
        return out
    timing = ALL_STARTS[family]
    before = "run" if s["task"] == "run" else "walk"
    after = "run" if key == "run" else "walk"
    if before == after:
        return out
    n = "2" if s["legs"] == 2 else "4"
    reference = timing[after][n]
    if s["linkage"] == "morph" and n == "4":
        drives = s["motors"] - s["arms"] * (s["armMotors"] + tool_drives(s["effector"]))
        if drives < 2 * s["legs"]:
            # A passive knee is excited by hip cadence. Reuse the evolved
            # cadence and require actual flight evidence for the run trial.
            return out
        if after == "run":
            reference = dict(
                reference, frequency=4.36, duty=0.46, stride=0.034, lift=0.010
            )
    for k in ("frequency", "stride", "lift", "duty", "amplitude"):
        if k in s["locks"] or k not in timing[after][n] or k not in timing[before][n]:
            continue
        lo, hi = s["ranges"].get(k, BOUNDS[k])
        out[k] = min(hi, max(lo, s[k] * reference[k] / timing[before][n][k]))
    return out


def evaluate(c, seeds, assess, confidence):
    # Resolve count and component choices ONCE. Some auto layouts depend on task.
    from .spec import public, resolve

    try:
        base = public(resolve(c["spec"]))
    except ValueError as exc:
        c.update(violations=[str(exc)], reason=str(exc))
        return c
    # Keep nominal separate from fresh seeds. Re-test it on the exact
    # finalist because validation can swap the track approximation for belts.
    final = c.get("holdout", False)
    conditions = [0, *seeds] if final else seeds
    profiles = []
    outcomes = []
    work = 0.0
    for task in c["tasks"]:
        params = settings(base, task, c["jumpHeight"])
        for key, mult in c.get("tuning", {}).get(task, {}).items():
            if key in base["locks"]:
                continue
            lo, hi = base["ranges"].get(key, BOUNDS[key])
            params[key] = min(hi, max(lo, params.get(key, base[key]) * mult))
        result = assess(
            ({"id": c["id"], "spec": {**base, **params}, "_suite": True}, conditions)
        )
        if not profiles:
            c.update(
                spec=base,
                mass=result["mass"],
                cost=result["cost"],
                topology=result["topology"],
                limbs=result.get("limbs", []),
            )
        if not result["trials"]:
            # Structural rejection precedes dynamic screening. No invented trials.
            c.update(
                violations=result["violations"],
                reason=result["reason"],
                profiles=[],
                outcomes=[],
            )
            return c
        passed = 0
        nominal = None
        for trial in result["outcomes"]:
            if trial["reason"] == "Unstable simulation":
                c["violations"] = ["Unstable simulation"]
            if trial["limits"]:
                trial.update(success=False, reason=trial["limits"][0])
            if final and trial["seed"] == 0:
                nominal = trial
                continue
            passed += int(trial["success"])
            work += trial["wh"]
            outcomes.append(dict(trial, task=task))
        profiles.append(
            {
                "task": task,
                "settings": params,
                "passed": passed,
                **(
                    {"nominal": nominal["success"], "nominalReason": nominal["reason"]}
                    if nominal is not None
                    else {}
                ),
                "trials": len(seeds),
                "reason": next(
                    (
                        v["reason"]
                        for v in result["outcomes"]
                        if not v["success"] and (not final or v["seed"] != 0)
                    ),
                    "Completed",
                ),
                "progress": float(max(0, min(result["progress"], 1))),
            }
        )
    n = len(outcomes)
    k = sum(p["passed"] for p in profiles)
    worst = min(p["passed"] for p in profiles)
    # A balanced machine wins ties. Each task gets its own Wilson bound,
    # since outcomes on the same seed are not independent across tasks.
    if final:
        c["nominalPasses"] = sum(p["nominal"] for p in profiles)
        c["combinedWorst"] = min(p["passed"] + p["nominal"] for p in profiles) / (
            len(seeds) + 1
        )
        c["combinedSuccess"] = (k + c["nominalPasses"]) / (n + len(profiles))
    lower = [confidence(len(seeds), p["passed"]) for p in profiles]
    c.update(
        profiles=profiles,
        outcomes=outcomes,
        trials=n,
        success=k / n,
        worst=worst / len(seeds),
        score=sum(lower) / len(lower),
        progress=sum(p["progress"] for p in profiles) / len(profiles),
        wh=work / k if k else None,
        reason=next(
            (
                p["task"].capitalize() + " · " + p["reason"]
                for p in profiles
                if p["passed"] < p["trials"]
            ),
            "Completed",
        ),
    )
    return c
