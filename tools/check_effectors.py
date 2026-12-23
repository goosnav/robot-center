"""Re-run the tool comparison and wrist positioning matrix on this machine."""

from itertools import product

from center.design.effector import PRESETS, fingers, tcp
from center.design.effector_api import shortlist
from center.design.engine import trial


def main():
    worst = 0.0
    passed = total = 0
    for kind, e in PRESETS.items():
        result = shortlist(e)
        print(
            kind, result["feasible"], "of", result["tried"], "screened geometries fit"
        )
        for option in result["options"]:
            report = option["report"]
            outcome = (
                f"{option['passed']}/{len(option['runs'])} transfers"
                if fingers(e)
                else "axial estimate only"
            )
            print(f"  {option['label']} · {report['kg'] * 1000:.2f} g · {outcome}")
        for (arm, axes), seed in product(
            [("serial", 4), ("serial", 5), ("serial", 6), ("parallel", 6)], range(5)
        ):
            shift = tcp(e) - 0.0225 * 0.19 if arm == "parallel" else 0
            case = {
                "base": "fixed",
                "task": "reach",
                "arms": 1,
                "armType": arm,
                "armMotors": axes,
                "reach": 0.19,
                "payload": 0.04,
                "distance": 0.12 + shift,
                "targetSpread": 0.003,
                "effector": e,
            }
            r = trial(case, seed=seed)
            worst = max(worst, r["error"])
            total += 1
            if r["success"] and not r["report"]["violations"]:
                passed += 1
            else:
                print(kind, arm, axes, seed, r["error"], r["report"]["violations"])
    print(
        f"Wrist positioning · {passed}/{total} passed · largest error {worst * 1000:.3f} mm"
    )
    if passed != total:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
