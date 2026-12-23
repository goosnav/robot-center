"""Per-limb descriptions shared by search, editor and parts list."""

from .spec import component


def structure(s):
    rows = []
    motor = component(s, "motor")["kg"] * s["conditions"]["massScale"]

    def add(kind, count, joints, distal):
        rows.append(
            {
                "kind": kind,
                "count": count,
                "joints": joints,
                "distalKg": distal * motor * count,
            }
        )

    if s.get("legGenome"):
        from . import morph_leg

        # A directly driven knee carries its motor at the end of the thigh.
        # Hip, roll and drum housings sit at the limb root.
        distal = int(morph_leg.count(s) > 1 and s["legGenome"]["route"] == "direct")
        add("Leg", s["legs"], morph_leg.describe(s), distal)
    if s.get("armGenome"):
        from . import morph_arm

        distal = sum(g["source"] < 0 and not g["remote"] for g in s["armGenome"][1:])
        add("Arm", s["arms"], morph_arm.describe(s), distal)
    return rows
