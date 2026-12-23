"""Electronics packaging must respect wall and collision allowances."""

import numpy as np
import pytest

from center.design.packing import AXES, layout
from center.design.spec import DEFAULTS, component


@pytest.mark.parametrize("sbc", ["potato", "zero", "mcu"])
@pytest.mark.parametrize("power", ["2s", "3s", "mini", "plug"])
def test_all_electronics_presets_fit(sbc, power):
    s = DEFAULTS | {"sbc": sbc, "power": power}
    best = layout(s)
    assert best["fits"]
    inner = np.array([s[k] for k in AXES]) - 2 * (
        component(s, "material")["wall"] + best["clearance"]
    )
    for candidate in [best, *best["alternatives"]]:
        parts = candidate["boxes"]
        assert [p["name"] for p in parts] == ["sbc", "power"]
        size = np.array([p["size"] for p in parts])
        center = np.array([p["center"] for p in parts])
        for box in parts:
            part = component(s, box["name"])
            assert box["kg"] == part["kg"]
            assert sorted(box["size"]) == sorted(part[k] for k in AXES)
        assert (2 * abs(center) + size <= inner + 1e-10).all()
        separation = abs(center[1] - center[0]) - size.sum(axis=0) / 2
        assert separation[AXES.index(candidate["split"])] >= best["gap"] - 1e-10
        com = np.average(center, axis=0, weights=[p["kg"] for p in parts])
        np.testing.assert_allclose(candidate["com"], com, atol=1e-10)
        assert np.linalg.norm(com[:2]) >= np.linalg.norm(best["com"][:2]) - 1e-10


def test_narrow_enclosure_needs_stacking_and_heavy_package_low():
    spec = DEFAULTS | {"width": 0.065, "length": 0.094}
    best = layout(spec)
    assert best["fits"] and best["split"] == "height"
    board, battery = best["boxes"]
    assert battery["center"][2] < board["center"][2]
    assert best["alternatives"]


@pytest.mark.parametrize("units", ["in", "mm"])
def test_recommendation_fixes_collision(units):
    spec = DEFAULTS | {"width": 0.065, "length": 0.094, "height": 0.04, "units": units}
    best = layout(spec)
    assert not best["fits"] and not best["boxes"]
    assert f" {units} " in best["reason"]
    resized = spec | dict(zip(AXES, best["required"], strict=True))
    assert layout(resized)["fits"]


def test_component_and_wall_overrides_affect_feasibility():
    assert layout(DEFAULTS)["fits"]
    for kind, values in (("material", {"wall": 0.02}), ("sbc", {"length": 0.4})):
        assert not layout(DEFAULTS | {"overrides": {kind: values}})["fits"]
