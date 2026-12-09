import numpy as np
import pytest

from config import PlacementConfig
from scene.placement import available, get_strategy, register
from scene.placement import base
from utils.cone import Cone, ConeType


# Strategies that draw their layout from the rng and the config; "fixed" reads it from the config instead.
RANDOMIZED = [n for n in available() if getattr(base.REGISTRY[n], "randomized", True)]


def layout(name, seed=0, **kw):
    cfg = PlacementConfig(algorithm=name, **kw)
    return cfg, get_strategy(name).place(np.random.default_rng(seed), cfg)


@pytest.mark.parametrize("name", RANDOMIZED)
def test_every_strategy_honours_the_config(name):
    cfg, cones = layout(name, num_cones=40, radius=30.0, min_radius=3.0, min_gap=1.0)
    xy = np.array([[c.x, c.y] for c in cones])
    r = np.linalg.norm(xy, axis=1)

    assert len(cones) == 40
    assert all(isinstance(c, Cone) for c in cones)
    assert r.min() >= 3.0 and r.max() <= 30.0
    d = np.linalg.norm(xy[:, None] - xy[None], axis=2) + np.eye(len(xy)) * 1e9
    assert d.min() >= 1.0


@pytest.mark.parametrize("name", RANDOMIZED)
def test_every_strategy_is_deterministic(name):
    assert layout(name, seed=3, num_cones=15)[1] == layout(name, seed=3, num_cones=15)[1]
    assert layout(name, seed=3, num_cones=15)[1] != layout(name, seed=4, num_cones=15)[1]


@pytest.mark.parametrize("name", RANDOMIZED)
def test_every_strategy_only_uses_allowed_types(name):
    _, cones = layout(name, num_cones=30, cone_types=(ConeType.SMALL_BLUE, ConeType.BIG_ORANGE))
    assert {c.type for c in cones} <= {ConeType.SMALL_BLUE, ConeType.BIG_ORANGE}


def test_uniform_annulus_registered_by_default():
    assert "uniform_annulus" in available()


def test_uniform_annulus_impossible_layout_raises():
    with pytest.raises(RuntimeError, match="cannot fit"):
        layout("uniform_annulus", num_cones=500, radius=3.0, min_radius=2.0, min_gap=2.0)


def test_unknown_strategy_lists_available():
    with pytest.raises(KeyError, match="uniform_annulus"):
        get_strategy("nope")


def test_new_strategy_can_be_added_and_switched_to(monkeypatch):
    monkeypatch.setattr(base, "REGISTRY", dict(base.REGISTRY))

    @register("line")
    class Line:
        def place(self, rng, cfg):
            return [Cone(cfg.cone_types[0], float(i), 0.0, 0.0) for i in range(cfg.num_cones)]

    cfg, cones = layout("line", num_cones=3)
    assert [c.x for c in cones] == [0.0, 1.0, 2.0]
    assert "line" in available()


def test_duplicate_registration_rejected(monkeypatch):
    monkeypatch.setattr(base, "REGISTRY", dict(base.REGISTRY))
    with pytest.raises(ValueError, match="already registered"):
        register("uniform_annulus")(object)


# --- fixed -----------------------------------------------------------------

def fixed(cones, **kw):
    return layout("fixed", params={"cones": cones}, **kw)[1]


def test_fixed_places_the_listed_cones_in_every_frame():
    entries = [{"type": "SMALL_YELLOW", "x": 5.0, "y": -0.24}, {"type": "BIG_ORANGE", "x": 3, "y": 1, "yaw_deg": 30}]
    cones = fixed(entries)
    assert cones == [Cone(ConeType.SMALL_YELLOW, 5.0, -0.24, 0.0, 0.0), Cone(ConeType.BIG_ORANGE, 3.0, 1.0, 0.0, 30.0)]
    assert fixed(entries, seed=1) == fixed(entries, seed=2)  # the rng does not matter


def test_fixed_ignores_the_random_placement_settings():
    cones = fixed([{"type": "SMALL_BLUE", "x": 0.5, "y": 0.0}, {"type": "SMALL_BLUE", "x": 0.6, "y": 0.0}],
                  num_cones=50, min_radius=2.0, min_gap=1.0, cone_types=(ConeType.BIG_ORANGE,))
    assert len(cones) == 2


def test_fixed_reads_a_toml_config(tmp_path):
    from config import parse_config
    f = tmp_path / "scene.toml"
    f.write_text('[placement]\nalgorithm = "fixed"\nradius = 20.0\n'
                 '[[placement.params.cones]]\ntype = "SMALL_BLUE"\nx = 5.0\ny = 1.0\n'
                 '[[placement.params.cones]]\ntype = "SMALL_YELLOW"\nx = 6.8\ny = 0.5\n')
    cfg = parse_config(["--config", str(f)])
    cones = get_strategy(cfg.placement.algorithm).place(np.random.default_rng(0), cfg.placement)
    assert [(c.type, c.x, c.y) for c in cones] == [(ConeType.SMALL_BLUE, 5.0, 1.0), (ConeType.SMALL_YELLOW, 6.8, 0.5)]


@pytest.mark.parametrize("params, match", [
    ({}, "needs a list of cones"),
    ({"cones": "SMALL_BLUE"}, "needs a list of cones"),
    ({"cones": [["SMALL_BLUE", 1, 2]]}, "expected a table"),
    ({"cones": [{"type": "SMALL_BLUE", "x": 1}]}, r"missing keys \['y'\]"),
    ({"cones": [{"type": "SMALL_BLUE", "x": 1, "y": 2, "colour": "blue"}]}, r"unknown keys \['colour'\]"),
    ({"cones": [{"type": "PURPLE", "x": 1, "y": 2}]}, "unknown cone type 'PURPLE'"),
    ({"cones": [{"type": "SMALL_BLUE", "x": 30, "y": 0}]}, r"cones\[0\]: 30.00 m .* outside placement.radius"),
])
def test_fixed_rejects_bad_layouts(params, match):
    with pytest.raises(ValueError, match=match):
        layout("fixed", params=params, radius=20.0)
