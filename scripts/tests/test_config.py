import pytest

from config import PlacementConfig, SensorConfig, from_dict, parse_config
from utils.cone import ConeType


def test_defaults():
    cfg = parse_config([])
    assert cfg.sensor == SensorConfig()
    assert cfg.placement.algorithm == "uniform_annulus"
    assert cfg.placement.cone_types == tuple(ConeType)


def test_cli_flags_override_defaults():
    cfg = parse_config(["--sensor-height", "0.8", "--cones", "7", "--placement", "grid", "--frames", "3"])
    assert cfg.sensor.height == 0.8
    assert cfg.placement.num_cones == 7
    assert cfg.placement.algorithm == "grid"
    assert cfg.frames == 3


def test_toml_then_cli_override(tmp_path):
    f = tmp_path / "run.toml"
    f.write_text('seed = 5\n[sensor]\nheight = 2.0\n[placement]\nnum_cones = 10\ncone_types = ["SMALL_BLUE"]\n')
    cfg = parse_config(["--config", str(f), "--cones", "20"])
    assert cfg.seed == 5
    assert cfg.sensor.height == 2.0
    assert cfg.placement.num_cones == 20  # CLI wins
    assert cfg.placement.cone_types == (ConeType.SMALL_BLUE,)


def test_placement_params_are_typed():
    cfg = parse_config(["--placement-param", "rows=3", "--placement-param", "spacing=1.5", "--placement-param", "mode=zig"])
    assert cfg.placement.params == {"rows": 3, "spacing": 1.5, "mode": "zig"}


def test_placement_param_needs_key_value():
    with pytest.raises(SystemExit):
        parse_config(["--placement-param", "oops"])


@pytest.mark.parametrize("bad", [
    lambda: SensorConfig(height=0),
    lambda: SensorConfig(height=-1),
    lambda: SensorConfig(pitch_deg=46),
    lambda: SensorConfig(pitch_deg=-90),
    lambda: PlacementConfig(num_cones=-1),
    lambda: PlacementConfig(radius=5, min_radius=5),
    lambda: PlacementConfig(min_gap=-0.1),
    lambda: PlacementConfig(cone_types=()),
])
def test_validation(bad):
    with pytest.raises(ValueError):
        bad()


def test_unknown_keys_rejected():
    with pytest.raises(ValueError, match="unknown config keys"):
        from_dict({"nope": 1})
    with pytest.raises(ValueError, match="unknown SensorConfig keys"):
        from_dict({"sensor": {"hieght": 1}})


def test_unknown_cone_type_name_rejected():
    with pytest.raises(KeyError):
        from_dict({"placement": {"cone_types": ["PURPLE"]}})


def test_ground_material_defaults_to_asphalt_and_can_be_changed():
    assert (parse_config([]).ground_base, parse_config([]).ground_coating) == ("asphalt", "none")
    cfg = parse_config(["--ground-base", "concrete", "--ground-coating", "paint"])
    assert (cfg.ground_base, cfg.ground_coating) == ("concrete", "paint")
    assert parse_config(["--ground-base", "none"]).ground_base == "none"  # the old, nearly invisible ground


@pytest.mark.parametrize("flags", [["--ground-base", "asphalte"], ["--ground-coating", "glossy"]])
def test_unknown_ground_material_is_rejected(flags):
    with pytest.raises(ValueError, match="unknown ground_"):
        parse_config(flags)


def test_sensor_pitch_defaults_to_level_and_is_settable():
    assert parse_config([]).sensor.pitch_deg == 0.0
    assert parse_config(["--sensor-pitch", "-1.5"]).sensor.pitch_deg == -1.5


def test_saved_config_round_trips_a_fixed_layout(tmp_path):
    import json
    from config import to_dict
    d = {"sensor": {"height": 0.9, "pitch_deg": -1.0},
         "placement": {"algorithm": "fixed", "params": {"cones": [{"type": "SMALL_BLUE", "x": 5.0, "y": 1.0}]}}}
    cfg = from_dict(d)
    f = tmp_path / "metadata.json"
    f.write_text(json.dumps({"config": to_dict(cfg)}))  # what a run writes and --config reads back
    assert parse_config(["--config", str(f)]) == cfg


def test_shipped_configs_parse_and_place():
    """Every scene config in configs/ is valid and its layout can be placed."""
    import numpy as np
    from config import REPO_ROOT
    from scene.placement import get_strategy
    files = sorted((REPO_ROOT / "configs").glob("*.toml"))
    assert files
    for f in files:
        cfg = parse_config(["--config", str(f)])
        assert get_strategy(cfg.placement.algorithm).place(np.random.default_rng(0), cfg.placement), f.name
