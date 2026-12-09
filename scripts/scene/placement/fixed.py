"""Cones at positions given in the config, the same in every frame: to rebuild a real scene, e.g. a recording that
the simulation is compared against."""

import numpy as np

from config import PlacementConfig
from scene.placement.base import register
from utils.cone import Cone, ConeType

REQUIRED_KEYS = {"type", "x", "y"}
OPTIONAL_KEYS = {"yaw_deg"}


def parse_layout(cfg: PlacementConfig) -> list[Cone]:
    """The cones listed in cfg.params["cones"], checked. Raises ValueError with the offending entry."""
    entries = cfg.params.get("cones")
    if not isinstance(entries, list):
        raise ValueError('placement "fixed" needs a list of cones in placement.params.cones')
    cones = []
    for i, e in enumerate(entries):
        where = f"placement.params.cones[{i}]"
        if not isinstance(e, dict):
            raise ValueError(f"{where}: expected a table with type, x, y, got {e!r}")
        missing, unknown = REQUIRED_KEYS - set(e), set(e) - REQUIRED_KEYS - OPTIONAL_KEYS
        if missing or unknown:
            raise ValueError(f"{where}: missing keys {sorted(missing)}, unknown keys {sorted(unknown)}")
        try:
            cone_type = ConeType[e["type"]]
        except KeyError:
            raise ValueError(f"{where}: unknown cone type {e['type']!r}; known: {[t.name for t in ConeType]}") from None
        x, y, yaw = float(e["x"]), float(e["y"]), float(e.get("yaw_deg", 0.0))
        r = float(np.hypot(x, y))
        if r > cfg.radius:
            raise ValueError(f"{where}: {r:.2f} m from the sensor, outside placement.radius = {cfg.radius} m "
                             "(the ground slab is sized from it): raise the radius")
        cones.append(Cone(cone_type, x, y, 0.0, yaw))
    return cones


@register("fixed")
class FixedLayout:
    """The same cones in every frame, read from the config:

        [placement]
        algorithm = "fixed"
        radius = 20.0

        [[placement.params.cones]]
        type = "SMALL_YELLOW"   # a ConeType name
        x = 5.03                # m, relative to the sensor: x forward, y left (sensor yaw applied, pitch not)
        y = -0.24
        yaw_deg = 0.0           # optional

    Of the rest of the placement config only radius is used: every cone must lie within it, because the ground slab
    is sized from it. num_cones, min_radius, min_gap and cone_types do not apply, and the rng is not used.
    """

    randomized = False  # the generic placement tests (count, spacing, seeds) do not apply

    def place(self, rng: np.random.Generator, cfg: PlacementConfig) -> list[Cone]:
        return parse_layout(cfg)
