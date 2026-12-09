import json
import math
from pathlib import Path

from scene.cone_assets import CONE_NAMES, ConeSizes
from utils.cone import Cone
from utils.frame import Frame

FRAME_DESCRIPTION = ("sensor: x forward (boresight), y left, z up, origin at the sensor, the frame the points are in. "
                     "Box centres are in this frame. Boxes stand upright on the ground: yaw_deg turns them about the "
                     "vertical, and with sensor_pitch_deg != 0 their vertical axis is tilted by that angle about y "
                     "in the sensor frame.")


def make_label(cone: Cone, size, sensor_height: float, sensor_pitch_deg: float = 0.0):
    """Box label for one cone. cone.x/y are relative to the sensor, cone.z is the base height above the ground.

    The centre is first taken in the level frame at the sensor, then rotated into the pitched sensor frame
    (positive pitch tilts the boresight down, so a cone ahead and below moves towards the boresight).
    """
    x, y, z = float(cone.x), float(cone.y), float(cone.z) + size[2] / 2 - sensor_height
    p = math.radians(sensor_pitch_deg)
    c, s = math.cos(p), math.sin(p)
    return {
        "type": CONE_NAMES[cone.type],
        "center": [c * x - s * z, y, s * x + c * z],
        "size": [float(v) for v in size],
        "yaw_deg": float(cone.yaw_deg),
    }


def save_labels(path, frame: Frame, cone_sizes: ConeSizes):
    boxes = [make_label(c, cone_sizes[c.type], frame.sensor_height, frame.sensor_pitch_deg) for c in frame.cones]
    doc = {"seed": frame.seed, "frame_index": frame.idx, "frame": FRAME_DESCRIPTION,
           "sensor_height": frame.sensor_height, "sensor_pitch_deg": frame.sensor_pitch_deg, "boxes": boxes}
    Path(path).write_text(json.dumps(doc, indent=1))
    return boxes
