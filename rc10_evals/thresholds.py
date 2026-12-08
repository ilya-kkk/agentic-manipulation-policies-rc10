"""Scene geometry and pass thresholds.

Container bounds come from the bin models in the workcell. The numeric
tolerances below are fixed before any trial; they are not revised after a run.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path


SDF_PATH = Path(__file__).resolve().parents[1] / "src/rc10_simulation/worlds/workcell.sdf"

# A corner this far outside the inner bin still counts as inside. Chosen as
# 5 mm of pose-settling tolerance, before any scored trial.
MAX_OUTSIDE_M = 0.005
# The transfer-phase scorer's predeclared band for the 40 mm cube in the PGC.
# The retired 55 mm upper limit erroneously included a fully open PGC (51.7 mm).
PINCH_GAP_MIN_M = 0.032
PINCH_GAP_MAX_M = 0.046
# Reset must be this close to the scene description before a trial may start.
RESET_POSITION_TOLERANCE_M = 0.01
RESET_ORIENTATION_TOLERANCE_RAD = 0.15


@dataclass(frozen=True)
class SceneGeometry:
    container_lo: tuple[float, float, float]
    container_hi: tuple[float, float, float]
    cube_size_m: float
    max_outside_m: float
    still_held_tcp_distance_m: float
    pinch_gap_min_m: float
    pinch_gap_max_m: float
    reset_position_tolerance_m: float
    reset_orientation_tolerance_rad: float

    def thresholds(self) -> dict:
        return {
            "max_outside_m": self.max_outside_m,
            "still_held_tcp_distance_m": self.still_held_tcp_distance_m,
            "pinch_gap_min_m": self.pinch_gap_min_m,
            "pinch_gap_max_m": self.pinch_gap_max_m,
            "reset_position_tolerance_m": self.reset_position_tolerance_m,
            "reset_orientation_tolerance_rad": self.reset_orientation_tolerance_rad,
            "container_lo_m": self.container_lo,
            "container_hi_m": self.container_hi,
            "cube_size_m": self.cube_size_m,
            "success_rule": (
                "every corner of the cube is inside the bin inner volume "
                "within max_outside_m, and the finger-gap measurement is not still_held"
            ),
        }


def rpy_to_xyzw(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    half_roll, half_pitch, half_yaw = roll * 0.5, pitch * 0.5, yaw * 0.5
    cr, sr = math.cos(half_roll), math.sin(half_roll)
    cp, sp = math.cos(half_pitch), math.sin(half_pitch)
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def model_boxes(path: Path = SDF_PATH) -> dict[str, dict]:
    root = ET.parse(path).getroot()
    models = {}
    for model in root.findall("./world/model"):
        pose_text = model.findtext("pose")
        size_text = model.findtext("./link/collision/geometry/box/size")
        if not pose_text or not size_text:
            continue
        pose = tuple(float(part) for part in pose_text.split())
        size = tuple(float(part) for part in size_text.split())
        models[model.get("name")] = {"pose": pose, "size": size}
    return models


def _inner_face(models: dict, name: str, axis: int, inward: float) -> float:
    model = models[name]
    return model["pose"][axis] + inward * model["size"][axis] / 2


def container_bounds(models: dict | None = None) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    models = models if models is not None else model_boxes()
    floor = models["bin_bottom"]["pose"][2] + models["bin_bottom"]["size"][2] / 2
    rim = models["bin_north"]["pose"][2] + models["bin_north"]["size"][2] / 2
    low = (
        _inner_face(models, "bin_west", 0, 1),
        _inner_face(models, "bin_south", 1, 1),
        floor,
    )
    high = (
        _inner_face(models, "bin_east", 0, -1),
        _inner_face(models, "bin_north", 1, -1),
        rim,
    )
    return low, high


def geometry(path: Path = SDF_PATH) -> SceneGeometry:
    models = model_boxes(path)
    low, high = container_bounds(models)
    cube = models["cube_red"]["size"]
    if cube[0] != cube[1] or cube[1] != cube[2]:
        raise ValueError(f"cube_red is not a cube: {cube}")
    return SceneGeometry(
        container_lo=low,
        container_hi=high,
        cube_size_m=cube[0],
        max_outside_m=MAX_OUTSIDE_M,
        still_held_tcp_distance_m=cube[0],
        pinch_gap_min_m=PINCH_GAP_MIN_M,
        pinch_gap_max_m=PINCH_GAP_MAX_M,
        reset_position_tolerance_m=RESET_POSITION_TOLERANCE_M,
        reset_orientation_tolerance_rad=RESET_ORIENTATION_TOLERANCE_RAD,
    )
