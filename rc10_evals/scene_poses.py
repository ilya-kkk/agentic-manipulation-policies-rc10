"""Initial poses for reset. Importers of this module are the evaluator only."""

from __future__ import annotations

from dataclasses import dataclass

from rc10_evals.thresholds import model_boxes, rpy_to_xyzw
from rc10_evals.types import ObjectPose


CUBES = ("cube_red", "cube_green", "cube_blue")
# Two extra table positions for seeds 4 and 5. They are part of the five
# fixed starts, not a second task. Tests check they sit on the table and
# outside the bin.
_EXTRA_XY = {
    4: (0.48, -0.34),
    5: (0.90, -0.12),
}
_TARGETS = (
    (1, "cube_red"),
    (2, "cube_green"),
    (3, "cube_blue"),
    (4, "cube_red"),
    (5, "cube_red"),
)


@dataclass(frozen=True)
class InitialCondition:
    seed: int
    object_id: str
    poses: dict[str, ObjectPose]


def _nominal_poses() -> dict[str, ObjectPose]:
    models = model_boxes()
    poses = {}
    for name in CUBES:
        pose = models[name]["pose"]
        poses[name] = ObjectPose(
            position=(pose[0], pose[1], pose[2]),
            orientation=rpy_to_xyzw(pose[3], pose[4], pose[5]),
        )
    return poses


def conditions() -> tuple[InitialCondition, ...]:
    nominal = _nominal_poses()
    red = nominal["cube_red"]
    rows = []
    for seed, object_id in _TARGETS:
        poses = dict(nominal)
        if seed in _EXTRA_XY:
            x, y = _EXTRA_XY[seed]
            poses["cube_red"] = ObjectPose((x, y, red.position[2]), red.orientation)
        rows.append(InitialCondition(seed, object_id, poses))
    return tuple(rows)


def for_seed(seed: int) -> InitialCondition:
    for condition in conditions():
        if condition.seed == seed:
            return condition
    raise KeyError(seed)
