"""Public trial list. Reset poses are not on this object."""

from __future__ import annotations

from dataclasses import dataclass


SCENE_ID = "bin-transfer"
TASK = "Transfer the named object into the container."
_ROWS = (
    (1, "cube_red"),
    (2, "cube_green"),
    (3, "cube_blue"),
    (4, "cube_red"),
    (5, "cube_red"),
)


@dataclass(frozen=True)
class TrialSlot:
    trial_id: str
    scene_id: str
    seed: int
    object_id: str
    task: str


def trials() -> tuple[TrialSlot, ...]:
    return tuple(
        TrialSlot(
            trial_id=f"{SCENE_ID}-seed-{seed}",
            scene_id=SCENE_ID,
            seed=seed,
            object_id=object_id,
            task=TASK,
        )
        for seed, object_id in _ROWS
    )


def executor_view(slot: TrialSlot) -> dict:
    """What an executor may see. Initial poses are not included."""

    return {
        "trial_id": slot.trial_id,
        "scene_id": slot.scene_id,
        "seed": slot.seed,
        "object_id": slot.object_id,
        "task": slot.task,
    }
