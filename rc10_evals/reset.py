"""Put the scene on its description, then accept it only if a measurement agrees."""

from __future__ import annotations

from rc10_evals.metrics import pose_errors, within_reset_tolerance
from rc10_evals.scene_poses import for_seed
from rc10_evals.types import ObjectPose, ResetVerification, unconfirmed_reset


class SceneReset:
    def __init__(self, measure, command=None):
        self.measure = measure
        self.command = command

    def prepare(self, seed: int) -> ResetVerification:
        if self.measure is None:
            return unconfirmed_reset("no measurement source")
        expected = for_seed(seed).poses
        try:
            before = {name: self.measure(name) for name in expected}
        except Exception as exc:
            return unconfirmed_reset(f"measurement failed before reset: {exc}")
        if any(pose is None for pose in before.values()):
            return self._result(False, "measurement missing before reset", False, expected, before)
        if self._matches(expected, before):
            return self._result(True, "scene already matched the description", False, expected, before)
        if self.command is None:
            return self._result(
                False, "scene differs and no reset commander is available", False, expected, before,
            )
        try:
            for name, pose in expected.items():
                self.command(name, pose)
        except Exception as exc:
            return unconfirmed_reset(f"reset command failed: {exc}")
        try:
            after = {name: self.measure(name) for name in expected}
        except Exception as exc:
            return unconfirmed_reset(f"measurement failed after reset: {exc}")
        if any(pose is None for pose in after.values()):
            return self._result(False, "measurement missing after reset command", True, expected, after)
        if not self._matches(expected, after):
            return self._result(
                False, "measured pose differs from the scene description", True, expected, after,
            )
        return self._result(True, "measured poses match the scene description", True, expected, after)

    def _matches(self, expected, measured) -> bool:
        position_error, orientation_error = pose_errors(expected, measured)
        return within_reset_tolerance(position_error, orientation_error)

    def _result(self, confirmed, reason, commanded, expected, measured) -> ResetVerification:
        position_error, orientation_error = pose_errors(expected, measured)
        return ResetVerification(confirmed, reason, commanded, position_error, orientation_error)


def confirm_pose_samples(seed: int, measured: dict[str, ObjectPose | None] | None) -> ResetVerification:
    """Recompute reset from raw poses. A boolean claim is not a measurement."""

    if not measured:
        return unconfirmed_reset("reset pose samples missing")
    expected = for_seed(seed).poses
    samples = {name: measured.get(name) for name in expected}
    position_error, orientation_error = pose_errors(expected, samples)
    confirmed = within_reset_tolerance(position_error, orientation_error)
    reason = "measured poses match the scene description" if confirmed else "measured pose differs from the scene description"
    return ResetVerification(confirmed, reason, False, position_error, orientation_error)


class PoseGuard:
    """Allows reset commands until seal(), then refuses them."""

    def __init__(self, command):
        self._command = command
        self.sealed = False
        self.refusals = 0

    def command_pose(self, name: str, pose: ObjectPose) -> None:
        if self.sealed:
            self.refusals += 1
            raise RuntimeError("teleport refused during scored trial")
        self._command(name, pose)

    def seal(self) -> None:
        self.sealed = True
