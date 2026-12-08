"""Gazebo pose commands for the evaluator. Not an agent observation."""

from __future__ import annotations

import os
import subprocess

from rc10_evals.types import ObjectPose


TRUTH_TOPICS = {
    "cube_red": "/truth/cube_red",
    "cube_green": "/truth/cube_green",
    "cube_blue": "/truth/cube_blue",
}
GZ_POSE_TOPICS = {
    "cube_red": "/model/cube_red/pose",
    "cube_green": "/model/cube_green/pose",
    "cube_blue": "/model/cube_blue/pose",
}
SEPARATE_DOMAIN_ID = "91"
SEPARATE_PARTITION_PREFIX = "rc10_eval_"
RUNNING_PROJECT_DOMAIN = "87"
RUNNING_PROJECT_PARTITION = "rc10"


def domain_problem(environ: dict | None = None) -> str | None:
    env = os.environ if environ is None else environ
    domain = env.get("ROS_DOMAIN_ID", "")
    partition = env.get("GZ_PARTITION", "")
    if (env.get("RC10_EVAL_SHARED_SIM") == "1" and
            domain == RUNNING_PROJECT_DOMAIN and partition == RUNNING_PROJECT_PARTITION):
        return None
    if domain != SEPARATE_DOMAIN_ID or not partition.startswith(SEPARATE_PARTITION_PREFIX):
        return (
            "refusing Gazebo access unless ROS_DOMAIN_ID is "
            f"{SEPARATE_DOMAIN_ID} and GZ_PARTITION starts with {SEPARATE_PARTITION_PREFIX}"
        )
    if domain == RUNNING_PROJECT_DOMAIN or partition == RUNNING_PROJECT_PARTITION:
        return "refusing the rc10_amp simulator domain"
    return None


def set_pose_argv(world: str, name: str, pose: ObjectPose) -> list[str]:
    position = pose.position
    orientation = pose.orientation
    request = (
        f'name: "{name}" '
        f"position {{x: {position[0]} y: {position[1]} z: {position[2]}}} "
        f"orientation {{x: {orientation[0]} y: {orientation[1]} "
        f"z: {orientation[2]} w: {orientation[3]}}}"
    )
    return [
        "gz", "service",
        "-s", f"/world/{world}/set_pose",
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "5000",
        "--req", request,
    ]


class GazeboCommander:
    def __init__(self, world: str = "workcell", runner=None, lock=None):
        self.world = world
        self.sealed = False
        self._runner = runner if runner is not None else subprocess.run
        self._lock = lock

    def seal(self) -> None:
        self.sealed = True

    def command_pose(self, name: str, pose: ObjectPose) -> None:
        if self.sealed:
            raise RuntimeError("teleport refused during scored trial")
        problem = domain_problem()
        if problem:
            raise RuntimeError(problem)
        if self._lock is None or not getattr(self._lock, "held", False):
            raise RuntimeError("refusing Gazebo commands without the sim lock")
        argv = set_pose_argv(self.world, name, pose)
        completed = self._runner(argv, capture_output=True, text=True, timeout=10, check=False)
        output = (completed.stdout or "") + (completed.stderr or "")
        if completed.returncode != 0 or "data: true" not in completed.stdout:
            raise RuntimeError(output.strip() or "set_pose was not accepted")
