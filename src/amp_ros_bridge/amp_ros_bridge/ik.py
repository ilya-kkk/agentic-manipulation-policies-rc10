"""Delegate agent-facing kinematic queries to Apple on the URDF-derived RC10 arm."""

from __future__ import annotations

import numpy as np


def singular(q, embodiment) -> bool:
    """Check declared singularity bands and rank loss in the geometric TCP Jacobian."""
    tool = embodiment.tool()
    arm = tool.arm
    if not arm.singular_ok(q):
        return True
    sigmas = np.linalg.svd(arm.jacobian(q, tool.T_flange_tcp), compute_uv=False)
    # Use the relative singular value cutoff in Apple's IK null-space solver.
    return bool(sigmas[-1] <= 1e-6 * sigmas[0])


def _encode(solutions, embodiment):
    from amp.planning import ik

    return {
        "reachable": ik.reachable(solutions),
        "solutions": [
            {**solution.to_json(), "singular": singular(solution.q, embodiment)}
            for solution in solutions
        ],
    }


def _limit(value, maximum):
    if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= maximum:
        raise ValueError(f"max must be an integer in [1, {maximum}], got {value!r}")
    return value


def solve(tcp, seed, limit, embodiment):
    from amp.geometry.world import pose_from7
    from amp.planning import ik

    pose = pose_from7(tcp, "tcp")
    solutions = ik.solve(pose, seed, embodiment.tool(), _limit(limit, ik.MAX_LIMIT),
                         embodiment=embodiment)
    return {"ok": True, **_encode(solutions, embodiment)}


def solve_batch(tcps, seed, limit, embodiment):
    from amp.geometry.world import pose_from7
    from amp.planning import checks, ik

    if not isinstance(tcps, list) or not 1 <= len(tcps) <= checks.BATCH_MAX:
        raise ValueError(f"tcps must be a list of 1..{checks.BATCH_MAX} TCP poses")
    poses = np.stack([pose_from7(tcp, f"tcps[{i}]") for i, tcp in enumerate(tcps)])
    rows = ik.solve_batch(poses, seed, embodiment.tool(), _limit(limit, ik.MAX_LIMIT),
                          embodiment=embodiment)
    return {"ok": True, "results": [_encode(solutions, embodiment) for solutions in rows]}
