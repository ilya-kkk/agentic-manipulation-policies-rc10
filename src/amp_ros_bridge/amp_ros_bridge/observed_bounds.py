"""Conservative collision AABBs for a fresh observation of a partially hidden body.

The original 30--120 mm registration filter is a bridge heuristic, not a
measurement of object identity. Never interpret a smaller visible fragment
as evidence that a previously observed body ceased to exist. This module
does not modify Apple perception, track motion, or establish a grasp.
"""
import numpy as np

MIN_BOX_M = .03
MAX_BOX_M = .12
# Same numerical allowance as PredictedScene.require_measured_box.
SUBSET_TOLERANCE_M = .001


def _bounds(value):
    if value is None:
        return None
    b = np.asarray(value, dtype=float)
    if b.shape != (2, 3) or not np.isfinite(b).all() or np.any(b[1] <= b[0]):
        return None
    return b


def _registered(b):
    return b is not None and np.min(b[1] - b[0]) >= MIN_BOX_M and np.max(b[1] - b[0]) <= MAX_BOX_M


def resolve_observed_bounds(current, previous=None):
    """Return (bounds, provenance) or (None, 'excluded').

    Caller must supply the immediately preceding registered, same-identity
    observation from this episode. Retention is permitted only with a fresh
    partial observation spatially consistent with that box. Do not retain
    across episode boundaries or attach/release, associate different IDs,
    or use these bounds as fresh point evidence of lift/co-motion.
    The union cannot erase any of either observed extent. An inconsistent
    fragment is not promoted into a contact target.
    """
    now = _bounds(current)
    if _registered(now):
        return now.tolist(), "observed"
    old = _bounds(previous)
    if (now is not None and _registered(old)
            and np.max(now[1]-now[0]) <= MAX_BOX_M
            and np.all(now[0] >= old[0] - SUBSET_TOLERANCE_M)
            and np.all(now[1] <= old[1] + SUBSET_TOLERANCE_M)):
        union = np.stack((np.minimum(old[0], now[0]), np.maximum(old[1], now[1])))
        if _registered(union):
            return union.tolist(), "retained_partial"
    return None, "excluded"
