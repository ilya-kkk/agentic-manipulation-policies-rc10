"""SDK-shaped replies. server.py is not edited from this branch; the request wires these in."""
from __future__ import annotations


def perception_fields(snapshot):
    """Observation fields. Stale revisions contribute no object coordinates."""
    fresh = snapshot["freshness"] == "ok"
    return {
        "perception_revision": snapshot["revision"],
        "perception_freshness": snapshot["freshness"],
        "perception_frame_seq": snapshot["frame_seq"] if fresh else None,
        "objects": snapshot["objects"] if fresh else [],
        "held": snapshot["held"] if fresh else None,
        "perception_notes": snapshot["notes"] if fresh else [snapshot["reason"]],
        "table_z": snapshot["table_z"] if fresh else None,
        "uncertainty": snapshot["uncertainty"],
        "uncertainty_source": snapshot["uncertainty_source"],
    }


def reperceive_reply(snapshot):
    fresh = snapshot["freshness"] == "ok"
    return {
        "ok": fresh,
        "objects": snapshot["objects"] if fresh else [],
        "notes": snapshot["notes"] if fresh else [snapshot["reason"]],
        "perception_revision": snapshot["revision"],
        "perception_seq": snapshot["frame_seq"] if fresh else None,
        "freshness": snapshot["freshness"],
    }


def object_reply(obj, replaced=()):
    reply = {"ok": True, "object": obj}
    if replaced:
        reply["replaced"] = list(replaced)
    return reply


def object_at_reply(found):
    return {"ok": True, "id": found["id"], "distance_m": found["distance_m"],
            "point": found.get("point"), "normal": found.get("normal")}
