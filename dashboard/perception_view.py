"""Read-only perception snapshot for the lab page.

Agent 2 owns the snapshot. Until that payload arrives, the page is told the
data is absent. Simulator poses are not a stand-in for it.
"""

REFUSED_SOURCES = {
    "gazebo",
    "ground_truth",
    "ground-truth",
    "world",
    "world-file",
    "world_file",
    "simulator",
    "planning_scene",
}


def absent_perception(reason="perception snapshot absent"):
    return {
        "available": False,
        "reason": reason,
        "source": None,
        "revision": None,
        "freshness": None,
        "objects": [],
    }


def perception_view(payload):
    """Return revision, freshness, and object identities. Drop poses."""
    if not isinstance(payload, dict):
        return absent_perception()
    source = str(payload.get("source") or "").lower()
    if source in REFUSED_SOURCES or payload.get("available") is not True:
        reason = payload.get("reason") or "perception snapshot absent"
        return absent_perception(str(reason))
    objects = []
    for item in payload.get("objects") or []:
        if not isinstance(item, dict):
            continue
        objects.append({
            "id": item.get("id"),
            "label": item.get("label"),
            "semantic_id": item.get("semantic_id"),
            "uncertainty": item.get("uncertainty"),
        })
    return {
        "available": True,
        "reason": None,
        "source": "perception",
        "revision": payload.get("revision"),
        "freshness": payload.get("freshness"),
        "objects": objects,
    }
