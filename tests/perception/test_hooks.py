"""Reply shapes the integrator can mount on the existing HTTP routes."""
from amp_ros_bridge.apple_perception.hooks import (
    object_at_reply,
    object_reply,
    perception_fields,
    reperceive_reply,
)


def test_stale_snapshot_has_no_coordinates():
    snapshot = {
        "revision": 4, "freshness": "stale", "frame_seq": 3, "reason": "arm moved",
        "objects": None, "held": None, "notes": [], "table_z": None,
        "uncertainty": None, "uncertainty_source": "Apple PerceivedObject has no covariance field",
    }
    fields = perception_fields(snapshot)
    assert fields["objects"] == []
    assert fields["held"] is None
    assert fields["perception_revision"] == 4
    assert "truth" not in fields
    reply = reperceive_reply(snapshot)
    assert reply["ok"] is False
    assert reply["objects"] == []
    assert reply["freshness"] == "stale"


def test_fresh_object_reply_keeps_apple_fields():
    obj = {"id": "obj1", "label": "red · 4x4x5 cm", "source": "agent", "centroid": [0, 0, 0]}
    reply = object_reply(obj, replaced=["obj0"])
    assert reply["object"]["id"] == "obj1"
    assert reply["replaced"] == ["obj0"]
    located = object_at_reply({"id": "obj1", "distance_m": 0.01, "point": [1, 2, 3], "normal": [0, 0, 1]})
    assert located["id"] == "obj1"
    assert set(located) == {"ok", "id", "distance_m", "point", "normal"}


if __name__ == "__main__":
    test_stale_snapshot_has_no_coordinates()
    test_fresh_object_reply_keeps_apple_fields()
    print("hooks ok")
