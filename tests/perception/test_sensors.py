"""Sensor bundles, capture groups, and the perception lease. No Apple and no simulator."""
import numpy as np

from amp_ros_bridge.sensors import (
    CAMERA_IDS,
    ObservationStore,
    PerceptionLease,
    assemble_observation,
    link_to_optical,
)


def _k():
    return np.array([[200.0, 0.0, 16.0], [0.0, 200.0, 12.0], [0.0, 0.0, 1.0]])


def _frame(seq=3, **overrides):
    rgb = np.zeros((8, 10, 3), np.uint8)
    rgb[..., 0] = 20 + seq
    depth = np.full((8, 10), 0.8, np.float32)
    pose = np.eye(4)
    pose[0, 3] = 0.4
    stamp = 1_000_000_000 + seq
    values = dict(
        camera_id="wrist", frame_seq=seq, rgb=rgb, depth=depth,
        rgb_intrinsics=_k(), depth_intrinsics=_k(), rgb_timestamp=stamp,
        depth_timestamp=stamp, camera_pose=pose, pose_timestamp=stamp,
        joint_state={"joint_1": 0.2}, joint_timestamp=stamp)
    values.update(overrides)
    return assemble_observation(**values)


def test_three_cameras_and_old_sequence():
    store = ObservationStore()
    for seq, value in ((3, 20), (4, 40)):
        for name in CAMERA_IDS:
            rgb = np.zeros((8, 10, 3), np.uint8)
            rgb[..., 0] = value
            obs = _frame(seq, camera_id=name, rgb=rgb)
            assert obs.validity == "ok", (name, obs.reason)
            store.add(obs)
    group = store.group(3)
    assert group.validity == "ok"
    assert [item.camera_id for item in group.cameras] == list(CAMERA_IDS)
    assert int(store.get("scene", 3).rgb[0, 0, 0]) == 20
    assert int(store.get("scene", 4).rgb[0, 0, 0]) == 40
    missing = store.get("wrist", 9)
    assert missing.validity == "invalid"
    assert "frame_seq 9" in missing.reason
    assert store.group(9).validity == "invalid"


def test_rejects_latest_pose_and_unsynced_frames():
    latest = _frame(pose_is_latest=True)
    assert latest.validity == "invalid"
    assert "latest transform" in latest.reason
    missing_pose = _frame(camera_pose=None, pose_timestamp=0)
    assert missing_pose.validity == "invalid"
    assert "not captured" in missing_pose.reason
    skewed = _frame(depth_timestamp=1_000_000_000 + 3 + 50_000_000)
    assert skewed.validity == "stale"
    unaligned = _frame(depth=np.full((7, 10), 0.8, np.float32))
    assert unaligned.validity == "invalid"
    assert "unaligned" in unaligned.reason
    late_joints = _frame(joint_timestamp=1_000_000_000 + 3 + 80_000_000)
    assert late_joints.validity == "stale"
    assert "50 ms" in late_joints.reason
    drifted = _k()
    drifted = drifted.copy()
    drifted[0, 0] = 400.0
    disagree = _frame(depth_intrinsics=drifted)
    assert disagree.validity == "stale"
    assert "intrinsics" in disagree.reason
    # The stored rgb is a copy.
    source = np.zeros((8, 10, 3), np.uint8)
    source[..., 0] = 23
    obs = _frame(rgb=source)
    source[..., 0] = 255
    assert int(obs.rgb[0, 0, 0]) == 23


def test_lease_hides_stale_coordinates():
    lease = PerceptionLease()
    assert lease.read()["objects"] is None
    lease.publish(3, [{"id": "obj1", "centroid": [1, 2, 3]}], {"object_id": "obj1"},
                  ["first"], 0.30, "estimate_table_z", {"wrist": "ok"}, 10.0)
    fresh = lease.read(3)
    assert fresh["freshness"] == "ok"
    assert fresh["objects"][0]["id"] == "obj1"
    assert fresh["revision"] == 1
    hidden = lease.read(4)
    assert hidden["freshness"] == "stale"
    assert hidden["objects"] is None
    assert hidden["held"] is None
    lease.invalidate("arm moved")
    assert lease.read()["objects"] is None
    assert lease.read()["revision"] == 1
    lease.begin_update()
    assert lease.read()["freshness"] == "updating"
    assert lease.read()["objects"] is None
    lease.publish(5, [{"id": "obj2", "centroid": [0, 0, 0]}], None, [], 0.30, "estimate_table_z",
                  {}, 11.0)
    assert lease.read(5)["revision"] == 2
    assert lease.read(5)["objects"][0]["id"] == "obj2"


def test_optical_axis_follows_the_link():
    link = np.eye(4)
    optical = link_to_optical(link)
    point = np.array([1.0, 0.0, 0.0])
    local = optical[:3, :3].T @ point
    assert np.allclose(local, [0.0, 0.0, 1.0], atol=1e-6), local


if __name__ == "__main__":
    test_three_cameras_and_old_sequence()
    test_rejects_latest_pose_and_unsynced_frames()
    test_lease_hides_stale_coordinates()
    test_optical_axis_follows_the_link()
    print("sensors ok")


def test_matching_uses_capture_history_instead_of_latest_arrivals():
    from amp_ros_bridge.sensors import select_capture_group

    history = {
        "scene": [(1_000_000_000, 11, "scene")],
        "wrist": [(1_040_000_000, 12, "near wrist"), (2_000_000_000, 15, "late wrist")],
        "j1_mount": [(990_000_000, 10, "near mount"), (2_010_000_000, 16, "late mount")],
    }
    selected = select_capture_group(history, 0)
    assert selected["wrist"][2] == "near wrist"
    assert selected["j1_mount"][2] == "near mount"
    assert select_capture_group(history, 1_010_000_000) is None
    assert select_capture_group(history, 0, after_seq=12) is None


def test_capture_tf_readiness_requires_each_selected_stamp():
    from amp_ros_bridge.sensors import capture_tf_status

    history = {name: [(1000 + i, i, None)] for i, name in enumerate(CAMERA_IDS)}
    looked_up = {}

    def lookup(name, stamp):
        looked_up[name] = stamp
        return (name != "scene", "world frame not discovered")

    status = capture_tf_status(history, 0, lookup)
    assert looked_up == {name: rows[0][0] for name, rows in history.items()}
    assert status == {"ok": False, "missing_tf": {
        "scene": {"stamp_ns": 1002, "reason": "world frame not discovered"}}}
    assert capture_tf_status(history, 0, lambda *_: (True, ""))["ok"]
    looked_up.clear()
    assert not capture_tf_status(history, 1000, lookup)["ok"]
    assert not looked_up
