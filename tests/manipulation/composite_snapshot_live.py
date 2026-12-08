"""Read-only real MoveIt contact regression. Every fixture is in a request-local scene."""
from copy import deepcopy

import numpy as np
import rclpy
from scipy.spatial.transform import Rotation

from amp_ros_bridge.collision_snapshot import CollisionAt, PredictedScene
from amp_ros_bridge.server import Bridge, pose7_of, pose_of
from rc10_examples.client import ARM, RC10, box


def main():
    rclpy.init()
    robot = RC10(use_sim_time=True)
    target = "col:fixture_part"

    def reject(scene, row, *required):
        try:
            scene.validate([3.5], [row])
        except CollisionAt as exc:
            pairs = [{c["link"], c["obstacle"]} for c in exc.contacts]
            assert exc.stamp == 3.5 and any(set(required) <= p for p in pairs), pairs
            return
        raise AssertionError(f"unsafe configuration accepted: {required}")

    def fixture(name, tcp, dimensions, offset=(0., 0., 0.)):
        center = tcp[:3, 3] + tcp[:3, :3] @ offset
        quat = Rotation.from_matrix(tcp[:3, :3]).as_quat()
        return box(name, dimensions, pose_of([*center, quat[3], *quat[:3]]))

    try:
        scene = PredictedScene(robot)
        key = robot._scene_key()
        init = deepcopy(scene.scene)
        pos = dict(zip(init.robot_state.joint_state.name, init.robot_state.joint_state.position))
        q = [pos[n] for n in ARM]
        tcp = Bridge._tcp_matrix(pose7_of(robot.get_tcp_pose(dict(zip(ARM, q))).pose))
        opened, pinched = [*q, .025, .025], [*q, .012, .012]
        scene.scene.world.collision_objects.append(fixture(target, tcp, [.020, .034, .020]))
        scene.require_measured_box(target, tcp[:3, 3])
        try:
            scene.require_measured_box(target, tcp[:3, 3] + .1)
        except ValueError as exc:
            assert "disagree" in str(exc)
        else:
            raise AssertionError("unrelated collision geometry accepted as contact target")
        scene.validate([0.], [opened])
        reject(scene, pinched, target, "left_finger_pad")   # before close / on approach
        scene.finger_contact(target, True)
        scene.validate([1., 1.], [opened, pinched], step=.001)
        # Same target, same pad contacts, but now it also overlaps the
        # proximal carriage; the pad lease must NOT hide that contact.
        original = scene.scene.world.collision_objects[-1]
        scene.scene.world.collision_objects[-1] = fixture(target, tcp, [.02, .034, .047])
        reject(scene, pinched, target, "left_finger")
        scene.scene.world.collision_objects[-1] = original
        for obstacle, offset, link in [
                ("test_support", (0., .017, 0.), "left_finger_pad"),
                ("col:other", (0., -.017, 0.), "right_finger_pad")]:
            obj = fixture(obstacle, tcp, [.025, .020, .030], offset)
            scene.scene.world.collision_objects.append(obj)
            reject(scene, pinched, obstacle, link)
            scene.scene.world.collision_objects.remove(obj)
        # A wrongly located target remains forbidden against the PGC housing.
        bad = fixture(target, tcp, [.035, .035, .035], (0., 0., -.105))
        scene.scene.world.collision_objects[-1] = bad
        reject(scene, pinched, target, "tool0")
        scene.scene.world.collision_objects[-1] = fixture(target, tcp, [.020, .034, .020])
        scene.attach(target, tcp)
        assert target not in scene.world_ids()
        assert set(scene.scene.robot_state.attached_collision_objects[0].touch_links) == {"left_finger_pad", "right_finger_pad"}
        scene.validate([2.], [pinched])
        other = fixture("carried_obstacle", tcp, [.008, .008, .008])
        scene.scene.world.collision_objects.append(other)
        reject(scene, pinched, target, "carried_obstacle")
        scene.scene.world.collision_objects.remove(other)
        # Release at a different TCP, then test contact at BOTH locations.
        next_q = q.copy()
        next_q[1] += .22 if q[1] <= 0 else -.22
        new_tcp = Bridge._tcp_matrix(pose7_of(robot.get_tcp_pose(dict(zip(ARM, next_q))).pose))
        scene.release(new_tcp)
        assert target in scene.world_ids() and not scene.scene.robot_state.attached_collision_objects
        assert np.linalg.norm(tcp[:3, 3] - new_tcp[:3, 3]) > .05, (tcp, new_tcp)
        scene.validate([3.], [pinched])
        reject(scene, [*next_q, .012, .012], target, "left_finger_pad")
        after = robot._scene_key()
        assert key == after, ("live scene changed during read-only test",
                              [i for i, (a, b) in enumerate(zip(key, after)) if a != b])
        print("PASS: jaw sweep; early/other/support/housing collisions; carried-body collision; release/retreat; live identity")
    finally:
        robot.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
