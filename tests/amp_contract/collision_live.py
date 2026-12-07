"""Exercise a narrow passage against the real read-only MoveIt snapshot service."""
import json
from copy import deepcopy

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

from rc10_collision_snapshot.srv import CheckSnapshot
from rc10_examples.client import ARM, RC10, box


def ahead(pose, local):
    q = pose.orientation
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
    delta = rotation.apply(local)
    result = Pose(orientation=q)
    p = pose.position
    result.position.x, result.position.y, result.position.z = (
        float(p.x + delta[0]), float(p.y + delta[1]), float(p.z + delta[2]))
    return result


def main():
    rclpy.init()
    robot = RC10(use_sim_time=True)
    mask = PlanningSceneComponents
    request = GetPlanningScene.Request(components=PlanningSceneComponents(components=(
        mask.SCENE_SETTINGS | mask.ROBOT_STATE | mask.ROBOT_STATE_ATTACHED_OBJECTS |
        mask.WORLD_OBJECT_GEOMETRY | mask.OCTOMAP | mask.TRANSFORMS |
        mask.ALLOWED_COLLISION_MATRIX | mask.LINK_PADDING_AND_SCALING)))

    def scene():
        return robot.call(GetPlanningScene, "/get_planning_scene", request).scene

    def inspect(snapshot, poses, **options):
        states = [JointState(name=list(ARM), position=q) for q in poses]
        answer = robot.call(CheckSnapshot, "/rc10/check_snapshot",
                            CheckSnapshot.Request(scene=snapshot, configurations=states, **options))
        assert not answer.error, answer.error
        return answer

    try:
        initial = scene()
        source = dict(zip(initial.robot_state.joint_state.name, initial.robot_state.joint_state.position))
        q0 = [source[name] for name in ARM]
        observed_tcp = robot.get_tcp_pose(dict(zip(ARM, q0))).pose
        for offset in (.31, -.31, .45, -.45):
            q = q0.copy()
            q[0] += offset
            future_tcp = robot.get_tcp_pose(dict(zip(ARM, q))).pose
            narrow = deepcopy(initial)
            walls = ["fixture_left_wall", "fixture_right_wall"]
            # The wide test body is centered ahead of the observed fingers. Two
            # 20 mm posts form a 136 mm gap in the requested future gripper frame.
            narrow.world.collision_objects.append(
                box("fixture_payload", [.027, .20, .026], ahead(observed_tcp, [0, 0, .085])))
            narrow.world.collision_objects.extend(
                box(name, [.050, .020, .080], ahead(future_tcp, [0, side * .078, .085]))
                for name, side in zip(walls, (-1, 1))
            )
            empty = inspect(narrow, [q, q], override_held=True)
            if empty.collision_free != [True, True]:
                continue
            loaded = inspect(narrow, [q], override_held=True, held_id="fixture_payload")
            contacts = {(c.contact_body_1, c.contact_body_2) for c in loaded.contacts}
            assert not loaded.collision_free[0] and any(
                "fixture_payload" in pair and any(wall in pair for wall in walls) for pair in contacts)
            ignored = inspect(narrow, [q], override_held=True, held_id="fixture_payload",
                              ignore_ids=walls)
            assert ignored.collision_free == [True]
            subsequent = scene()
            def fingerprint(snapshot):
                rows = {}
                for obj in snapshot.world.collision_objects:
                    obj.header.stamp.sec = 0
                    obj.header.stamp.nanosec = 0
                    rows[obj.id] = serialize_message(obj)
                return rows

            before, after = fingerprint(initial), fingerprint(subsequent)
            assert before == after, (sorted(before), sorted(after))
            assert initial.allowed_collision_matrix == subsequent.allowed_collision_matrix
            assert initial.robot_state.attached_collision_objects == subsequent.robot_state.attached_collision_objects
            print(json.dumps({"empty": list(empty.collision_free), "held": list(loaded.collision_free),
                              "ignore": list(ignored.collision_free), "contacts": sorted(contacts),
                              "live_scene_unchanged": True, "q": q}))
            return
        raise AssertionError("all candidate narrow-passage empty-gripper poses collided")
    finally:
        robot.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
