"""Map Apple hypothetical collision queries to a private MoveIt scene copy."""
from copy import deepcopy

from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from sensor_msgs.msg import JointState

from rc10_collision_snapshot.srv import CheckSnapshot
from rc10_examples.client import ARM, FINGERS, box

from .planning_scene import UNSET


def _object_id(name, snapshot, scene):
    if not isinstance(name, str) or not name:
        raise ValueError("expected a nonempty object ID")
    if name == "table":
        return name, None
    for obj in (*snapshot.observed_dynamic_geometry, *snapshot.attached_objects,
                *snapshot.candidate_objects):
        if name == obj.semantic_id and not obj.forgotten:
            return obj.collision_id, obj
    if any(item.id == f"col:{name}" for item in scene.world.collision_objects):
        return f"col:{name}", None
    if any(item.object.id == f"col:{name}" for item in scene.robot_state.attached_collision_objects):
        return f"col:{name}", None
    raise ValueError(f"unknown object {name!r}")


def check_configurations(robot, snapshot, configurations, held, ignore, pose_from_values):
    if not isinstance(ignore, (list, tuple)) or not all(isinstance(item, str) for item in ignore):
        raise ValueError("ignore must be a list of object IDs")
    if held is not UNSET and held is not None and (not isinstance(held, str) or held == "table"):
        raise ValueError("held must be a perceived object ID or null")
    components = PlanningSceneComponents(components=(
        PlanningSceneComponents.SCENE_SETTINGS | PlanningSceneComponents.ROBOT_STATE |
        PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS |
        PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.OCTOMAP |
        PlanningSceneComponents.TRANSFORMS | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
        PlanningSceneComponents.LINK_PADDING_AND_SCALING))
    scene = deepcopy(robot.call(GetPlanningScene, "/get_planning_scene",
                                GetPlanningScene.Request(components=components)).scene)
    ignored = [_object_id(name, snapshot, scene)[0] for name in ignore]
    held_id = ""
    if isinstance(held, str):
        held_id, semantic = _object_id(held, snapshot, scene)
        known = any(item.id == held_id for item in scene.world.collision_objects) or any(
            item.object.id == held_id for item in scene.robot_state.attached_collision_objects)
        if not known and held_id not in ignored:
            if semantic is None or semantic.box.frame != "world":
                raise ValueError("held object has no observed world geometry")
            scene.world.collision_objects.append(
                box(held_id, list(semantic.box.size), pose_from_values(semantic.box.pose)))

    names = [*ARM, *FINGERS]
    base = dict(zip(scene.robot_state.joint_state.name, scene.robot_state.joint_state.position))
    if any(name not in base for name in names):
        raise RuntimeError("collision snapshot is missing measured arm or gripper joints")
    states = []
    for q in configurations:
        positions = [base[name] for name in names]
        if q is not None:
            positions[:len(ARM)] = q
        states.append(JointState(name=names, position=positions))
    reply = robot.call(CheckSnapshot, "/rc10/check_snapshot", CheckSnapshot.Request(
        scene=scene, configurations=states, override_held=held is not UNSET,
        held_id=held_id, ignore_ids=ignored))
    if reply.error:
        raise ValueError(reply.error)
    if len(reply.collision_free) != len(states) or len(reply.contact_counts) != len(states):
        raise RuntimeError("incomplete collision snapshot response")

    offset = 0
    results = []
    for state, free, count in zip(states, reply.collision_free, reply.contact_counts):
        contacts = [
            {"link": contact.contact_body_1.removeprefix("col:"),
             "obstacle": contact.contact_body_2.removeprefix("col:"),
             "clearance_m": None, "moveit_depth_m": contact.depth}
            for contact in reply.contacts[offset:offset + count]
        ]
        offset += count
        results.append((list(state.position[:len(ARM)]), free, contacts))
    return results
